#include "encoder.h"
#include <DirectXTex.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <bit>
#include <string_view>

namespace
{
	// Screen the decoded GPU representation at every texel, including hidden colour under transparent alpha.
	bool MeetsQuality(DirectX::Image const& src, DirectX::Image const& decoded, bool normal, std::array<uint64_t, 3>& squared)
	{
		// Compare encoded colour codes for sRGB, numeric codes for data. Alpha must be identical, which also preserves filtered cutout coverage.
		auto stride = DirectX::BitsPerPixel(src.format) / 8;
		auto lanes = std::min<size_t>(stride, 3);
		for (size_t y = 0; y != src.height; ++y)
		{
			// Both pitches are independent; the last block of a small mip still describes only its logical texels.
			auto a = src.pixels + y * src.rowPitch;
			auto b = decoded.pixels + y * decoded.rowPitch;
			for (size_t x = 0; x != src.width; ++x, a += stride, b += 4)
			{
				// Bound both isolated errors and the mean error in each stored channel.
				if (stride == 4 && a[3] != b[3])
					return false;

				for (size_t c = 0; c != lanes; ++c)
				{
					// Limit a single component to 16 of 255 codes, independently of image size.
					auto delta = int(a[c]) - int(b[c]);
					if (std::abs(delta) > 16)
						return false;

					squared[c] += delta * delta;
				}
				if (normal)
				{
					// Signed tangent-space XYZ: packed lanes keep their order and the omitted lanes are exactly +1.
					// The dot product is unchanged by moving the omitted lanes to the end of both vectors.
					auto dot = 0., aa = 0., bb = 0.;
					for (size_t c = 0; c != 3; ++c)
					{
						// The common factor of 255 cancels when comparing directions.
						auto u = c < lanes ? 2 * a[c] - 255 : 255;
						auto v = c < lanes ? 2 * b[c] - 255 : 255;
						dot += u*v; aa += u*u; bb += v*v;
					}
					if (dot < 0.998629535 * std::sqrt(aa * bb)) // cos(3 degrees)
						return false;
				}
			}
		}

		return true;
	}

	// Return a DDS only if every supplied level survives compression within the cook's quality limits.
	HRESULT Encode(DirectX::Image const* images, DirectX::TexMetadata const& meta, DXGI_FORMAT format, bool normal, DirectX::Blob& result) noexcept
	{
		// Portable BC resources have block-aligned base dimensions. Smaller levels inside the chain need no padding from the caller.
		if ((meta.width % 4) || (meta.height % 4))
			return S_FALSE;

		// Exhaustively search BC7 modes on the CPU; parallelism is inside one encoder invocation, not one process per image.
		auto flags = DirectX::TEX_COMPRESS_PARALLEL | DirectX::TEX_COMPRESS_BC7_USE_3SUBSETS;
		if (!DirectX::IsSRGB(format))
			flags |= DirectX::TEX_COMPRESS_UNIFORM;

		auto out_meta = meta;
		out_meta.format = format;
		auto out_format = DirectX::IsSRGB(format) ? DXGI_FORMAT_R8G8B8A8_UNORM_SRGB : DXGI_FORMAT_R8G8B8A8_UNORM;
		DirectX::ScratchImage compressed;
		auto hr = compressed.Initialize(out_meta);
		if (FAILED(hr)) return hr;
		for (size_t i = 0; i != meta.mipLevels; ++i)
		{
			// Screen block-aligned bands as they finish. An alpha or peak-error failure need not wait for an entire large BC7 cook.
			auto const& src = images[i];
			auto const& dst = compressed.GetImages()[i];
			std::array<uint64_t, 3> squared = {};
			for (size_t y = 0; y < src.height; y += 64)
			{
				// BC blocks are independent. Splitting only at a block row preserves the encoding and the per-level error metric.
				auto rows = std::min<size_t>(64, src.height - y);
				auto band = DirectX::Image{src.width, rows, src.format, src.rowPitch, rows * src.rowPitch, src.pixels + y * src.rowPitch};
				DirectX::ScratchImage bc, decoded;
				hr = DirectX::Compress(band, format, flags, DirectX::TEX_THRESHOLD_DEFAULT, bc);
				if (FAILED(hr)) return hr;
				hr = DirectX::Decompress(*bc.GetImages(), out_format, decoded);
				if (FAILED(hr)) return hr;
				if (!MeetsQuality(band, *decoded.GetImages(), normal, squared)) return S_FALSE;
				std::memcpy(dst.pixels + (y / 4) * dst.rowPitch, bc.GetPixels(), bc.GetImages()->slicePitch);
			}

			// No channel may exceed three codes RMS on any individual mip. Rejection retains the entire lossless chain.
			if (*std::max_element(squared.begin(), squared.end()) > 9ull * src.width * src.height)
				return S_FALSE;
		}

		// Always name the precise DXGI format and the alpha interpretation in the DDS.
		return DirectX::SaveToDDSMemory(compressed.GetImages(), meta.mipLevels, out_meta, DirectX::DDS_FLAGS_FORCE_DX10_EXT_MISC2, result);
	}
	// Deliver an approved encoding through a system allocator, not either module's C++ heap.
	HRESULT EncodeToMemory(DirectX::Image const* images, DirectX::TexMetadata const& meta, DXGI_FORMAT format, bool normal, void** dds, size_t* size) noexcept
	{
		// Transfer ownership only on success.
		DirectX::Blob blob;
		auto hr = Encode(images, meta, format, normal, blob);
		if (hr != S_OK) return hr;
		*size = blob.GetBufferSize();
		*dds = CoTaskMemAlloc(*size);
		if (!*dds) return E_OUTOFMEMORY;
		std::memcpy(*dds, blob.GetBufferPointer(), *size);
		return S_OK;
	}
}

HRESULT EncodeMaterial(UINT width, UINT height, DXGI_FORMAT src_format, DXGI_FORMAT dst_format, uint8_t const* data, bool normal, void** dds, size_t* size) noexcept
{
	// A model bitmap contributes one level. The input is already swizzled to the lanes consumed by the material.
	auto pitch = size_t(width) * DirectX::BitsPerPixel(src_format) / 8;
	auto image = DirectX::Image{width, height, src_format, pitch, pitch * height, const_cast<uint8_t*>(data)};
	auto meta = DirectX::TexMetadata{width, height, 1, 1, 1, 0, 0, src_format, DirectX::TEX_DIMENSION_TEXTURE2D};
	meta.SetAlphaMode(pitch == size_t(width) * 4 ? DirectX::TEX_ALPHA_MODE_STRAIGHT : DirectX::TEX_ALPHA_MODE_OPAQUE);
	return EncodeToMemory(&image, meta, dst_format, normal, dds, size);
}

HRESULT EncodeMaterialDDS(uint8_t const* data, size_t length, DXGI_FORMAT dst_format, bool normal, void** dds, size_t* size) noexcept
{
	// Preserve the renderer's explicit input format, including its sRGB view and its packed component count.
	DirectX::ScratchImage src;
	DirectX::TexMetadata meta;
	auto hr = DirectX::LoadFromDDSMemory(data, length, DirectX::DDS_FLAGS_NONE, &meta, src);
	if (FAILED(hr)) return hr;
	if (meta.dimension != DirectX::TEX_DIMENSION_TEXTURE2D || meta.arraySize != 1 || meta.IsCubemap() || meta.IsPMAlpha())
		return S_FALSE;

	switch (dst_format)
	{
		case DXGI_FORMAT_BC4_UNORM: { if (meta.format != DXGI_FORMAT_R8_UNORM) return S_FALSE; break; }
		case DXGI_FORMAT_BC5_UNORM: { if (meta.format != DXGI_FORMAT_R8G8_UNORM) return S_FALSE; break; }
		case DXGI_FORMAT_BC7_UNORM: { if (meta.format != DXGI_FORMAT_R8G8B8A8_UNORM) return S_FALSE; break; }
		case DXGI_FORMAT_BC7_UNORM_SRGB:
		{
			// A material colour slot promotes UNORM to the matching sRGB view without changing its byte values.
			if (meta.format != DXGI_FORMAT_R8G8B8A8_UNORM && meta.format != DXGI_FORMAT_R8G8B8A8_UNORM_SRGB) return S_FALSE;
			src.OverrideFormat(DXGI_FORMAT_R8G8B8A8_UNORM_SRGB);
			break;
		}
		default: return E_INVALIDARG;
	}
	return EncodeToMemory(src.GetImages(), src.GetMetadata(), dst_format, normal, dds, size);
}

HRESULT CookTextureFile(wchar_t const* input, wchar_t const* output, DXGI_FORMAT format, wchar_t const* roughness) noexcept
{
	// DDS levels are authored data. Only bitmap inputs request new levels.
	auto name = std::wstring_view(input);
	auto authored = name.size() >= 4 && _wcsicmp(input + name.size() - 4, L".dds") == 0;
	if (roughness && (format != DXGI_FORMAT_BC7_UNORM_SRGB || authored)) return E_INVALIDARG;
	DirectX::ScratchImage src, red, chain;
	DirectX::TexMetadata meta;
	auto wic = DirectX::WIC_FLAGS_FORCE_RGB | DirectX::WIC_FLAGS_IGNORE_SRGB;
	auto hr = authored ? DirectX::LoadFromDDSFile(input, DirectX::DDS_FLAGS_NONE, &meta, src) : DirectX::LoadFromWICFile(input, wic, &meta, src);
	if (FAILED(hr)) return hr;
	if (meta.dimension != DirectX::TEX_DIMENSION_TEXTURE2D || meta.arraySize != 1 || meta.IsCubemap() || meta.IsPMAlpha())
		return E_INVALIDARG;

	// Extract red explicitly. A generic RGB-to-R conversion can take luminance instead.
	auto images = src.GetImages();
	switch (format)
	{
		case DXGI_FORMAT_BC4_UNORM:
		{
			// Single-channel input is already the required representation.
			if (meta.format == DXGI_FORMAT_R8_UNORM) break;
			if (meta.format != DXGI_FORMAT_R8G8B8A8_UNORM) return E_INVALIDARG;
			meta.format = DXGI_FORMAT_R8_UNORM;
			meta.SetAlphaMode(DirectX::TEX_ALPHA_MODE_OPAQUE);
			hr = red.Initialize(meta);
			if (FAILED(hr)) return hr;
			for (size_t i = 0; i != meta.mipLevels; ++i)
			{
				// Preserve every level's independent authored red plane.
				auto const& dst = red.GetImages()[i];
				for (size_t y = 0; y != dst.height; ++y)
				{
					// Ignore green, blue and alpha even if their bytes differ from red.
					for (size_t x = 0; x != dst.width; ++x)
						dst.pixels[y * dst.rowPitch + x] = images[i].pixels[y * images[i].rowPitch + x * 4];
				}
			}
			images = red.GetImages();
			break;
		}
		case DXGI_FORMAT_BC7_UNORM:
		{
			// Keep all XYZ components; no normal component is reconstructed.
			if (meta.format != DXGI_FORMAT_R8G8B8A8_UNORM) return E_INVALIDARG;
			break;
		}
		case DXGI_FORMAT_BC7_UNORM_SRGB:
		{
			// Colour codes are sRGB, but opacity or roughness is linear. Tagging the source does not convert the bytes.
			if (meta.format != DXGI_FORMAT_R8G8B8A8_UNORM && meta.format != DXGI_FORMAT_R8G8B8A8_UNORM_SRGB) return E_INVALIDARG;
			src.OverrideFormat(DXGI_FORMAT_R8G8B8A8_UNORM_SRGB);
			meta = src.GetMetadata();
			meta.SetAlphaMode(roughness ? DirectX::TEX_ALPHA_MODE_CUSTOM : DirectX::TEX_ALPHA_MODE_STRAIGHT);
			if (roughness)
			{
				// Combine same-size authored texels before filtering so roughness has exactly the colour image's mip footprints.
				DirectX::ScratchImage scalar;
				hr = DirectX::LoadFromWICFile(roughness, wic, nullptr, scalar);
				if (FAILED(hr)) return hr;
				auto const& mask = scalar.GetImages()[0];
				if (mask.width != meta.width || mask.height != meta.height || (mask.format != DXGI_FORMAT_R8_UNORM && mask.format != DXGI_FORMAT_R8G8B8A8_UNORM))
					return E_INVALIDARG;

				for (size_t y = 0; y != mask.height; ++y)
				{
					// Never take green, luminance, or the mask's own alpha.
					auto in = mask.pixels + y * mask.rowPitch;
					auto out = images[0].pixels + y * images[0].rowPitch;
					auto step = DirectX::BitsPerPixel(mask.format) / 8;
					for (size_t x = 0; x != mask.width; ++x)
						out[4*x + 3] = in[step*x];
				}
			}
			break;
		}
		default: return E_INVALIDARG;
	}

	// Filter colour in linear light and straight alpha separately; numerical normals are never normalised or gamma corrected.
	if (!authored && (meta.width != 1 || meta.height != 1))
	{
		// The DirectXTex box kernel is defined for power-of-two dimensions. Triangle handles other dimensions, including unequal axes.
		auto kernel = std::has_single_bit(meta.width) && std::has_single_bit(meta.height) ? DirectX::TEX_FILTER_BOX : DirectX::TEX_FILTER_TRIANGLE;
		auto filter = kernel | DirectX::TEX_FILTER_FORCE_NON_WIC | DirectX::TEX_FILTER_SEPARATE_ALPHA;
		hr = DirectX::GenerateMipMaps(images, 1, meta, filter, 0, chain);
		if (FAILED(hr)) return hr;
		meta.mipLevels = chain.GetMetadata().mipLevels;
		images = chain.GetImages();
	}

	// A lossless fallback writes precisely the same logical levels that were screened, with the same transfer function.
	DirectX::Blob blob;
	hr = Encode(images, meta, format, format == DXGI_FORMAT_BC7_UNORM, blob);
	auto outcome = hr;
	if (hr == S_FALSE)
		hr = DirectX::SaveToDDSMemory(images, meta.mipLevels, meta, DirectX::DDS_FLAGS_FORCE_DX10_EXT_MISC2, blob);

	if (FAILED(hr)) return hr;
	FILE* file = nullptr;
	if (_wfopen_s(&file, output, L"wb") != 0) return HRESULT_FROM_WIN32(ERROR_OPEN_FAILED);
	auto written = fwrite(blob.GetBufferPointer(), 1, blob.GetBufferSize(), file);
	return fclose(file) == 0 && written == blob.GetBufferSize() ? outcome : HRESULT_FROM_WIN32(ERROR_WRITE_FAULT);
}
