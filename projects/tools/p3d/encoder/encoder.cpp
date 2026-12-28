#include "encoder.h"
#include <DirectXTex.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <bit>
#include <numbers>
#include <string_view>

namespace
{
	// Compare the two directions the material shader would see at unit normal scale.
	double NormalError(double ax, double ay, uint8_t const* b)
	{
		// Rebuild positive Z. Quantisation can move XY outside the unit circle, where the shader clamps Z to zero and normalises.
		auto bx = b[0] / 127.5 - 1, by = b[1] / 127.5 - 1;
		auto aa = ax*ax + ay*ay, bb = bx*bx + by*by;
		auto az = std::sqrt(std::max(0., 1 - aa)), bz = std::sqrt(std::max(0., 1 - bb));
		auto cosine = (ax*bx + ay*by + az*bz) / std::sqrt(std::max(1., aa) * std::max(1., bb));
		return std::acos(std::clamp(cosine, -1., 1.)) * (180. / std::numbers::pi);
	}

	// Screen an entire decoded mip, including hidden colour under transparent alpha.
	bool MeetsQuality(DirectX::Image const& src, DirectX::Image const& decoded, bool normal, bool material, bool opaque_colour)
	{
		// Model normals use only XY. Standalone XYZ textures and numerical maps retain their stricter component limits.
		auto xy = normal && material;
		auto colour = material && DirectX::IsSRGB(src.format);
		auto degrees = 0.;
		size_t over_ten = 0;
		std::array<uint64_t, 3> squared = {};
		auto stride = DirectX::BitsPerPixel(src.format) / 8;
		auto lanes = std::min<size_t>(stride, 3);
		for (size_t y = 0; y != src.height; ++y)
		{
			// Both pitches are independent; the last block of a small mip still describes only its logical texels.
			auto a = src.pixels + y * src.rowPitch;
			auto b = decoded.pixels + y * decoded.rowPitch;
			for (size_t x = 0; x != src.width; ++x, a += stride, b += 4)
			{
				// Count errors beyond the percentile limit without sorting or allocating one angle per texel.
				if (xy)
				{
					// The shader ignores Z and alpha, even when the source has four lanes.
					auto wide = src.format == DXGI_FORMAT_R16G16B16A16_UNORM;
					auto ax = wide ? (a[0] + 256 * a[1]) / 32767.5 : a[0] / 127.5;
					auto ay = wide ? (a[2] + 256 * a[3]) / 32767.5 : a[1] / 127.5;
					auto error = NormalError(ax - 1, ay - 1, b);
					degrees += error;
					over_ten += error > 10.;
					continue;
				}

				// Exact alpha also preserves filtered cutout coverage and any packed scalar in alpha.
				if (!opaque_colour && stride == 4 && a[3] != b[3])
					return false;

				for (size_t c = 0; c != lanes; ++c)
				{
					// Only model colour uses a joint RGB error budget instead of individual component limits.
					auto delta = int(a[c]) - int(b[c]);
					if (!colour && std::abs(delta) > 16)
						return false;

					squared[c] += delta * delta;
				}
				if (normal)
				{
					// Standalone normal textures retain all three signed XYZ components.
					auto dot = 0., aa = 0., bb = 0.;
					for (size_t c = 0; c != 3; ++c)
					{
						// The common factor of 255 cancels when comparing directions.
						auto u = 2 * a[c] - 255;
						auto v = 2 * b[c] - 255;
						dot += u*v; aa += u*u; bb += v*v;
					}
					if (dot < 0.998629535 * std::sqrt(aa * bb)) // cos(3 degrees)
						return false;
				}
			}
		}

		// Limit mean direction error to 2 degrees and the 99th percentile to 10 degrees. Colour allows four sRGB codes RMS.
		auto count = src.width * src.height;
		if (xy)
			return degrees <= 2. * double(count) && over_ten <= count / 100;

		if (colour)
			return squared[0] + squared[1] + squared[2] <= 3ull * 16 * count;

		// No numerical or standalone channel may exceed three codes RMS on any individual mip.
		return *std::max_element(squared.begin(), squared.end()) <= 9ull * count;
	}

	// Return a DDS only if every supplied level survives compression within the cook's quality limits.
	HRESULT Encode(DirectX::Image const* images, DirectX::TexMetadata const& meta, DXGI_FORMAT format, bool normal, bool material, bool opaque_colour, DirectX::Blob& result) noexcept
	{
		// Portable BC resources have block-aligned base dimensions. Smaller levels inside the chain need no padding from the caller.
		if ((meta.width % 4) || (meta.height % 4))
			return S_FALSE;

		// Exhaustively search BC7 modes on the CPU; parallelism is inside one encoder invocation, not one process per image.
		auto flags = DirectX::TEX_COMPRESS_PARALLEL | DirectX::TEX_COMPRESS_BC7_USE_3SUBSETS;
		if (!DirectX::IsSRGB(format))
			flags |= DirectX::TEX_COMPRESS_UNIFORM;

		auto out_format = DirectX::IsSRGB(format) ? DXGI_FORMAT_R8G8B8A8_UNORM_SRGB : DXGI_FORMAT_R8G8B8A8_UNORM;
		DirectX::ScratchImage compressed;
		auto hr = DirectX::Compress(images, meta.mipLevels, meta, format, flags, DirectX::TEX_THRESHOLD_DEFAULT, compressed);
		if (FAILED(hr)) return hr;
		for (size_t i = 0; i != meta.mipLevels; ++i)
		{
			// Compare the actual GPU blocks, keeping only one expanded mip in memory.
			DirectX::ScratchImage decoded;
			hr = DirectX::Decompress(compressed.GetImages()[i], out_format, decoded);
			if (FAILED(hr)) return hr;
			// BC7 can decode a nominally white alpha as 254. Only a declared opaque colour view ignores that difference.
			if (!MeetsQuality(images[i], *decoded.GetImages(), normal, material, opaque_colour)) return S_FALSE;
		}

		// Always name the precise DXGI format and the alpha interpretation in the DDS.
		auto out_meta = meta;
		out_meta.format = format;
		if (normal && material) out_meta.SetAlphaMode(DirectX::TEX_ALPHA_MODE_OPAQUE);
		return DirectX::SaveToDDSMemory(compressed.GetImages(), meta.mipLevels, out_meta, DirectX::DDS_FLAGS_FORCE_DX10_EXT_MISC2, result);
	}
	// Deliver the DDS through a system allocator, not either module's C++ heap.
	HRESULT CopyDDS(DirectX::Blob& blob, void** dds, size_t* size) noexcept
	{
		// Transfer ownership only on success.
		*size = blob.GetBufferSize();
		*dds = CoTaskMemAlloc(*size);
		if (!*dds) return E_OUTOFMEMORY;
		std::memcpy(*dds, blob.GetBufferPointer(), *size);
		return S_OK;
	}

	// Compact an opaque RGBA8 image when one or two RGB lanes are white everywhere.
	HRESULT PackLinear(DirectX::ScratchImage& image, uint8_t& white) noexcept
	{
		// A byte survives this intersection as 255 only if it was white in every texel.
		auto const& src = *image.GetImages();
		uint32_t common = 0xffffffffu;
		for (size_t y = 0; y != src.height; ++y)
		{
			// ScratchImage aligns each RGBA8 row to a whole pixel.
			auto row = reinterpret_cast<uint32_t const*>(src.pixels + y * src.rowPitch);
			for (size_t x = 0; x != src.width; ++x)
				common &= row[x];
		}

		// Keep active channels in RGB order. The material sampler restores omitted channels and alpha to one.
		unsigned mask = 0;
		for (unsigned i = 0; i != 3; ++i)
		{
			// Bits 0..2 map to red, green and blue.
			if (((common >> (8 * i)) & 255) == 255)
				mask |= 1u << i;
		}
		if ((common >> 24) != 255 || mask == 0 || mask == 7)
			return S_FALSE;

		// Copy source bytes directly; a general RGB conversion can take luminance instead.
		DirectX::ScratchImage packed;
		auto format = std::popcount(mask) == 1 ? DXGI_FORMAT_R8G8_UNORM : DXGI_FORMAT_R8_UNORM;
		auto hr = packed.Initialize2D(format, src.width, src.height, 1, 1);
		if (FAILED(hr)) return hr;
		for (size_t y = 0; y != src.height; ++y)
		{
			// Input and output pitches need not match.
			auto in = src.pixels + y * src.rowPitch;
			auto out = packed.GetPixels() + y * packed.GetImages()->rowPitch;
			for (size_t x = 0; x != src.width; ++x, in += 4)
			{
				// Store exactly one or two components.
				if (!(mask & 1)) *out++ = in[0];
				if (!(mask & 2)) *out++ = in[1];
				if (!(mask & 4)) *out++ = in[2];
			}
		}
		white = uint8_t(mask);
		image = std::move(packed);
		return S_OK;
	}
}

HRESULT EncodeMaterial(uint8_t const* data, size_t length, EMaterialImage recipe, uint8_t* white, void** dds, size_t* size) noexcept
{
	// Preserve the renderer's WIC precision and single-channel grayscale semantics. Only RGBA8 is eligible for repacking.
	DirectX::ScratchImage src;
	auto hr = DirectX::LoadFromWICMemory(data, length, DirectX::WIC_FLAGS_FORCE_RGB | DirectX::WIC_FLAGS_IGNORE_SRGB, nullptr, src);
	if (FAILED(hr)) return hr;
	*white = 0;
	auto rgba = src.GetMetadata().format == DXGI_FORMAT_R8G8B8A8_UNORM;
	auto format = DXGI_FORMAT_UNKNOWN;
	auto resize = false;
	switch (recipe)
	{
		case EMaterialImage::OpaqueColour:
		case EMaterialImage::AlphaColour:
		{
			// Colour codes are sRGB. Only opaque views can discard authoring data in alpha.
			if (!rgba) break;
			src.OverrideFormat(DXGI_FORMAT_R8G8B8A8_UNORM_SRGB);
			format = DXGI_FORMAT_BC7_UNORM_SRGB;
			if (recipe == EMaterialImage::OpaqueColour)
			{
				// Give BC7 all available precision for RGB and keep opaque and transparent uses independent.
				for (size_t i = 3; i < src.GetPixelsSize(); i += 4)
					src.GetPixels()[i] = 255;
			}
			resize = recipe == EMaterialImage::OpaqueColour;
			break;
		}
		case EMaterialImage::NormalXY:
		{
			// BC5 reads red and green directly. Both model shaders rebuild positive Z from the sampled XY.
			if (rgba || src.GetMetadata().format == DXGI_FORMAT_R16G16B16A16_UNORM) format = DXGI_FORMAT_BC5_UNORM;
			resize = true;
			break;
		}
		case EMaterialImage::Linear:
		case EMaterialImage::PackOnly:
		{
			// Retain the packed layout even if its block encoding fails the numerical error limits.
			hr = rgba ? PackLinear(src, *white) : S_FALSE;
			if (FAILED(hr)) return hr;
			if (recipe == EMaterialImage::PackOnly)
			{
				// A pack-only caller retains the original bitmap when no lanes can be removed.
				if (hr == S_FALSE) return hr;
				break;
			}
			if (rgba)
				format = !*white ? DXGI_FORMAT_BC7_UNORM : src.GetMetadata().format == DXGI_FORMAT_R8_UNORM ? DXGI_FORMAT_BC4_UNORM : DXGI_FORMAT_BC5_UNORM;

			break;
		}
		case EMaterialImage::Lossless: { break; }
		default: return E_INVALIDARG;
	}

	// A model bitmap contributes one level. Resize only the BC candidate, never the lossless fallback or a coverage-bearing alpha plane.
	auto meta = src.GetMetadata();
	if (meta.format == DXGI_FORMAT_R8G8B8A8_UNORM_SRGB)
		meta.SetAlphaMode(resize ? DirectX::TEX_ALPHA_MODE_OPAQUE : DirectX::TEX_ALPHA_MODE_STRAIGHT);

	DirectX::Blob blob;
	hr = S_FALSE;
	if (format != DXGI_FORMAT_UNKNOWN)
	{
		// Resample to a whole block rather than padding the UV domain with a visible border.
		auto candidate = meta;
		auto images = src.GetImages();
		DirectX::ScratchImage aligned;
		if (resize && (meta.width % 4 || meta.height % 4))
		{
			// Filtering respects the source transfer function, including linear XY for normals.
			candidate.width = (meta.width + 3) / 4 * 4;
			candidate.height = (meta.height + 3) / 4 * 4;
			hr = DirectX::Resize(*images, candidate.width, candidate.height, DirectX::TEX_FILTER_LINEAR | DirectX::TEX_FILTER_FORCE_NON_WIC, aligned);
			if (FAILED(hr)) return hr;
			images = aligned.GetImages();
		}
		hr = Encode(images, candidate, format, recipe == EMaterialImage::NormalXY, true, recipe == EMaterialImage::OpaqueColour, blob);
	}
	if (hr == S_FALSE)
		hr = DirectX::SaveToDDSMemory(src.GetImages(), 1, meta, DirectX::DDS_FLAGS_FORCE_DX10_EXT_MISC2, blob);

	return FAILED(hr) ? hr : CopyDDS(blob, dds, size);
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
		case DXGI_FORMAT_BC5_UNORM:
		{
			// An unpacked normal also has XY in the first two lanes.
			if (meta.format != DXGI_FORMAT_R8G8_UNORM && !(normal && meta.format == DXGI_FORMAT_R8G8B8A8_UNORM)) return S_FALSE;
			break;
		}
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
	DirectX::Blob blob;
	hr = Encode(src.GetImages(), src.GetMetadata(), dst_format, normal, true, false, blob);
	return hr == S_OK ? CopyDDS(blob, dds, size) : hr;
}

HRESULT CookTextureFile(wchar_t const* input, wchar_t const* output, DXGI_FORMAT format, wchar_t const* roughness) noexcept
{
	// DDS levels are authored data. Only bitmap inputs request new levels.
	auto name = std::wstring_view(input);
	auto authored = name.size() >= 4 && _wcsicmp(input + name.size() - 4, L".dds") == 0;
	auto bgra = format == DXGI_FORMAT_B8G8R8A8_UNORM;
	if (bgra && authored) return E_INVALIDARG;
	if (roughness && (format != DXGI_FORMAT_BC7_UNORM_SRGB || authored)) return E_INVALIDARG;
	DirectX::ScratchImage src, converted, chain;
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
		case DXGI_FORMAT_B8G8R8A8_UNORM:
		{
			// Preserve straight alpha and the source codes, including RGB under fully transparent pixels.
			hr = DirectX::Convert(*images, format, DirectX::TEX_FILTER_FORCE_NON_WIC, DirectX::TEX_THRESHOLD_DEFAULT, converted);
			if (FAILED(hr)) return hr;
			images = converted.GetImages();
			meta = converted.GetMetadata();
			meta.SetAlphaMode(DirectX::TEX_ALPHA_MODE_STRAIGHT);
			break;
		}
		case DXGI_FORMAT_BC4_UNORM:
		{
			// Single-channel input is already the required representation.
			if (meta.format == DXGI_FORMAT_R8_UNORM) break;
			if (meta.format != DXGI_FORMAT_R8G8B8A8_UNORM) return E_INVALIDARG;
			meta.format = DXGI_FORMAT_R8_UNORM;
			meta.SetAlphaMode(DirectX::TEX_ALPHA_MODE_OPAQUE);
			hr = converted.Initialize(meta);
			if (FAILED(hr)) return hr;
			for (size_t i = 0; i != meta.mipLevels; ++i)
			{
				// Preserve every level's independent authored red plane.
				auto const& dst = converted.GetImages()[i];
				for (size_t y = 0; y != dst.height; ++y)
				{
					// Ignore green, blue and alpha even if their bytes differ from red.
					for (size_t x = 0; x != dst.width; ++x)
						dst.pixels[y * dst.rowPitch + x] = images[i].pixels[y * images[i].rowPitch + x * 4];
				}
			}
			images = converted.GetImages();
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
	if (!bgra && !authored && (meta.width != 1 || meta.height != 1))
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
	hr = bgra ? S_FALSE : Encode(images, meta, format, format == DXGI_FORMAT_BC7_UNORM, false, false, blob);
	auto outcome = hr;
	if (hr == S_FALSE)
		hr = DirectX::SaveToDDSMemory(images, meta.mipLevels, meta, DirectX::DDS_FLAGS_FORCE_DX10_EXT_MISC2, blob);

	if (FAILED(hr)) return hr;
	FILE* file = nullptr;
	if (_wfopen_s(&file, output, L"wb") != 0) return HRESULT_FROM_WIN32(ERROR_OPEN_FAILED);
	auto written = fwrite(blob.GetBufferPointer(), 1, blob.GetBufferSize(), file);
	return fclose(file) == 0 && written == blob.GetBufferSize() ? outcome : HRESULT_FROM_WIN32(ERROR_WRITE_FAULT);
}
