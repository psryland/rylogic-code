#pragma once
#include <windows.h>
#include <dxgiformat.h>
#include <cstdint>

#if defined(P3D_BUILD_ENCODER)
#define P3D_ENCODER extern "C" __declspec(dllexport)
#else
#define P3D_ENCODER extern "C" __declspec(dllimport)
#endif

// The material view determines which source components may be discarded.
enum class EMaterialImage
{
	OpaqueColour,
	AlphaColour,
	NormalXY,
	Linear,
	Lossless,
	PackOnly,
};

// Cook a WIC bitmap to a single-level DDS. 'white' returns the omitted RGB lanes as bits 0..2.
// Only PackOnly can return S_FALSE, meaning the source cannot be packed and should be retained.
// On S_OK the caller owns the returned buffer and releases it with CoTaskMemFree.
P3D_ENCODER HRESULT EncodeMaterial(uint8_t const* data, size_t length, EMaterialImage recipe, uint8_t* white, void** dds, size_t* size) noexcept;

// Compress a material's existing uncompressed DDS levels when their storage matches the requested lane layout. Ownership follows EncodeMaterial.
P3D_ENCODER HRESULT EncodeMaterialDDS(uint8_t const* data, size_t length, DXGI_FORMAT dst_format, bool normal, void** dds, size_t* size) noexcept;

// Cook a WIC bitmap with a full mip chain or preserve an uncompressed DDS's levels. Only colour WIC input accepts a roughness-red alpha source.
// BGRA8 accepts only a WIC bitmap and writes one straight-alpha level. Both success results write DDS: S_OK for BC and S_FALSE for uncompressed.
P3D_ENCODER HRESULT CookTextureFile(wchar_t const* input, wchar_t const* output, DXGI_FORMAT format, wchar_t const* roughness) noexcept;
