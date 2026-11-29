#pragma once
#include <windows.h>
#include <dxgiformat.h>
#include <cstdint>

#if defined(P3D_BUILD_ENCODER)
#define P3D_ENCODER extern "C" __declspec(dllexport)
#else
#define P3D_ENCODER extern "C" __declspec(dllimport)
#endif

// Compress a tightly packed 8-bit R, RG or RGBA image into a DDS. S_FALSE means keep the lossless source.
// Colour uses sRGB for both formats. Normal components omitted by the caller must be exactly one.
// On S_OK the caller owns the returned buffer and releases it with CoTaskMemFree.
P3D_ENCODER HRESULT EncodeMaterial(UINT width, UINT height, DXGI_FORMAT src_format, DXGI_FORMAT dst_format, uint8_t const* data, bool normal, void** dds, size_t* size) noexcept;

// Compress a material's existing uncompressed DDS levels when their storage matches the requested lane layout. Ownership follows EncodeMaterial.
P3D_ENCODER HRESULT EncodeMaterialDDS(uint8_t const* data, size_t length, DXGI_FORMAT dst_format, bool normal, void** dds, size_t* size) noexcept;

// Cook a WIC bitmap with a full mip chain or preserve an uncompressed DDS's levels. Only colour WIC input accepts a roughness-red alpha source.
// Both success results write DDS: S_OK for BC and S_FALSE for its lossless fallback.
P3D_ENCODER HRESULT CookTextureFile(wchar_t const* input, wchar_t const* output, DXGI_FORMAT format, wchar_t const* roughness) noexcept;
