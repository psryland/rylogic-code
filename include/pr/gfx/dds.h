// Standard on-disk DDS headers (little endian).
#pragma once
#include <cstdint>
#include <dxgiformat.h>

namespace pr::gfx::dds
{
	// Legacy channel masks, or a FourCC that selects an extended format.
	struct PixelFormat
	{
		uint32_t size, flags, fourCC, RGBBitCount, RBitMask, GBitMask, BBitMask, ABitMask;
	};
	// Fixed DDS header immediately following the four-byte magic. Depth applies only to volume textures.
	struct Header
	{
		uint32_t size, flags, height, width, pitchOrLinearSize, depth, mipMapCount;
		uint32_t reserved1[11];
		PixelFormat ddspf;
		uint32_t caps, caps2, caps3, caps4, reserved2;
	};
	// Follows Header when the FourCC is 'DX10'. The dimension is a resource dimension, not an SRV dimension.
	struct HeaderDXT10
	{
		DXGI_FORMAT dxgiFormat;
		uint32_t resourceDimension, miscFlag, array_size, reserved;
	};
	static_assert(sizeof(Header) == 124 && sizeof(PixelFormat) == 32 && sizeof(HeaderDXT10) == 20);
}
