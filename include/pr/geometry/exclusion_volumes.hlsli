//*********************************************
// Geometry
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Exclusion volumes are simple shapes, each tagged with selection bits (its mask). A point is excluded for a query mask when any volume whose mask
// shares a bit with the query mask contains the point, so overlapping volumes combine as a union. The geometry gives the bits no meaning; each
// consumer decides what a bit selects, for example whether a volume removes terrain, water, or contacts.
//
// This file defines the single-precision blob that ExclusionSet::Local() prepares, ExclusionContains() for point tests, and ExclusionMayOverlap()
// for conservative axis-aligned box overlap tests.
// The same reader compiles as HLSL (any stage; HLSL 2021, so templates are available) and as C++ (see ExclusionBlobView), so CPU tests can check
// the shader arithmetic without a GPU. In HLSL the blob is read from a ByteAddressBuffer or RWByteAddressBuffer at a caller-chosen byte offset.
#ifndef PR_GEOMETRY_EXCLUSION_VOLUMES_HLSLI
#define PR_GEOMETRY_EXCLUSION_VOLUMES_HLSLI
#ifdef __cplusplus
#include <span>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <type_traits>
#include "pr/hlsl/interop.hlsli"
namespace pr::geometry::shared
{
	// The using-declarations hide the global C library overloads, which would otherwise make these calls ambiguous.
	using namespace pr::hlsl;
	using pr::hlsl::abs;
	using pr::hlsl::min;
	using pr::hlsl::clamp;
	using pr::hlsl::asfloat;
#endif

// Shape kinds, stored in ExclusionLocalRecord::m_kind.
//  Sphere:     every point within 'radius' of the volume origin.
//  Box:        |x| <= half extent x, |y| <= half extent y, |z| <= half extent z, in volume space.
//  Capsule:    every point within 'radius' of the segment from (0, 0, -half length) to (0, 0, +half length), in volume space.
//  ConvexHull: every point with dot(n, p) <= d for every hull plane (n, d), in volume space.
static const uint ExclusionShapeSphere = 0;
static const uint ExclusionShapeBox = 1;
static const uint ExclusionShapeCapsule = 2;
static const uint ExclusionShapeConvexHull = 3;

// The most planes that one convex hull volume may have.
static const uint ExclusionMaxHullPlanes = 64;

// Byte layout of the single-precision exclusion blob. All members are 32-bit scalars. The blob is a header, a uniform XY grid of cells, an index list,
// the volume records, then the hull planes. Positions are relative to the blob's origin in X and Y; Z is absolute. Each cell lists every volume whose
// XY bounds, widened by a margin that covers single-precision rounding, overlap the cell. A point outside the grid or outside [m_min_z, m_max_z] is in
// no volume. A blob with zero volumes is a header only, and every other member is then zero.
struct ExclusionLocalHeader
{
	uint m_volume_count;    // Number of volume records. Zero means no volumes, and nothing else is valid.
	uint m_cells_x;         // Grid cells along X.
	uint m_cells_y;         // Grid cells along Y.
	float m_cell_size;      // Grid cell side length in metres.
	float m_grid_origin_x;  // Local X of the grid's minimum corner.
	float m_grid_origin_y;  // Local Y of the grid's minimum corner.
	uint m_indices_offset;  // Byte offset of the index list from the start of the blob.
	uint m_records_offset;  // Byte offset of the volume records from the start of the blob.
	uint m_planes_offset;   // Byte offset of the hull planes from the start of the blob.
	uint m_mask_union;      // The union of every volume's mask, so a query for an absent mask returns at once.
	float m_min_z;          // Lowest Z of any volume, less the margin.
	float m_max_z;          // Highest Z of any volume, plus the margin.
};

// One volume in the blob. The rows map a blob-local position p to volume space: v.i = dot(row_i.xyz, p) + row_i.w.
// 'm_bound_*' is a sphere about the volume, in blob-local space and widened by the margin, that rejects points before the shape test.
// Shape parameters: Sphere (radius, 0, 0), Box (half extents x, y, z), Capsule (radius, half length, 0), ConvexHull (0, 0, 0).
// Hull volumes own 'm_plane_count' planes from plane number 'm_plane_first'. Each plane is four floats (n.x, n.y, n.z, d) in volume space.
struct ExclusionLocalRecord
{
	float m_row0[4];
	float m_row1[4];
	float m_row2[4];
	float m_bound_x;
	float m_bound_y;
	float m_bound_z;
	float m_bound_radius;
	uint m_mask;
	uint m_kind;
	float m_param0;
	float m_param1;
	float m_param2;
	uint m_plane_first;
	uint m_plane_count;
	uint m_reserved;
};

// Byte sizes of the blob parts. Each cell is a (first index, index count) pair into the index list; each index is one volume record number.
static const uint ExclusionHeaderSize = 48;
static const uint ExclusionCellSize = 8;
static const uint ExclusionRecordSize = 96;
static const uint ExclusionPlaneSize = 16;

// Return true if the volume record at byte 'record' contains 'position'. 'planes' is the byte offset of the blob's hull planes.
template <typename ExclusionBuffer>
bool ExclusionRecordContains(ExclusionBuffer blob, uint record, uint planes, float px, float py, float pz, uint mask)
{
	// Reject volumes of other masks, then points outside the bounding sphere, before transforming the point.
	uint4 info = blob.Load4(record + 64);
	if ((info.x & mask) == 0)
		return false;

	float4 bound = asfloat(blob.Load4(record + 48));
	float bx = px - bound.x;
	float by = py - bound.y;
	float bz = pz - bound.z;
	if (bx * bx + by * by + bz * bz > bound.w * bound.w)
		return false;

	// Move the point into volume space.
	float4 row0 = asfloat(blob.Load4(record + 0));
	float4 row1 = asfloat(blob.Load4(record + 16));
	float4 row2 = asfloat(blob.Load4(record + 32));
	float vx = row0.x * px + row0.y * py + row0.z * pz + row0.w;
	float vy = row1.x * px + row1.y * py + row1.z * pz + row1.w;
	float vz = row2.x * px + row2.y * py + row2.z * pz + row2.w;
	float param0 = asfloat(info.z);
	float param1 = asfloat(info.w);

	// Test the shape. Points on the boundary are inside.
	switch (info.y)
	{
		case ExclusionShapeSphere:
		{
			// Inside when within the radius of the origin.
			return vx * vx + vy * vy + vz * vz <= param0 * param0;
		}
		case ExclusionShapeBox:
		{
			// Inside when within every half extent.
			float param2 = asfloat(blob.Load(record + 80));
			return abs(vx) <= param0 && abs(vy) <= param1 && abs(vz) <= param2;
		}
		case ExclusionShapeCapsule:
		{
			// Inside when within the radius of the nearest point on the axis segment.
			float dz = vz - clamp(vz, -param1, param1);
			return vx * vx + vy * vy + dz * dz <= param0 * param0;
		}
		case ExclusionShapeConvexHull:
		{
			// Inside when behind every plane. The plane count is bounded so a malformed blob cannot cause an unbounded loop.
			uint3 range = blob.Load3(record + 80);
			uint count = min(range.z, ExclusionMaxHullPlanes);
			for (uint i = 0; i != count; ++i)
			{
				// Reject at the first plane that the point is in front of.
				float4 plane = asfloat(blob.Load4(planes + (range.y + i) * ExclusionPlaneSize));
				if (plane.x * vx + plane.y * vy + plane.z * vz > plane.w)
					return false;
			}
			return true;
		}
		default:
		{
			// Unknown kinds contain nothing.
			return false;
		}
	}
}

// Return true if 'position' (blob-local X and Y, absolute Z) lies inside any volume of the blob at byte 'offset' whose mask shares a bit with 'mask'.
// A header-only blob returns false after one read. Otherwise the point is tested only against the volumes listed in its grid cell.
template <typename ExclusionBuffer>
bool ExclusionContains(ExclusionBuffer blob, uint offset, float3 position, uint mask)
{
	// An empty blob, a mask that no volume has, and a height outside every volume return at once.
	uint4 h0 = blob.Load4(offset + 0);
	if (h0.x == 0)
		return false;

	uint4 h2 = blob.Load4(offset + 32);
	if ((h2.y & mask) == 0 || !(position.z >= asfloat(h2.z) && position.z <= asfloat(h2.w)))
		return false;

	// Find the grid cell. The negated comparison also rejects non-finite positions. The clamp guards against rounding at the far edge.
	uint4 h1 = blob.Load4(offset + 16);
	float cell_size = asfloat(h0.w);
	float gx = (position.x - asfloat(h1.x)) / cell_size;
	float gy = (position.y - asfloat(h1.y)) / cell_size;
	if (!(gx >= 0.0f && gx < (float)h0.y && gy >= 0.0f && gy < (float)h0.z))
		return false;

	uint cx = min((uint)gx, h0.y - 1);
	uint cy = min((uint)gy, h0.z - 1);
	uint2 cell = blob.Load2(offset + ExclusionHeaderSize + (cy * h0.y + cx) * ExclusionCellSize);

	// Test the volumes listed in the cell; the first that contains the point decides.
	for (uint i = 0; i != cell.y; ++i)
	{
		// Each index names one volume record.
		uint index = blob.Load(offset + h1.z + (cell.x + i) * 4);
		if (ExclusionRecordContains(blob, offset + h1.w + index * ExclusionRecordSize, offset + h2.x, position.x, position.y, position.z, mask))
			return true;
	}
	return false;
}

// Return whether a finite, ordered axis-aligned box may overlap a volume selected by 'mask'. Coordinates use blob-local X/Y and absolute Z.
// Grid candidates are tested against their bounding spheres, so true permits false positives but false rules out overlap.
template <typename ExclusionBuffer>
bool ExclusionMayOverlap(ExclusionBuffer blob, uint offset, float3 bounds_min, float3 bounds_max, uint mask)
{
	// Empty blobs, absent masks and disjoint height ranges cannot overlap.
	uint4 h0 = blob.Load4(offset);
	if (h0.x == 0)
		return false;

	uint4 h2 = blob.Load4(offset + 32);
	if ((h2.y & mask) == 0 || bounds_max.z < asfloat(h2.z) || bounds_min.z > asfloat(h2.w))
		return false;

	// Restrict traversal to the cells touched by the box, including boxes that extend outside the grid.
	uint4 h1 = blob.Load4(offset + 16);
	float cell_size = asfloat(h0.w);
	float gx0 = (bounds_min.x - asfloat(h1.x)) / cell_size;
	float gy0 = (bounds_min.y - asfloat(h1.y)) / cell_size;
	float gx1 = (bounds_max.x - asfloat(h1.x)) / cell_size;
	float gy1 = (bounds_max.y - asfloat(h1.y)) / cell_size;
	if (gx1 < 0.0f || gy1 < 0.0f || gx0 >= (float)h0.y || gy0 >= (float)h0.z)
		return false;

	uint cx0 = min((uint)clamp(gx0, 0.0f, (float)h0.y), h0.y - 1);
	uint cy0 = min((uint)clamp(gy0, 0.0f, (float)h0.z), h0.z - 1);
	uint cx_end = min((uint)clamp(gx1, 0.0f, (float)h0.y), h0.y - 1) + 1;
	uint cy_end = min((uint)clamp(gy1, 0.0f, (float)h0.z), h0.z - 1) + 1;
	for (uint cy = cy0; cy != cy_end; ++cy)
	{
		// Each row visits only cells in the box's horizontal range.
		for (uint cx = cx0; cx != cx_end; ++cx)
		{
			// A candidate may occur in multiple cells; the first overlapping bound ends the query.
			uint2 cell = blob.Load2(offset + ExclusionHeaderSize + (cy * h0.y + cx) * ExclusionCellSize);
			for (uint i = 0; i != cell.y; ++i)
			{
				// Reject other masks before loading the conservative volume bound.
				uint index = blob.Load(offset + h1.z + (cell.x + i) * 4);
				uint record = offset + h1.w + index * ExclusionRecordSize;
				if ((blob.Load(record + 64) & mask) == 0)
					continue;

				float4 bound = asfloat(blob.Load4(record + 48));
				float dx = bound.x - clamp(bound.x, bounds_min.x, bounds_max.x);
				float dy = bound.y - clamp(bound.y, bounds_min.y, bounds_max.y);
				float dz = bound.z - clamp(bound.z, bounds_min.z, bounds_max.z);
				if (dx * dx + dy * dy + dz * dz <= bound.w * bound.w)
					return true;
			}
		}
	}
	return false;
}

#ifdef __cplusplus

	// A read-only view of an exclusion blob in CPU memory, with the ByteAddressBuffer loads that the shared queries use.
	// Byte offsets must be multiples of 4 and inside the blob.
	struct ExclusionBlobView
	{
		std::span<std::byte const> m_bytes;

		// Return the 32-bit word at byte 'byte_offset'.
		uint Load(uint byte_offset) const
		{
			// Copy rather than cast, so the blob needs no particular alignment.
			uint value;
			std::memcpy(&value, m_bytes.data() + byte_offset, sizeof(value));
			return value;
		}

		// Return the two words from byte 'byte_offset'.
		uint2 Load2(uint byte_offset) const
		{
			// Read each word in turn.
			return uint2(Load(byte_offset), Load(byte_offset + 4));
		}

		// Return the three words from byte 'byte_offset'.
		uint3 Load3(uint byte_offset) const
		{
			// Read each word in turn.
			return uint3(Load(byte_offset), Load(byte_offset + 4), Load(byte_offset + 8));
		}

		// Return the four words from byte 'byte_offset'.
		uint4 Load4(uint byte_offset) const
		{
			// Read each word in turn.
			return uint4(Load(byte_offset), Load(byte_offset + 4), Load(byte_offset + 8), Load(byte_offset + 12));
		}
	};

	static_assert(sizeof(ExclusionLocalHeader) == ExclusionHeaderSize && offsetof(ExclusionLocalHeader, m_planes_offset) == 32 && offsetof(ExclusionLocalHeader, m_min_z) == 40);
	static_assert(sizeof(ExclusionLocalRecord) == ExclusionRecordSize && offsetof(ExclusionLocalRecord, m_bound_x) == 48 && offsetof(ExclusionLocalRecord, m_mask) == 64 && offsetof(ExclusionLocalRecord, m_param2) == 80);
	static_assert(std::is_trivially_copyable_v<ExclusionLocalHeader> && std::is_trivially_copyable_v<ExclusionLocalRecord>);

	// Return true if every read that ExclusionContains can make of 'blob' stays inside it: the sections fit, every cell's index range and every
	// index are in range, and every hull's plane range is inside the plane section. Use it where a blob crosses a trust boundary, such as before
	// a GPU buffer without bounds checking reads it. It does not check that the volumes themselves are meaningful.
	inline bool ExclusionBlobWellFormed(std::span<std::byte const> blob)
	{
		// The blob is whole words and holds at least a header. A header with no volumes is complete.
		auto const size = static_cast<uint64_t>(blob.size());
		if (size % 4 != 0 || size < ExclusionHeaderSize)
			return false;

		ExclusionLocalHeader header;
		std::memcpy(&header, blob.data(), sizeof(header));
		if (header.m_volume_count == 0)
			return true;

		// The sections must be aligned, ordered, and large enough for the counts the header gives.
		auto const cell_count = static_cast<uint64_t>(header.m_cells_x) * header.m_cells_y;
		auto const cells_end = ExclusionHeaderSize + cell_count * ExclusionCellSize;
		auto const records_end = static_cast<uint64_t>(header.m_records_offset) + static_cast<uint64_t>(header.m_volume_count) * ExclusionRecordSize;
		if (header.m_cells_x == 0 || header.m_cells_y == 0 || !(header.m_cell_size > 0.0f) ||
			header.m_indices_offset % 4 != 0 || header.m_records_offset % 16 != 0 || header.m_planes_offset % 16 != 0 ||
			cells_end > header.m_indices_offset || header.m_indices_offset > header.m_records_offset ||
			records_end > header.m_planes_offset || header.m_planes_offset > size)
			return false;

		// Every cell's index range lies in the index list, and every index names a record.
		auto const view = ExclusionBlobView{blob};
		auto const index_count = (static_cast<uint64_t>(header.m_records_offset) - header.m_indices_offset) / 4;
		for (uint64_t c = 0; c != cell_count; ++c)
		{
			// Check the range, then each index in it.
			auto const cell = view.Load2(static_cast<uint>(ExclusionHeaderSize + c * ExclusionCellSize));
			if (static_cast<uint64_t>(cell.x) + cell.y > index_count)
				return false;

			for (uint i = 0; i != cell.y; ++i)
			{
				// Indices are record numbers.
				if (view.Load(header.m_indices_offset + (cell.x + i) * 4) >= header.m_volume_count)
					return false;
			}
		}

		// Every hull's planes lie in the plane section.
		auto const plane_count = (size - header.m_planes_offset) / ExclusionPlaneSize;
		for (uint r = 0; r != header.m_volume_count; ++r)
		{
			// Only hulls read planes, and they read at most ExclusionMaxHullPlanes of them.
			auto const record = header.m_records_offset + r * ExclusionRecordSize;
			if (view.Load(record + 68) != ExclusionShapeConvexHull)
				continue;

			auto const range = view.Load3(record + 80);
			if (static_cast<uint64_t>(range.y) + std::min(range.z, ExclusionMaxHullPlanes) > plane_count)
				return false;
		}
		return true;
	}
}
#endif
#endif
