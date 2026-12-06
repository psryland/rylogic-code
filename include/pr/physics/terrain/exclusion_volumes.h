//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/terrain/forward.h"
#include "pr/physics/terrain/exclusion_volumes.hlsli"

namespace pr::physics::terrain
{
	// The analytic shape of an exclusion volume. See exclusion_volumes.hlsli for the exact containment rule of each shape.
	enum class EExclusionShape : uint32_t
	{
		Sphere = shared::ExclusionShapeSphere,
		Box = shared::ExclusionShapeBox,
		Capsule = shared::ExclusionShapeCapsule,
		ConvexHull = shared::ExclusionShapeConvexHull,
	};

	// The surfaces that an exclusion volume removes. Values are bit masks; 'Both' removes the terrain and the water surface.
	enum class EExclusionMask : uint32_t
	{
		Terrain = shared::ExclusionMaskTerrain,
		Water = shared::ExclusionMaskWater,
		Both = shared::ExclusionMaskBoth,
	};

	// One exclusion volume in world space. Distances are metres. The volume is placed at 'm_position' with orientation 'm_rotation'
	// (a quaternion (x, y, z, w) that need not be unit length but must not be zero). Only the members for 'm_shape' are used:
	//  Sphere:     'm_radius'.
	//  Box:        'm_half_extents' along the volume's local axes.
	//  Capsule:    'm_radius', and 'm_half_length' along the volume's local Z; the axis segment runs from -half length to +half length.
	//  ConvexHull: 'm_hull_points' in volume-local space; the volume is their convex hull. The span is read only while a set is built.
	struct ExclusionVolume
	{
		EExclusionShape m_shape = EExclusionShape::Sphere;
		EExclusionMask m_mask = EExclusionMask::Both;
		v3d m_position = {0, 0, 0};
		math::Quat<double> m_rotation = {0, 0, 0, 1};
		double m_radius = 0;
		v3d m_half_extents = {0, 0, 0};
		double m_half_length = 0;
		std::span<v3d const> m_hull_points;
	};

	// A world-space axis-aligned box. An empty set's bounds have m_min > m_max.
	struct ExclusionBounds
	{
		v3d m_min;
		v3d m_max;
	};

	// A validated set of exclusion volumes, indexed by a uniform XY grid so each query visits only the volumes near the query point.
	// A point is excluded for a mask when any volume whose mask shares a bit with it contains the point; overlapping volumes form a union.
	// An empty set does no work per query. The set keeps its storage between calls to Assign, so a set that is rebuilt every frame stops
	// allocating once its capacity is reached.
	class ExclusionSet
	{
	public:
		inline static int constexpr MaxVolumeCount = 1 << 16;
		inline static int constexpr MaxHullPlanes = shared::ExclusionMaxHullPlanes;
		inline static int constexpr MaxHullPoints = 1024;
		inline static double constexpr MaxCoordinateAbs = 1.0e7;

		// Construct an empty set.
		ExclusionSet() = default;

		// Construct a set from 'volumes'. Throws as for Assign.
		explicit ExclusionSet(std::span<ExclusionVolume const> volumes);

		// Replace the volumes of this set with 'volumes', reusing this set's storage. Every value must be finite; radii and half extents must be
		// positive; capsule half lengths must not be negative; the rotation must not be zero; the mask must be a valid EExclusionMask; a hull needs
		// at least 4 and at most MaxHullPoints points that span a volume, with at most MaxHullPlanes distinct face planes; every volume's bounds must
		// lie within MaxCoordinateAbs of the world origin; and there may be at most MaxVolumeCount volumes. Otherwise this throws invalid_argument
		// and the set is left empty.
		void Assign(std::span<ExclusionVolume const> volumes);

		// Return the number of volumes in the set.
		int Count() const noexcept;

		// Return true if the set has no volumes.
		bool Empty() const noexcept;

		// Return the world-space bounds of every volume in the set.
		ExclusionBounds Bounds() const noexcept;

		// Return true if 'point' lies inside any volume whose mask shares a bit with 'mask'. Points on a volume's boundary are inside.
		// Non-finite points are in no volume.
		bool Contains(v3d point, EExclusionMask mask) const noexcept;

		// Prepare the single-precision blob for ExclusionContains (see exclusion_volumes.hlsli), with X and Y relative to 'origin_xy' and Z absolute.
		// The blob is a whole number of 32-bit words. An empty set gives a header-only blob. A non-finite origin throws invalid_argument.
		std::vector<std::byte> Local(v2d origin_xy) const;

		// As above, but writes into 'blob', reusing its capacity.
		void Local(v2d origin_xy, std::vector<std::byte>& blob) const;

	private:

		// One validated volume with its world-to-volume rotation and world bounds.
		struct Record
		{
			EExclusionShape m_shape;
			uint32_t m_mask;
			v3d m_position;
			double m_rotation[3][3];
			double m_params[3];
			int m_plane_first;
			int m_plane_count;
			double m_bound_radius;
			ExclusionBounds m_bounds;
		};

		// One hull plane (n, d) in volume space.
		struct Plane
		{
			v3d m_normal;
			double m_distance;
		};

		// The placement of a uniform XY grid.
		struct GridLayout
		{
			double m_origin_x;
			double m_origin_y;
			double m_cell_size;
			int m_cells_x;
			int m_cells_y;
		};

		// Grid cell contents, as a range in the index list.
		struct Cell
		{
			uint32_t m_first;
			uint32_t m_count;
		};

		// Choose a grid, in a frame whose XY origin is 'frame_origin', that covers the set's bounds widened by 'margin'.
		// When 'fp32' is true, the grid origin and cell size are exact single-precision values.
		GridLayout ChooseLayout(v2d frame_origin, double margin, bool fp32) const;

		// Fill 'cells' and 'indices' so each cell lists the volumes whose XY bounds, measured from 'frame_origin' and widened by 'margin', overlap it.
		void FillGrid(GridLayout const& layout, v2d frame_origin, double margin, std::vector<Cell>& cells, std::vector<uint32_t>& indices) const;

		// Append the face planes of the convex hull of 'points' to m_planes.
		void AddHullPlanes(std::span<v3d const> points, Record& record);

		// Return true if the record contains the world-space point.
		bool RecordContains(Record const& record, v3d point) const noexcept;

		std::vector<Record> m_records;
		std::vector<Plane> m_planes;
		std::vector<Cell> m_cells;
		std::vector<uint32_t> m_indices;
		GridLayout m_layout = {};
		ExclusionBounds m_bounds = {.m_min = {1, 1, 1}, .m_max = {-1, -1, -1}};
		uint32_t m_mask_union = 0;

		// Working space for hull construction, kept so that rebuilding a set does not allocate once its capacity is reached.
		std::vector<math::Vec4<float>> m_hull_verts;
		std::vector<int> m_hull_vidx;
		std::vector<int> m_hull_faces;
	};
}
