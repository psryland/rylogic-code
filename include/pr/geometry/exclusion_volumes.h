//*********************************************
// Geometry
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Exclusion volumes: simple shapes tagged with selection bits, a validated set with a spatial index for point queries, and the single-precision
// blob that the shared CPU/HLSL reader in exclusion_volumes.hlsli tests points against. See exclusion_volumes.hlsli for the meaning of the mask.
#pragma once
#include <array>
#include <algorithm>
#include <span>
#include <vector>
#include <cstdint>
#include <cstddef>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <format>
#include "pr/common/assert.h"
#include "pr/math/math.h"
#include "pr/geometry/convex_hull.h"
#include "pr/geometry/exclusion_volumes.hlsli"

namespace pr::geometry
{
	// The analytic shape of an exclusion volume. See exclusion_volumes.hlsli for the exact containment rule of each shape.
	enum class EExclusionShape : uint32_t
	{
		Sphere = shared::ExclusionShapeSphere,
		Box = shared::ExclusionShapeBox,
		Capsule = shared::ExclusionShapeCapsule,
		ConvexHull = shared::ExclusionShapeConvexHull,
	};

	// One exclusion volume in world space. Distances are metres. The volume is placed at 'm_position' with orientation 'm_rotation'
	// (a quaternion (x, y, z, w) that need not be unit length but must not be zero). 'm_mask' holds the volume's selection bits, which must not
	// all be zero; the consumer defines what each bit selects. Only the members for 'm_shape' are used:
	//  Sphere:     'm_radius'.
	//  Box:        'm_half_extents' along the volume's local axes.
	//  Capsule:    'm_radius', and 'm_half_length' along the volume's local Z; the axis segment runs from -half length to +half length.
	//  ConvexHull: 'm_hull_points' in volume-local space; the volume is their convex hull. The span is read only while a set is built.
	struct ExclusionVolume
	{
		EExclusionShape m_shape = EExclusionShape::Sphere;
		uint32_t m_mask = 0;
		math::Vec3<double> m_position = {0, 0, 0};
		math::Quat<double> m_rotation = {0, 0, 0, 1};
		double m_radius = 0;
		math::Vec3<double> m_half_extents = {0, 0, 0};
		double m_half_length = 0;
		std::span<math::Vec3<double> const> m_hull_points;
	};

	// A world-space axis-aligned box. An empty set's bounds have m_min > m_max.
	struct ExclusionBounds
	{
		math::Vec3<double> m_min;
		math::Vec3<double> m_max;
	};

	// A validated set of exclusion volumes, indexed by a uniform XY grid so each query visits only the volumes near the query point.
	// A point is excluded for a mask when any volume whose mask shares a bit with it contains the point; overlapping volumes form a union.
	// An empty set does no work per query. The set keeps its storage between calls to Assign, so a set that is rebuilt every frame stops
	// allocating once its capacity is reached.
	class ExclusionSet
	{
		using v2d = math::Vec2<double>;
		using v3d = math::Vec3<double>;

	public:
		inline static int constexpr MaxVolumeCount = 1 << 16;
		inline static int constexpr MaxHullPlanes = shared::ExclusionMaxHullPlanes;
		inline static int constexpr MaxHullPoints = 1024;
		inline static double constexpr MaxCoordinateAbs = 1.0e7;

		// Construct an empty set.
		ExclusionSet() = default;

		// Construct a set from 'volumes'. Throws as for Assign.
		explicit ExclusionSet(std::span<ExclusionVolume const> volumes)
		{
			// Share the validation and build with Assign.
			Assign(volumes);
		}

		// Replace the volumes of this set with 'volumes', reusing this set's storage. Every value must be finite; radii and half extents must be
		// positive; capsule half lengths must not be negative; the rotation must not be zero; the mask must not be zero; a hull needs at least 4
		// and at most MaxHullPoints points that span a volume, with at most MaxHullPlanes distinct face planes; every volume's bounds must lie
		// within MaxCoordinateAbs of the world origin; and there may be at most MaxVolumeCount volumes. Otherwise this throws invalid_argument
		// and the set is left empty.
		void Assign(std::span<ExclusionVolume const> volumes)
		{
			// Start from an empty set, so a validation failure leaves the set empty. Clearing keeps the vectors' capacity.
			Clear();
			if (volumes.size() > static_cast<size_t>(MaxVolumeCount))
				throw std::invalid_argument(std::format("Too many exclusion volumes ({}); the maximum is {}", volumes.size(), MaxVolumeCount));

			try
			{
				// Validate each volume and record its world-to-volume rotation, shape parameters, and world bounds.
				auto lower = v3d{+std::numeric_limits<double>::infinity(), +std::numeric_limits<double>::infinity(), +std::numeric_limits<double>::infinity()};
				auto upper = v3d{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
				for (auto const& volume : volumes)
				{
					// The placement must be finite, with a non-zero rotation, and the volume must have at least one selection bit.
					auto const& q = volume.m_rotation;
					auto const q_norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
					if (!IsFinite(volume.m_position) || !std::isfinite(q_norm) || q_norm == 0)
						throw std::invalid_argument("Exclusion volume placement must be finite with a non-zero rotation");
					if (volume.m_mask == 0)
						throw std::invalid_argument("Exclusion volume mask must not be zero");

					// Build the volume-to-world rotation from the normalised quaternion. Its transpose maps world offsets into volume space.
					auto const x = q.x / q_norm, y = q.y / q_norm, z = q.z / q_norm, w = q.w / q_norm;
					double const to_world[3][3] = {
						{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
						{2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
						{2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)},
					};
					auto record = Record{
						.m_shape = volume.m_shape,
						.m_mask = volume.m_mask,
						.m_position = volume.m_position,
						.m_rotation = {},
						.m_params = {0, 0, 0},
						.m_plane_first = 0,
						.m_plane_count = 0,
						.m_bound_radius = 0,
						.m_bounds = {},
					};
					for (int i = 0; i != 3; ++i)
						for (int j = 0; j != 3; ++j)
							record.m_rotation[i][j] = to_world[j][i];

					// Validate the shape and find its world half extents about the volume origin and its bounding radius.
					auto half = v3d{0, 0, 0};
					switch (volume.m_shape)
					{
						case EExclusionShape::Sphere:
						{
							// A sphere's bounds do not depend on its rotation.
							if (!std::isfinite(volume.m_radius) || !(volume.m_radius > 0))
								throw std::invalid_argument("Exclusion sphere radius must be finite and positive");

							record.m_params[0] = volume.m_radius;
							record.m_bound_radius = volume.m_radius;
							half = v3d{volume.m_radius, volume.m_radius, volume.m_radius};
							break;
						}
						case EExclusionShape::Box:
						{
							// A rotated box's world half extent along each axis is the sum of its rotated half extents' magnitudes on that axis.
							auto const h = volume.m_half_extents;
							if (!IsFinite(h) || !(h.x > 0) || !(h.y > 0) || !(h.z > 0))
								throw std::invalid_argument("Exclusion box half extents must be finite and positive");

							record.m_params[0] = h.x;
							record.m_params[1] = h.y;
							record.m_params[2] = h.z;
							record.m_bound_radius = std::sqrt(Dot(h, h));
							half = v3d{
								std::abs(to_world[0][0]) * h.x + std::abs(to_world[0][1]) * h.y + std::abs(to_world[0][2]) * h.z,
								std::abs(to_world[1][0]) * h.x + std::abs(to_world[1][1]) * h.y + std::abs(to_world[1][2]) * h.z,
								std::abs(to_world[2][0]) * h.x + std::abs(to_world[2][1]) * h.y + std::abs(to_world[2][2]) * h.z};
							break;
						}
						case EExclusionShape::Capsule:
						{
							// A capsule's world half extent is its rotated half axis magnitude plus its radius.
							auto const r = volume.m_radius;
							auto const l = volume.m_half_length;
							if (!std::isfinite(r) || !(r > 0) || !std::isfinite(l) || !(l >= 0))
								throw std::invalid_argument("Exclusion capsule radius must be finite and positive, and its half length finite and not negative");

							record.m_params[0] = r;
							record.m_params[1] = l;
							record.m_bound_radius = r + l;
							half = v3d{std::abs(to_world[0][2]) * l + r, std::abs(to_world[1][2]) * l + r, std::abs(to_world[2][2]) * l + r};
							break;
						}
						case EExclusionShape::ConvexHull:
						{
							// A hull's bounds come from its rotated points, which are all finite by AddHullPlanes' validation.
							AddHullPlanes(volume.m_hull_points, record);
							for (auto const& p : volume.m_hull_points)
							{
								// Grow the half extents and bounding radius to include each point.
								auto const world = v3d{Dot(v3d{to_world[0][0], to_world[0][1], to_world[0][2]}, p), Dot(v3d{to_world[1][0], to_world[1][1], to_world[1][2]}, p), Dot(v3d{to_world[2][0], to_world[2][1], to_world[2][2]}, p)};
								half = v3d{std::max(half.x, std::abs(world.x)), std::max(half.y, std::abs(world.y)), std::max(half.z, std::abs(world.z))};
								record.m_bound_radius = std::max(record.m_bound_radius, std::sqrt(Dot(p, p)));
							}
							break;
						}
						default:
						{
							throw std::invalid_argument(std::format("Exclusion volume shape {} is not valid", static_cast<uint32_t>(volume.m_shape)));
						}
					}

					// The bounds must lie within the supported coordinate range, which keeps all later arithmetic well conditioned.
					auto const& pos = volume.m_position;
					record.m_bounds = {.m_min = v3d{pos.x - half.x, pos.y - half.y, pos.z - half.z}, .m_max = v3d{pos.x + half.x, pos.y + half.y, pos.z + half.z}};
					auto const reach = std::max({std::abs(record.m_bounds.m_min.x), std::abs(record.m_bounds.m_min.y), std::abs(record.m_bounds.m_min.z), std::abs(record.m_bounds.m_max.x), std::abs(record.m_bounds.m_max.y), std::abs(record.m_bounds.m_max.z)});
					if (!(reach <= MaxCoordinateAbs))
						throw std::invalid_argument(std::format("Exclusion volume bounds must lie within {} m of the origin", MaxCoordinateAbs));

					lower = v3d{std::min(lower.x, record.m_bounds.m_min.x), std::min(lower.y, record.m_bounds.m_min.y), std::min(lower.z, record.m_bounds.m_min.z)};
					upper = v3d{std::max(upper.x, record.m_bounds.m_max.x), std::max(upper.y, record.m_bounds.m_max.y), std::max(upper.z, record.m_bounds.m_max.z)};
					m_mask_union |= volume.m_mask;
					m_records.push_back(record);
				}
				if (m_records.empty())
					return;

				// Index the volumes with a world-space grid for the double-precision queries.
				m_bounds = {.m_min = lower, .m_max = upper};
				m_layout = ChooseLayout(v2d{0, 0}, 0, false);
				FillGrid(m_layout, v2d{0, 0}, 0, m_cells, m_indices);
			}
			catch (...)
			{
				// Leave the set empty after any failure.
				Clear();
				throw;
			}
		}

		// Return the number of volumes in the set.
		int Count() const noexcept
		{
			// One record per volume.
			return static_cast<int>(m_records.size());
		}

		// Return true if the set has no volumes.
		bool Empty() const noexcept
		{
			// One record per volume.
			return m_records.empty();
		}

		// Return the world-space bounds of every volume in the set.
		ExclusionBounds Bounds() const noexcept
		{
			// Computed when the set is built.
			return m_bounds;
		}

		// Return true if 'point' lies inside any volume whose mask shares a bit with 'mask'. Points on a volume's boundary are inside.
		// Non-finite points are in no volume.
		bool Contains(v3d point, uint32_t mask) const noexcept
		{
			// An empty set, a mask that no volume has, and a point outside the overall bounds do no further work. The comparisons also reject NaN.
			if ((m_mask_union & mask) == 0)
				return false;
			if (!(point.x >= m_bounds.m_min.x && point.x <= m_bounds.m_max.x && point.y >= m_bounds.m_min.y && point.y <= m_bounds.m_max.y && point.z >= m_bounds.m_min.z && point.z <= m_bounds.m_max.z))
				return false;

			// Test only the volumes listed in the point's grid cell.
			auto const cx = CellIndex(point.x, m_layout.m_origin_x, m_layout.m_cell_size, m_layout.m_cells_x);
			auto const cy = CellIndex(point.y, m_layout.m_origin_y, m_layout.m_cell_size, m_layout.m_cells_y);
			auto const& cell = m_cells[static_cast<size_t>(cy) * m_layout.m_cells_x + cx];
			for (auto i = cell.m_first, i_end = cell.m_first + cell.m_count; i != i_end; ++i)
			{
				// Reject by mask and world bounds before the shape test.
				auto const& record = m_records[m_indices[i]];
				if ((record.m_mask & mask) == 0)
					continue;
				if (point.x < record.m_bounds.m_min.x || point.x > record.m_bounds.m_max.x || point.y < record.m_bounds.m_min.y || point.y > record.m_bounds.m_max.y || point.z < record.m_bounds.m_min.z || point.z > record.m_bounds.m_max.z)
					continue;
				if (RecordContains(record, point))
					return true;
			}
			return false;
		}

		// Prepare the single-precision blob for ExclusionContains (see exclusion_volumes.hlsli), with X and Y relative to 'origin_xy' and Z absolute.
		// The blob is a whole number of 32-bit words. An empty set gives a header-only blob. A non-finite origin throws invalid_argument.
		std::vector<std::byte> Local(v2d origin_xy) const
		{
			// Share the writer with the storage-reusing overload.
			auto blob = std::vector<std::byte>{};
			Local(origin_xy, blob);
			return blob;
		}

		// As above, but writes into 'blob', reusing its capacity.
		void Local(v2d origin_xy, std::vector<std::byte>& blob) const
		{
			// An empty set writes a header of zeros, which ExclusionContains rejects after one read.
			if (!std::isfinite(origin_xy.x) || !std::isfinite(origin_xy.y))
				throw std::invalid_argument("Exclusion blob origin must be finite");

			blob.clear();
			if (m_records.empty())
			{
				// Header only.
				Append(blob, shared::ExclusionLocalHeader{});
				return;
			}

			// Widen every bound by a margin that covers single-precision rounding of local coordinates, then lay out a grid whose origin and cell
			// size are exact floats, so a single-precision reader finds the same cells as this double-precision writer.
			auto const max_abs = std::max({
				std::abs(m_bounds.m_min.x - origin_xy.x), std::abs(m_bounds.m_max.x - origin_xy.x),
				std::abs(m_bounds.m_min.y - origin_xy.y), std::abs(m_bounds.m_max.y - origin_xy.y),
				std::abs(m_bounds.m_min.z), std::abs(m_bounds.m_max.z)});
			auto const margin = max_abs / 65536.0 + 1e-4;
			auto const layout = ChooseLayout(origin_xy, margin, true);
			thread_local std::vector<Cell> cells;
			thread_local std::vector<uint32_t> indices;
			FillGrid(layout, origin_xy, margin, cells, indices);

			// Compute the section offsets. Records start on a 16-byte boundary so the shader's four-word loads stay aligned.
			auto const cells_offset = shared::ExclusionHeaderSize;
			auto const indices_offset = static_cast<uint32_t>(cells_offset + cells.size() * shared::ExclusionCellSize);
			auto const records_offset = static_cast<uint32_t>((indices_offset + indices.size() * 4 + 15) & ~size_t{15});
			auto const planes_offset = static_cast<uint32_t>(records_offset + m_records.size() * shared::ExclusionRecordSize);
			blob.reserve(planes_offset + m_planes.size() * shared::ExclusionPlaneSize);

			// Write the header.
			Append(blob, shared::ExclusionLocalHeader{
				.m_volume_count = static_cast<uint32_t>(m_records.size()),
				.m_cells_x = static_cast<uint32_t>(layout.m_cells_x),
				.m_cells_y = static_cast<uint32_t>(layout.m_cells_y),
				.m_cell_size = static_cast<float>(layout.m_cell_size),
				.m_grid_origin_x = static_cast<float>(layout.m_origin_x),
				.m_grid_origin_y = static_cast<float>(layout.m_origin_y),
				.m_indices_offset = indices_offset,
				.m_records_offset = records_offset,
				.m_planes_offset = planes_offset,
				.m_mask_union = m_mask_union,
				.m_min_z = static_cast<float>(m_bounds.m_min.z - margin),
				.m_max_z = static_cast<float>(m_bounds.m_max.z + margin),
			});

			// Write the cells and the index list, then pad to the records.
			for (auto const& cell : cells)
				Append(blob, cell);
			for (auto index : indices)
				Append(blob, index);

			blob.resize(records_offset);

			// Write the records. The translation is computed in double relative to the origin, so it keeps full precision near the origin.
			for (auto const& record : m_records)
			{
				// Rows map a local position to volume space: v.i = dot(rotation row i, local + origin - position).
				auto const offset = v3d{record.m_position.x - origin_xy.x, record.m_position.y - origin_xy.y, record.m_position.z};
				auto local = shared::ExclusionLocalRecord{};
				float* rows[3] = {local.m_row0, local.m_row1, local.m_row2};
				for (int i = 0; i != 3; ++i)
				{
					// Copy one rotation row and its translation.
					auto const row = v3d{record.m_rotation[i][0], record.m_rotation[i][1], record.m_rotation[i][2]};
					rows[i][0] = static_cast<float>(row.x);
					rows[i][1] = static_cast<float>(row.y);
					rows[i][2] = static_cast<float>(row.z);
					rows[i][3] = static_cast<float>(-Dot(row, offset));
				}
				local.m_bound_x = static_cast<float>(offset.x);
				local.m_bound_y = static_cast<float>(offset.y);
				local.m_bound_z = static_cast<float>(offset.z);
				local.m_bound_radius = static_cast<float>(record.m_bound_radius + margin);
				local.m_mask = record.m_mask;
				local.m_kind = static_cast<uint32_t>(record.m_shape);
				local.m_param0 = static_cast<float>(record.m_params[0]);
				local.m_param1 = static_cast<float>(record.m_params[1]);
				local.m_param2 = static_cast<float>(record.m_params[2]);
				local.m_plane_first = static_cast<uint32_t>(record.m_plane_first);
				local.m_plane_count = static_cast<uint32_t>(record.m_plane_count);
				Append(blob, local);
			}

			// Write the hull planes, which are in volume space and so do not depend on the origin.
			for (auto const& plane : m_planes)
			{
				// Four floats (n.x, n.y, n.z, d).
				float const values[4] = {static_cast<float>(plane.m_normal.x), static_cast<float>(plane.m_normal.y), static_cast<float>(plane.m_normal.z), static_cast<float>(plane.m_distance)};
				Append(blob, values);
			}
		}

	private:

		// Upper bound on the number of grid cells, which bounds the size of the grid and the local blob.
		inline static int constexpr MaxGridCells = 1 << 14;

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

		// Return the dot product of two vectors.
		static double Dot(v3d a, v3d b)
		{
			// Written out so the arithmetic is the same for every vector type.
			return a.x * b.x + a.y * b.y + a.z * b.z;
		}

		// Return the cross product of two vectors.
		static v3d Cross(v3d a, v3d b)
		{
			// Right-handed cross product.
			return v3d{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
		}

		// Return true if every component is finite.
		static bool IsFinite(v3d v)
		{
			// Each component must be finite.
			return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
		}

		// Return the cell coordinate containing 'value' along one axis, clamped to the grid.
		static int CellIndex(double value, double origin, double cell_size, int count)
		{
			// The same monotonic arithmetic is used for volume bounds and for queries, so a query inside a volume's bounds finds that volume's cells.
			auto const cell = std::floor((value - origin) / cell_size);
			return static_cast<int>(std::clamp(cell, 0.0, static_cast<double>(count - 1)));
		}

		// Append the bytes of 'value' to 'blob'.
		template <typename T>
		static void Append(std::vector<std::byte>& blob, T const& value)
		{
			// Copy the object representation; every blob member is a 32-bit scalar.
			auto const bytes = reinterpret_cast<std::byte const*>(&value);
			blob.insert(blob.end(), bytes, bytes + sizeof(T));
		}

		// Reset to an empty set, keeping the storage capacity.
		void Clear() noexcept
		{
			// Every member describes the volumes, so all are reset together.
			m_records.clear();
			m_planes.clear();
			m_cells.clear();
			m_indices.clear();
			m_layout = {};
			m_bounds = {.m_min = {1, 1, 1}, .m_max = {-1, -1, -1}};
			m_mask_union = 0;
		}

		// Choose a grid, in a frame whose XY origin is 'frame_origin', that covers the set's bounds widened by 'margin'.
		// When 'fp32' is true, the grid origin and cell size are exact single-precision values.
		GridLayout ChooseLayout(v2d frame_origin, double margin, bool fp32) const
		{
			// Find the XY bounds in the frame, widened by the margin, and the mean XY size of a volume.
			auto const lower = v2d{m_bounds.m_min.x - frame_origin.x - margin, m_bounds.m_min.y - frame_origin.y - margin};
			auto const upper = v2d{m_bounds.m_max.x - frame_origin.x + margin, m_bounds.m_max.y - frame_origin.y + margin};
			auto extent_sum = 0.0;
			for (auto const& record : m_records)
				extent_sum += std::max(record.m_bounds.m_max.x - record.m_bounds.m_min.x, record.m_bounds.m_max.y - record.m_bounds.m_min.y) + 2 * margin;

			// A cell about the size of a typical volume keeps the lists short. The cell must also be large enough that the grid has few enough cells.
			auto const area = (upper.x - lower.x) * (upper.y - lower.y);
			auto layout = GridLayout{
				.m_origin_x = lower.x,
				.m_origin_y = lower.y,
				.m_cell_size = std::max({extent_sum / static_cast<double>(m_records.size()), std::sqrt(area / MaxGridCells), 1e-3}),
				.m_cells_x = 1,
				.m_cells_y = 1,
			};

			// Single-precision readers need an origin and cell size that are exact floats. Rounding the origin down keeps every volume inside the grid.
			if (fp32)
			{
				layout.m_origin_x = static_cast<double>(std::nextafter(static_cast<float>(lower.x), -std::numeric_limits<float>::infinity()));
				layout.m_origin_y = static_cast<double>(std::nextafter(static_cast<float>(lower.y), -std::numeric_limits<float>::infinity()));
				layout.m_cell_size = static_cast<double>(std::nextafter(static_cast<float>(layout.m_cell_size), std::numeric_limits<float>::infinity()));
			}

			// Double the cell size while the grid has too many cells; doubling keeps an exact float exact.
			for (;;)
			{
				// Count the cells that cover the bounds at this size.
				auto const count_x = std::max(1.0, std::ceil((upper.x - layout.m_origin_x) / layout.m_cell_size));
				auto const count_y = std::max(1.0, std::ceil((upper.y - layout.m_origin_y) / layout.m_cell_size));
				if (count_x * count_y <= MaxGridCells)
				{
					layout.m_cells_x = static_cast<int>(count_x);
					layout.m_cells_y = static_cast<int>(count_y);
					return layout;
				}
				layout.m_cell_size *= 2;
			}
		}

		// Fill 'cells' and 'indices' so each cell lists the volumes whose XY bounds, measured from 'frame_origin' and widened by 'margin', overlap it.
		void FillGrid(GridLayout const& layout, v2d frame_origin, double margin, std::vector<Cell>& cells, std::vector<uint32_t>& indices) const
		{
			// Return the inclusive cell range covered by a record's widened XY bounds.
			auto range_of = [&](Record const& record)
			{
				// The bounds are measured in the grid's frame.
				return std::array<int, 4>{
					CellIndex(record.m_bounds.m_min.x - frame_origin.x - margin, layout.m_origin_x, layout.m_cell_size, layout.m_cells_x),
					CellIndex(record.m_bounds.m_min.y - frame_origin.y - margin, layout.m_origin_y, layout.m_cell_size, layout.m_cells_y),
					CellIndex(record.m_bounds.m_max.x - frame_origin.x + margin, layout.m_origin_x, layout.m_cell_size, layout.m_cells_x),
					CellIndex(record.m_bounds.m_max.y - frame_origin.y + margin, layout.m_origin_y, layout.m_cell_size, layout.m_cells_y),
				};
			};

			// Count the volumes that touch each cell, using each cell's 'm_count'.
			cells.assign(static_cast<size_t>(layout.m_cells_x) * layout.m_cells_y, Cell{0, 0});
			for (auto const& record : m_records)
			{
				// Each volume touches the cells covering its widened bounds.
				auto const range = range_of(record);
				for (auto y = range[1]; y <= range[3]; ++y)
					for (auto x = range[0]; x <= range[2]; ++x)
						++cells[static_cast<size_t>(y) * layout.m_cells_x + x].m_count;
			}

			// Turn the counts into first-index offsets, then reuse 'm_count' as each cell's fill cursor.
			auto total = uint32_t{0};
			for (auto& cell : cells)
			{
				// Each cell's list follows the previous cell's.
				cell.m_first = total;
				total += cell.m_count;
				cell.m_count = 0;
			}

			// Fill the index list in volume order, which restores every cell's count.
			indices.resize(total);
			for (auto i = size_t{}; i != m_records.size(); ++i)
			{
				// Add the volume to every cell it touches.
				auto const range = range_of(m_records[i]);
				for (auto y = range[1]; y <= range[3]; ++y)
				{
					for (auto x = range[0]; x <= range[2]; ++x)
					{
						// Append at the cell's cursor.
						auto& cell = cells[static_cast<size_t>(y) * layout.m_cells_x + x];
						indices[cell.m_first + cell.m_count++] = static_cast<uint32_t>(i);
					}
				}
			}
		}

		// Append the face planes of the convex hull of 'points' to m_planes.
		void AddHullPlanes(std::span<v3d const> points, Record& record)
		{
			// Validate the point count and values.
			if (points.size() < 4 || points.size() > static_cast<size_t>(MaxHullPoints))
				throw std::invalid_argument(std::format("Exclusion hull needs between 4 and {} points, not {}", MaxHullPoints, points.size()));

			auto centre = v3d{0, 0, 0};
			auto scale = 0.0;
			for (auto const& p : points)
			{
				// Every point must be finite; the centre and scale condition the hull build.
				if (!IsFinite(p) || std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}) > MaxCoordinateAbs)
					throw std::invalid_argument("Exclusion hull points must be finite and within the supported coordinate range");

				centre = v3d{centre.x + p.x, centre.y + p.y, centre.z + p.z};
				scale = std::max({scale, std::abs(p.x), std::abs(p.y), std::abs(p.z)});
			}
			centre = v3d{centre.x / points.size(), centre.y / points.size(), centre.z / points.size()};

			// Find the hull's faces from single-precision points relative to the centre. Face indices refer to positions in the vertex index list.
			auto const count = points.size();
			m_hull_verts.resize(count);
			m_hull_vidx.resize(count);
			m_hull_faces.resize(3 * 4 * count);
			for (auto i = size_t{}; i != count; ++i)
			{
				// Single precision is enough to find the faces; the planes are computed in double below.
				m_hull_verts[i] = math::Vec4<float>{static_cast<float>(points[i].x - centre.x), static_cast<float>(points[i].y - centre.y), static_cast<float>(points[i].z - centre.z), 1.0f};
				m_hull_vidx[i] = static_cast<int>(i);
			}
			auto vert_count = size_t{};
			auto face_count = size_t{};
			auto const verts = std::span<math::Vec4<float> const>{m_hull_verts};
			if (!hull::ConvexHull(verts, std::span<int>{m_hull_vidx}, std::span<int>{m_hull_faces}, vert_count, face_count) || face_count < 4)
				throw std::invalid_argument("Exclusion hull points do not span a volume");

			// Compute each face's plane in double from the original points. Push each plane out to the farthest point, so every given point is
			// inside even where the single-precision hull differs slightly, and merge faces that share a plane.
			auto const tolerance = 1e-9 * std::max(scale, 1.0);
			record.m_plane_first = static_cast<int>(m_planes.size());
			for (auto f = size_t{}; f != face_count; ++f)
			{
				// Find the face's unit normal, facing away from the centre.
				auto const a = points[m_hull_vidx[m_hull_faces[f * 3 + 0]]];
				auto const b = points[m_hull_vidx[m_hull_faces[f * 3 + 1]]];
				auto const c = points[m_hull_vidx[m_hull_faces[f * 3 + 2]]];
				auto normal = Cross(v3d{b.x - a.x, b.y - a.y, b.z - a.z}, v3d{c.x - a.x, c.y - a.y, c.z - a.z});
				auto const length = std::sqrt(Dot(normal, normal));
				if (!(length > 0))
					continue;

				normal = v3d{normal.x / length, normal.y / length, normal.z / length};
				if (Dot(normal, a) < Dot(normal, centre))
					normal = v3d{-normal.x, -normal.y, -normal.z};

				auto distance = -std::numeric_limits<double>::infinity();
				for (auto const& p : points)
					distance = std::max(distance, Dot(normal, p));

				// Skip a face whose plane is already present.
				auto duplicate = false;
				for (auto i = static_cast<size_t>(record.m_plane_first); i != m_planes.size() && !duplicate; ++i)
					duplicate = Dot(m_planes[i].m_normal, normal) > 1 - 1e-9 && std::abs(m_planes[i].m_distance - distance) <= tolerance;
				if (duplicate)
					continue;

				if (m_planes.size() - record.m_plane_first == static_cast<size_t>(MaxHullPlanes))
					throw std::invalid_argument(std::format("Exclusion hull has more than {} face planes", MaxHullPlanes));

				m_planes.push_back(Plane{.m_normal = normal, .m_distance = distance});
			}
			record.m_plane_count = static_cast<int>(m_planes.size()) - record.m_plane_first;
			if (record.m_plane_count < 4)
				throw std::invalid_argument("Exclusion hull points do not span a volume");
		}

		// Return true if the record contains the world-space point.
		bool RecordContains(Record const& record, v3d point) const noexcept
		{
			// Move the point into volume space.
			auto const d = v3d{point.x - record.m_position.x, point.y - record.m_position.y, point.z - record.m_position.z};
			auto const v = v3d{
				record.m_rotation[0][0] * d.x + record.m_rotation[0][1] * d.y + record.m_rotation[0][2] * d.z,
				record.m_rotation[1][0] * d.x + record.m_rotation[1][1] * d.y + record.m_rotation[1][2] * d.z,
				record.m_rotation[2][0] * d.x + record.m_rotation[2][1] * d.y + record.m_rotation[2][2] * d.z};

			// Apply the same inclusive shape tests as ExclusionRecordContains in exclusion_volumes.hlsli.
			switch (record.m_shape)
			{
				case EExclusionShape::Sphere:
				{
					// Inside when within the radius of the origin.
					return Dot(v, v) <= record.m_params[0] * record.m_params[0];
				}
				case EExclusionShape::Box:
				{
					// Inside when within every half extent.
					return std::abs(v.x) <= record.m_params[0] && std::abs(v.y) <= record.m_params[1] && std::abs(v.z) <= record.m_params[2];
				}
				case EExclusionShape::Capsule:
				{
					// Inside when within the radius of the nearest point on the axis segment.
					auto const dz = v.z - std::clamp(v.z, -record.m_params[1], record.m_params[1]);
					return v.x * v.x + v.y * v.y + dz * dz <= record.m_params[0] * record.m_params[0];
				}
				case EExclusionShape::ConvexHull:
				{
					// Inside when behind every plane.
					for (auto i = record.m_plane_first, i_end = record.m_plane_first + record.m_plane_count; i != i_end; ++i)
					{
						// Reject at the first plane that the point is in front of.
						if (Dot(m_planes[i].m_normal, v) > m_planes[i].m_distance)
							return false;
					}
					return true;
				}
				default:
				{
					// Shapes are validated when the set is built.
					pr_assert(false && "Unknown exclusion shape");
					return false;
				}
			}
		}
	};
}

#if PR_UNITTESTS
#include <random>
#include "pr/common/unittests.h"
namespace pr::geometry::unittests::exclusion_volumes
{
	using v2d = math::Vec2<double>;
	using v3d = math::Vec3<double>;

	// Arbitrary selection bits. The geometry gives them no meaning.
	inline uint32_t constexpr MaskA = 1;
	inline uint32_t constexpr MaskB = 2;
	inline uint32_t constexpr MaskAB = MaskA | MaskB;

	// Return a quaternion for a rotation of 'angle' radians about the unit axis (x, y, z).
	inline math::Quat<double> AxisAngle(double x, double y, double z, double angle)
	{
		// Half-angle form of a rotation quaternion.
		auto const s = std::sin(angle * 0.5);
		return math::Quat<double>{x * s, y * s, z * s, std::cos(angle * 0.5)};
	}

	// Return the eight corners of a cube of half size 'h', centred on the origin.
	inline std::vector<v3d> CubePoints(double h)
	{
		// Every sign combination of the half size.
		auto points = std::vector<v3d>{};
		for (int i = 0; i != 8; ++i)
			points.push_back(v3d{(i & 1) ? h : -h, (i & 2) ? h : -h, (i & 4) ? h : -h});

		return points;
	}

	// Return true if the single-precision blob reader reports 'point' (world space) as inside, for a blob built about 'origin_xy'.
	inline bool BlobContains(std::span<std::byte const> blob, v2d origin_xy, v3d point, uint32_t mask)
	{
		// The blob stores X and Y relative to its origin and Z absolute.
		auto const local = hlsl::float3(static_cast<float>(point.x - origin_xy.x), static_cast<float>(point.y - origin_xy.y), static_cast<float>(point.z));
		return shared::ExclusionContains(shared::ExclusionBlobView{blob}, 0, local, mask);
	}

	PRUnitTestClass(ExclusionVolumeTests)
	{
		PRUnitTestMethod(ShapesFollowTheirTransforms, Quick)
		{
			// A box rotated 45 degrees about Z, a capsule whose local Z axis is turned onto world -Y, a sphere, and a translated hull.
			auto const cube = CubePoints(1.0);
			auto const c = std::cos(constants<double>::tau / 8), s = std::sin(constants<double>::tau / 8);
			auto const volumes = std::array{
				ExclusionVolume{.m_shape = EExclusionShape::Box, .m_mask = MaskAB, .m_position = {10, 5, 0}, .m_rotation = AxisAngle(0, 0, 1, constants<double>::tau / 8), .m_half_extents = {2, 1, 1}},
				ExclusionVolume{.m_shape = EExclusionShape::Capsule, .m_mask = MaskAB, .m_position = {0, 20, 0}, .m_rotation = AxisAngle(1, 0, 0, constants<double>::tau / 4), .m_radius = 0.5, .m_half_length = 3},
				ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = MaskAB, .m_position = {-10, 0, 0}, .m_radius = 2},
				ExclusionVolume{.m_shape = EExclusionShape::ConvexHull, .m_mask = MaskAB, .m_position = {0, -20, 0}, .m_rotation = AxisAngle(0, 0, 1, 0.3), .m_hull_points = cube},
				ExclusionVolume{.m_shape = EExclusionShape::Box, .m_mask = MaskAB, .m_position = {30, 0, 0}, .m_half_extents = {1, 2, 3}},
			};
			auto const set = ExclusionSet(volumes);
			PR_EXPECT(set.Count() == 5 && !set.Empty());
			auto inside = [&](double x, double y, double z)
			{
				// Every volume here removes both surfaces.
				return set.Contains(v3d{x, y, z}, MaskAB);
			};

			// The box's long axis follows the rotation.
			PR_EXPECT(inside(10 + 1.9 * c, 5 + 1.9 * s, 0));
			PR_EXPECT(!inside(10 + 1.9 * c, 5 - 1.9 * s, 0));
			PR_EXPECT(!inside(10, 5, 1.1));

			// The capsule axis lies along world Y, and its caps are rounded.
			PR_EXPECT(inside(0, 20 - 3.4, 0));
			PR_EXPECT(!inside(0, 20 + 3.6, 0));
			PR_EXPECT(inside(0, 20, 0.49));
			PR_EXPECT(!inside(0, 20, 3.0));
			PR_EXPECT(!inside(0.4, 20 + 3.4, 0));

			// Sphere.
			PR_EXPECT(inside(-10, 1.99, 0));
			PR_EXPECT(!inside(-10, 1.5, 1.5));

			// The hull is a rotated unit cube: its corner direction reaches further than its face direction.
			PR_EXPECT(inside(0, -20, 0.99));
			PR_EXPECT(!inside(0, -20, 1.01));
			PR_EXPECT(inside(0.99 * std::cos(0.3) - 0.99 * std::sin(0.3), -20 + 0.99 * std::sin(0.3) + 0.99 * std::cos(0.3), 0));
			PR_EXPECT(!inside(1.05 * std::cos(0.3), -20 + 1.05 * std::sin(0.3), 0));

			// Boundaries are inside.
			PR_EXPECT(inside(31, 2, 3));
			PR_EXPECT(!inside(31.000001, 2, 3));

			// Non-finite points are in no volume.
			PR_EXPECT(!inside(std::nan(""), 0, 0));

			// The bounds cover every volume.
			auto const bounds = set.Bounds();
			PR_EXPECT(bounds.m_min.x <= -12 && bounds.m_max.x >= 31 && bounds.m_min.y <= -21 && bounds.m_max.y >= 23.5);
		}

		PRUnitTestMethod(OverlapsFormUnionsAndMasksAreIndependent, Quick)
		{
			// Two overlapping spheres with bit A, a box with bit B that overlaps one of them, and a sphere that uses only the highest bit.
			auto const volumes = std::array{
				ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = MaskA, .m_position = {0, 0, 0}, .m_radius = 2},
				ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = MaskA, .m_position = {3, 0, 0}, .m_radius = 2},
				ExclusionVolume{.m_shape = EExclusionShape::Box, .m_mask = MaskB, .m_position = {6, 0, 0}, .m_half_extents = {2, 2, 2}},
				ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = 0x80000000u, .m_position = {20, 0, 0}, .m_radius = 1},
			};
			auto const set = ExclusionSet(volumes);

			// The union covers both spheres and their overlap.
			PR_EXPECT(set.Contains(v3d{-1.5, 0, 0}, MaskA));
			PR_EXPECT(set.Contains(v3d{1.5, 0, 0}, MaskA));
			PR_EXPECT(set.Contains(v3d{4.5, 0, 0}, MaskA));

			// Each query sees only the volumes that share one of its bits; 'MaskAB' sees either. Any bit may be used.
			PR_EXPECT(!set.Contains(v3d{0, 0, 0}, MaskB));
			PR_EXPECT(!set.Contains(v3d{7.5, 0, 0}, MaskA));
			PR_EXPECT(set.Contains(v3d{7.5, 0, 0}, MaskB));
			PR_EXPECT(set.Contains(v3d{4.5, 0, 0}, MaskB));
			PR_EXPECT(set.Contains(v3d{0, 0, 0}, MaskAB) && set.Contains(v3d{7.5, 0, 0}, MaskAB));
			PR_EXPECT(!set.Contains(v3d{20, 0, 0}, MaskAB) && set.Contains(v3d{20, 0, 0}, 0x80000000u) && set.Contains(v3d{20, 0, 0}, ~0u));
		}

		PRUnitTestMethod(RejectsInvalidVolumes, Quick)
		{
			// Each invalid volume throws and leaves the set empty.
			auto const sphere = ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = MaskA, .m_position = {0, 0, 0}, .m_radius = 1};
			auto const flat = std::array{v3d{0, 0, 0}, v3d{1, 0, 0}, v3d{0, 1, 0}, v3d{1, 1, 0}};
			auto const few = std::array{v3d{0, 0, 0}, v3d{1, 0, 0}, v3d{0, 1, 0}};
			auto invalid = std::vector<ExclusionVolume>{};
			auto add = [&](auto change)
			{
				// Start from a valid sphere and break one property.
				auto volume = sphere;
				change(volume);
				invalid.push_back(volume);
			};
			add([](ExclusionVolume& v) { v.m_radius = 0; });
			add([](ExclusionVolume& v) { v.m_radius = std::nan(""); });
			add([](ExclusionVolume& v) { v.m_position.x = std::numeric_limits<double>::infinity(); });
			add([](ExclusionVolume& v) { v.m_position.x = 2.0e7; });
			add([](ExclusionVolume& v) { v.m_rotation = math::Quat<double>{0, 0, 0, 0}; });
			add([](ExclusionVolume& v) { v.m_mask = 0u; });
			add([](ExclusionVolume& v) { v.m_shape = static_cast<EExclusionShape>(9); });
			add([](ExclusionVolume& v) { v.m_shape = EExclusionShape::Box; v.m_half_extents = {1, 0, 1}; });
			add([](ExclusionVolume& v) { v.m_shape = EExclusionShape::Capsule; v.m_half_length = -1; });
			add([&](ExclusionVolume& v) { v.m_shape = EExclusionShape::ConvexHull; v.m_hull_points = flat; });
			add([&](ExclusionVolume& v) { v.m_shape = EExclusionShape::ConvexHull; v.m_hull_points = few; });
			for (auto const& volume : invalid)
			{
				// A set that held a valid volume is emptied by the failed assignment.
				auto set = ExclusionSet(std::span{&sphere, 1});
				PR_THROWS(set.Assign(std::span{&volume, 1}), std::invalid_argument);
				PR_EXPECT(set.Empty() && !set.Contains(v3d{0, 0, 0}, MaskAB));
			}

			// A zero-length capsule is a sphere, which is valid.
			auto capsule = sphere;
			capsule.m_shape = EExclusionShape::Capsule;
			PR_EXPECT(ExclusionSet(std::span{&capsule, 1}).Contains(v3d{0, 0, 0.99}, MaskA));
		}

		PRUnitTestMethod(EmptySetGivesHeaderOnlyBlob, Quick)
		{
			// An empty set contains nothing and its blob is a zero header.
			auto const set = ExclusionSet{};
			PR_EXPECT(set.Empty() && !set.Contains(v3d{0, 0, 0}, MaskAB));
			auto const blob = set.Local(v2d{123, 456});
			PR_EXPECT(blob.size() == shared::ExclusionHeaderSize);
			PR_EXPECT(std::all_of(blob.begin(), blob.end(), [](std::byte b) { return b == std::byte{0}; }));
			PR_EXPECT(!BlobContains(blob, v2d{123, 456}, v3d{123, 456, 0}, MaskAB));
			PR_THROWS(set.Local(v2d{std::nan(""), 0}), std::invalid_argument);
		}

		PRUnitTestMethod(BlobMatchesCpuContains, Quick)
		{
			// A mix of rotated shapes and masks far from the world origin, read about origins near and away from them.
			auto rng = std::mt19937{12345};
			auto uniform = [&](double lo, double hi)
			{
				// Uniform real in [lo, hi).
				return std::uniform_real_distribution<double>(lo, hi)(rng);
			};
			auto const centre = v3d{150000, -230000, 40};
			auto const cube = CubePoints(1.5);
			auto volumes = std::vector<ExclusionVolume>{};
			for (int i = 0; i != 64; ++i)
			{
				// Cycle through the shapes and masks with random placement and orientation.
				auto const axis = v3d{uniform(-1, 1), uniform(-1, 1), uniform(-1, 1)};
				auto const len = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z) + 1e-9;
				volumes.push_back(ExclusionVolume{
					.m_shape = static_cast<EExclusionShape>(i % 4),
					.m_mask = static_cast<uint32_t>(1 + i % 3),
					.m_position = {centre.x + uniform(-30, 30), centre.y + uniform(-30, 30), centre.z + uniform(-8, 8)},
					.m_rotation = AxisAngle(axis.x / len, axis.y / len, axis.z / len, uniform(0, 6.28)),
					.m_radius = uniform(0.5, 4),
					.m_half_extents = {uniform(0.5, 4), uniform(0.5, 4), uniform(0.5, 4)},
					.m_half_length = uniform(0, 4),
					.m_hull_points = cube,
				});
			}
			auto const set = ExclusionSet(volumes);

			// Compare the CPU set with the blob reader at random points. Disagreement is allowed only within a millimetre of a boundary.
			for (auto const origin : {v2d{centre.x, centre.y}, v2d{centre.x + 900, centre.y - 700}, v2d{0, 0}})
			{
				// Single precision about the origin limits accuracy, so the world-origin blob is checked with a coarser band.
				auto const blob = set.Local(origin);
				PR_EXPECT(shared::ExclusionBlobWellFormed(blob));
				PR_EXPECT(!shared::ExclusionBlobWellFormed(std::span<std::byte const>(blob).first(blob.size() - 4)));
				auto const band = origin.x == 0 ? 0.05 : 0.001;
				auto inside_count = 0, mismatch_count = 0;
				for (int i = 0; i != 20000; ++i)
				{
					// Test each mask at the same point.
					auto const point = v3d{centre.x + uniform(-36, 36), centre.y + uniform(-36, 36), centre.z + uniform(-14, 14)};
					for (auto const mask : {MaskA, MaskB, MaskAB})
					{
						// A disagreement must be explained by a nearby boundary.
						auto const cpu = set.Contains(point, mask);
						auto const gpu = BlobContains(blob, origin, point, mask);
						inside_count += cpu ? 1 : 0;
						if (cpu == gpu)
							continue;

						++mismatch_count;
						auto near_boundary = false;
						for (int axis = 0; axis != 3 && !near_boundary; ++axis)
						{
							// Nudge the point both ways along each axis.
							for (auto const sign : {-1.0, 1.0})
							{
								// A nudged point that changes the answer shows the point is on a boundary.
								auto nudged = point;
								(axis == 0 ? nudged.x : axis == 1 ? nudged.y : nudged.z) += sign * band;
								near_boundary |= set.Contains(nudged, mask) != cpu;
							}
						}
						PR_EXPECT(near_boundary);
					}
				}
				PR_EXPECT(inside_count > 1000);
				PR_EXPECT(mismatch_count < 20);
			}
		}

		PRUnitTestMethod(ReassignmentReplacesVolumes, Quick)
		{
			// Reusing a set's storage for a different set of volumes gives the same result as a fresh set.
			auto set = ExclusionSet{};
			auto blob = std::vector<std::byte>{};
			for (int frame = 0; frame != 10; ++frame)
			{
				// A moving sphere, as a dynamic set would be updated each frame.
				auto const volume = ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = MaskB, .m_position = {frame * 5.0, 0, 0}, .m_radius = 1};
				set.Assign(std::span{&volume, 1});
				set.Local(v2d{0, 0}, blob);
				PR_EXPECT(set.Contains(v3d{frame * 5.0, 0, 0}, MaskB));
				PR_EXPECT(!set.Contains(v3d{frame * 5.0 - 5.0, 0, 0}, MaskB));
				PR_EXPECT(BlobContains(blob, v2d{0, 0}, v3d{frame * 5.0, 0, 0}, MaskB));
				PR_EXPECT(!BlobContains(blob, v2d{0, 0}, v3d{frame * 5.0 - 5.0, 0, 0}, MaskB));
			}
			set.Assign({});
			PR_EXPECT(set.Empty());
		}
	};
}
#endif
