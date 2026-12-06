//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "pr/physics/terrain/exclusion_volumes.h"

namespace pr::physics::terrain
{
	namespace
	{
		// Upper bound on the number of grid cells, which bounds the size of the grid and the local blob.
		constexpr int MaxGridCells = 1 << 14;

		// Return the dot product of two vectors.
		double Dot(v3d a, v3d b)
		{
			// Written out so the arithmetic is the same for every vector type.
			return a.x * b.x + a.y * b.y + a.z * b.z;
		}

		// Return the cross product of two vectors.
		v3d Cross(v3d a, v3d b)
		{
			// Right-handed cross product.
			return v3d{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
		}

		// Return true if every component is finite.
		bool IsFinite(v3d v)
		{
			// Each component must be finite.
			return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
		}

		// Return the cell coordinate containing 'value' along one axis, clamped to the grid.
		int CellIndex(double value, double origin, double cell_size, int count)
		{
			// The same monotonic arithmetic is used for volume bounds and for queries, so a query inside a volume's bounds finds that volume's cells.
			auto const cell = std::floor((value - origin) / cell_size);
			return static_cast<int>(std::clamp(cell, 0.0, static_cast<double>(count - 1)));
		}

		// Append the bytes of 'value' to 'blob'.
		template <typename T>
		void Append(std::vector<std::byte>& blob, T const& value)
		{
			// Copy the object representation; every blob member is a 32-bit scalar.
			auto const bytes = reinterpret_cast<std::byte const*>(&value);
			blob.insert(blob.end(), bytes, bytes + sizeof(T));
		}
	}

	// Construct a set from 'volumes'.
	ExclusionSet::ExclusionSet(std::span<ExclusionVolume const> volumes)
	{
		// Share the validation and build with Assign.
		Assign(volumes);
	}

	// Replace the volumes of this set, reusing storage.
	void ExclusionSet::Assign(std::span<ExclusionVolume const> volumes)
	{
		// Start from an empty set, so a validation failure leaves the set empty. Clearing keeps the vectors' capacity.
		m_records.clear();
		m_planes.clear();
		m_cells.clear();
		m_indices.clear();
		m_layout = {};
		m_bounds = {.m_min = {1, 1, 1}, .m_max = {-1, -1, -1}};
		m_mask_union = 0;
		if (volumes.size() > static_cast<size_t>(MaxVolumeCount))
			throw std::invalid_argument(std::format("Too many exclusion volumes ({}); the maximum is {}", volumes.size(), MaxVolumeCount));

		try
		{
			// Validate each volume and record its world-to-volume rotation, shape parameters, and world bounds.
			auto lower = v3d{+std::numeric_limits<double>::infinity(), +std::numeric_limits<double>::infinity(), +std::numeric_limits<double>::infinity()};
			auto upper = v3d{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
			for (auto const& volume : volumes)
			{
				// The placement must be finite, with a non-zero rotation, and the mask must name terrain, water, or both.
				auto const& q = volume.m_rotation;
				auto const q_norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
				if (!IsFinite(volume.m_position) || !std::isfinite(q_norm) || q_norm == 0)
					throw std::invalid_argument("Exclusion volume placement must be finite with a non-zero rotation");

				auto const mask = static_cast<uint32_t>(volume.m_mask);
				if (mask < 1 || mask > 3)
					throw std::invalid_argument(std::format("Exclusion volume mask {} is not valid", mask));

				// Build the volume-to-world rotation from the normalised quaternion. Its transpose maps world offsets into volume space.
				auto const x = q.x / q_norm, y = q.y / q_norm, z = q.z / q_norm, w = q.w / q_norm;
				double const to_world[3][3] = {
					{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
					{2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
					{2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)},
				};
				auto record = Record{
					.m_shape = volume.m_shape,
					.m_mask = mask,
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
				m_mask_union |= mask;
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
			m_records.clear();
			m_planes.clear();
			m_cells.clear();
			m_indices.clear();
			m_layout = {};
			m_bounds = {.m_min = {1, 1, 1}, .m_max = {-1, -1, -1}};
			m_mask_union = 0;
			throw;
		}
	}

	// Return the number of volumes.
	int ExclusionSet::Count() const noexcept
	{
		// One record per volume.
		return static_cast<int>(m_records.size());
	}

	// Return true if the set has no volumes.
	bool ExclusionSet::Empty() const noexcept
	{
		// One record per volume.
		return m_records.empty();
	}

	// Return the world-space bounds of every volume.
	ExclusionBounds ExclusionSet::Bounds() const noexcept
	{
		// Computed when the set is built.
		return m_bounds;
	}

	// Return true if 'point' lies inside any volume whose mask shares a bit with 'mask'.
	bool ExclusionSet::Contains(v3d point, EExclusionMask mask) const noexcept
	{
		// An empty set, a mask that no volume has, and a point outside the overall bounds do no further work. The comparisons also reject NaN.
		auto const mask_bits = static_cast<uint32_t>(mask);
		if ((m_mask_union & mask_bits) == 0)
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
			if ((record.m_mask & mask_bits) == 0)
				continue;
			if (point.x < record.m_bounds.m_min.x || point.x > record.m_bounds.m_max.x || point.y < record.m_bounds.m_min.y || point.y > record.m_bounds.m_max.y || point.z < record.m_bounds.m_min.z || point.z > record.m_bounds.m_max.z)
				continue;
			if (RecordContains(record, point))
				return true;
		}
		return false;
	}

	// Prepare the single-precision blob.
	std::vector<std::byte> ExclusionSet::Local(v2d origin_xy) const
	{
		// Share the writer with the storage-reusing overload.
		auto blob = std::vector<std::byte>{};
		Local(origin_xy, blob);
		return blob;
	}

	// Prepare the single-precision blob into caller storage.
	void ExclusionSet::Local(v2d origin_xy, std::vector<std::byte>& blob) const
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

		// Widen every bound by a margin that covers single-precision rounding of local coordinates, then lay out a grid whose origin and cell size
		// are exact floats, so a single-precision reader finds the same cells as this double-precision writer.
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

	// Choose a grid over the set's bounds.
	ExclusionSet::GridLayout ExclusionSet::ChooseLayout(v2d frame_origin, double margin, bool fp32) const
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

	// Fill the grid cells and index list.
	void ExclusionSet::FillGrid(GridLayout const& layout, v2d frame_origin, double margin, std::vector<Cell>& cells, std::vector<uint32_t>& indices) const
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

	// Append the face planes of a convex hull.
	void ExclusionSet::AddHullPlanes(std::span<v3d const> points, Record& record)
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

		// Compute each face's plane in double from the original points. Push each plane out to the farthest point, so every given point is inside
		// even where the single-precision hull differs slightly, and merge faces that share a plane.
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
	bool ExclusionSet::RecordContains(Record const& record, v3d point) const noexcept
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
}
