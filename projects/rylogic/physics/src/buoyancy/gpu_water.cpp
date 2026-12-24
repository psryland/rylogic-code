//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "src/buoyancy/gpu_water.h"
#include "src/compute/integrate_gpu.h"
#include "src/compute/sweep_gpu.h"
#include "pr/physics/articulation/articulation.h"
#include "pr/physics/rigid_body/rigid_body.h"
#include "pr/physics/terrain/exclusion_masks.hlsli"
#include "pr/physics/terrain/landscape/baseline_surface.h"
#include "pr/physics/terrain/water/water_field.hlsli"
#include "src/utility/shader_recipes.h"
#include "src/utility/parallel.h"

namespace pr::physics
{
	using namespace pr::compute;
	namespace
	{
		// Threads per group in the sample and reduce kernels. Must match gpu_water.hlsl. The reducer sums one partial per sample group on a
		// single thread group, so at most the reduce thread count of groups serve each hull; larger hulls stream extra samples through the same threads.
		constexpr int SampleThreadCount = 256;
		constexpr int ReduceThreadCount = 128;

		// Read the header of a water exclusion blob. An empty blob has no volumes.
		geometry::shared::ExclusionLocalHeader ExclusionHeader(std::span<std::byte const> blob)
		{
			// The zero header means "no volumes".
			auto header = geometry::shared::ExclusionLocalHeader{};
			if (!blob.empty())
				memcpy(&header, blob.data(), sizeof(header));

			return header;
		}

		// True if the blob has at least one volume that excludes water.
		bool ExcludesWater(geometry::shared::ExclusionLocalHeader const& header)
		{
			return header.m_volume_count != 0 && (header.m_mask_union & terrain::shared::ExclusionMaskWater) != 0;
		}

		// An upper bound on the distance from the blob's origin to any point of its volumes, under any rotation.
		float ExclusionReach(geometry::shared::ExclusionLocalHeader const& header)
		{
			// The grid and height range bound every volume. The sum of the per-axis extents bounds the length.
			auto const x = std::max(std::abs(header.m_grid_origin_x), std::abs(header.m_grid_origin_x + header.m_cells_x * header.m_cell_size));
			auto const y = std::max(std::abs(header.m_grid_origin_y), std::abs(header.m_grid_origin_y + header.m_cells_y * header.m_cell_size));
			auto const z = std::max(std::abs(header.m_min_z), std::abs(header.m_max_z));
			return x + y + z;
		}

		// True if 'bbox' may overlap a water exclusion volume of the world-space 'blob'.
		bool MayOverlapWaterExclusion(std::span<std::byte const> blob, BBox const& bbox)
		{
			// The grid and height range bound every volume, so a box outside them cannot meet one.
			auto const header = ExclusionHeader(blob);
			if (!ExcludesWater(header))
				return false;

			auto const max_x = header.m_grid_origin_x + header.m_cells_x * header.m_cell_size;
			auto const max_y = header.m_grid_origin_y + header.m_cells_y * header.m_cell_size;
			return
				bbox.m_centre.x + bbox.m_radius.x >= header.m_grid_origin_x && bbox.m_centre.x - bbox.m_radius.x <= max_x &&
				bbox.m_centre.y + bbox.m_radius.y >= header.m_grid_origin_y && bbox.m_centre.y - bbox.m_radius.y <= max_y &&
				bbox.m_centre.z + bbox.m_radius.z >= header.m_min_z && bbox.m_centre.z - bbox.m_radius.z <= header.m_max_z;
		}

		// True if 'bbox' may overlap a water exclusion volume carried by the owner of 'mask', whatever the owner's rotation.
		bool MayOverlapBodyExclusion(GpuWater::BodyMask const& mask, BBox const& bbox)
		{
			// Compare the distance from the owner's origin to the box with the reach of the owner's volumes.
			auto const header = ExclusionHeader(mask.m_blob);
			if (!ExcludesWater(header))
				return false;

			auto const d = Abs(mask.m_origin_ws - bbox.m_centre).w0() - bbox.m_radius.w0();
			auto const gap = v4{std::max(d.x, 0.0f), std::max(d.y, 0.0f), std::max(d.z, 0.0f), 0.0f};
			return LengthSq(gap) <= Sqr(ExclusionReach(header));
		}

		// Root constants for both kernels. Must match 'CBufGpuWater' in gpu_water.hlsl.
		struct CBufWater
		{
			int m_hull_count;
			int m_group_count;
			int m_dispatch_width;
			float m_time_s;
			float m_water_level;
			float m_fluid_density;
			float m_linear_drag_coefficient;
			float m_angular_drag_coefficient;
			float m_quadratic_drag_coefficient;
			float m_tangential_drag_coefficient;
			float m_added_mass_coefficient;
			float m_radiation_damping;
			float m_time_step_s;
			int m_enable_diagnostics;
			float m_wave_resistance;
			float m_air_density;
			float m_gravity;
			int m_axis;
			float m_mask_reach;
			int m_wind_count;
			int m_nx, m_ny, m_nz;
			int m_sample_wind;
			float m_origin_x, m_origin_y, m_cell_size;
			int m_wake_begin;
			float m_wake_speed;
		};
		static_assert(sizeof(CBufWater) % sizeof(uint32_t) == 0);

		// Mirrors HLSL BuoyancySums; see gpu_water.hlsl for the meaning of each sum. The host only sizes the buffer.
		struct GpuWaterPartial
		{
			float m_sums[55];
		};
		static_assert(sizeof(GpuWaterPartial) == 220);

		// Mirrors HLSL BuoyancyDiagnostic.
		struct GpuWaterDiagnostic
		{
			v4 m_force_ws;
			v4 m_torque_ws;
			v4 m_centre_buoyancy_ws;
			float m_volume_m3;
			int m_valid;
			float m_pad0;
			float m_pad1;
		};
		static_assert(sizeof(GpuWaterDiagnostic) == 64);

		// Per-hull header. Mirrors HLSL BuoySurfHeader. 'm_prim_base' and 'm_prim_count' index the variant's resident plan records,
		// 'm_element_base' and 'm_element_count' index the frame's concatenated local water elements, and 'm_group_base' and 'm_group_count'
		// are the hull's range of sample groups and reduction partials.
		struct GpuWaterHeader
		{
			int m_body_index;
			int m_prim_base;
			int m_prim_count;
			int m_total_surface_samples;
			int m_element_base;
			int m_element_count;
			float m_water_max_height;
			int m_group_base;
			int m_group_count;
			int m_wind_index;
		};
		static_assert(sizeof(GpuWaterHeader) == 40);

		// Compile one water kernel. The constructor and precompilation share this so their cache keys match.
		std::vector<uint8_t> CompileWaterKernel(wchar_t const* entry_point, IShaderCache* shader_cache)
		{
			// The optional cache skips DXC when the source is unchanged.
			auto resolver = shader_cache::ResourceSourceResolver{};
			return ShaderCompiler{}
				.Source("src/buoyancy/gpu_water.hlsl", resolver)
				.Cache(shader_cache)
				.HlslVersion(EHlslVersion::Hlsl2021)
				.Define(L"SHADER_BUILD")
				.Optimise(true)
				.ShaderModel(L"cs_6_6")
				.EntryPoint(entry_point)
				.Compile();
		}
		// Sample the wind and apply drag to bodies outside the surface pass.
		std::vector<uint8_t> CompileWindKernel(IShaderCache* shader_cache)
		{
			// Share the normal water shader cache.
			return CompileWaterKernel(L"CSWind", shader_cache);
		}
		// Project moving owners before the broadphase sorts them.
		std::vector<uint8_t> CompileProjectionKernel(IShaderCache* shader_cache)
		{
			// Share the normal water shader cache.
			return CompileWaterKernel(L"CSProjectOwners", shader_cache);
		}
		std::vector<uint8_t> CompileSampleKernel(IShaderCache* shader_cache)
		{
			return CompileWaterKernel(L"CSBuoyancySurfaceSamples", shader_cache);
		}
		std::vector<uint8_t> CompileReduceKernel(IShaderCache* shader_cache)
		{
			return CompileWaterKernel(L"CSBuoyancySurfaceReduce", shader_cache);
		}

		// Create a default-heap UAV buffer of 'count' elements.
		template <typename T>
		D3DPtr<ID3D12Resource> CreateUavBuffer(ID3D12Device* device, int count, std::string_view name)
		{
			// Buffers start in COMMON but are tracked with a UAV default state, relying on buffer promotion for first use.
			auto const desc = D3D12_RESOURCE_DESC{
				.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER,
				.Alignment = D3D12_DEFAULT_RESOURCE_PLACEMENT_ALIGNMENT,
				.Width = static_cast<UINT64>(count) * sizeof(T),
				.Height = 1,
				.DepthOrArraySize = 1,
				.MipLevels = 1,
				.Format = DXGI_FORMAT_UNKNOWN,
				.SampleDesc = DXGI_SAMPLE_DESC{ .Count = 1, .Quality = 0 },
				.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
				.Flags = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
			};
			auto res = D3DPtr<ID3D12Resource>{};
			auto const& heap_props = HeapProps::Default();
			Check(device->CreateCommittedResource(&heap_props, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_COMMON, nullptr, __uuidof(ID3D12Resource), reinterpret_cast<void**>(res.address_of())));
			DefaultResState(res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			DebugName(res, name);
			PR_GPU_MEMORY_TRACK(res.get(), name);
			return res;
		}

		// Throw unless 'value' is finite and non-negative.
		void RequireNonNegative(float value, char const* what)
		{
			if (!std::isfinite(value) || value < 0.0f)
				throw std::invalid_argument(std::format("Water {} must be finite and non-negative", what));
		}
	}

	// Validate the water parameters. The field validates itself on construction.
	void WaterConfig::Validate() const
	{
		// Density scales every water force, so it must be positive; clear the water to remove it.
		m_surface.Validate();
		if (!std::isfinite(m_density) || m_density <= 0.0f)
			throw std::invalid_argument("Water density must be finite and positive");

		// Gravity gives the water its pressure and its wave speeds, so it must be positive.
		if (!std::isfinite(m_gravity) || m_gravity <= 0.0f)
			throw std::invalid_argument("Water gravity must be finite and positive");

		// The remaining coefficients scale forces, so they must not be negative.
		RequireNonNegative(m_quadratic_drag_coefficient, "quadratic drag coefficient");
		RequireNonNegative(m_tangential_drag_coefficient, "tangential drag coefficient");
		RequireNonNegative(m_added_mass_coefficient, "added-mass coefficient");
		RequireNonNegative(m_radiation_damping, "radiation damping");
		RequireNonNegative(m_wave_resistance, "wave resistance");
		RequireNonNegative(m_air.m_density, "air density");

		// Time-constants may be any finite value because non-positive values disable their term.
		if (!std::isfinite(m_linear_drag_time_constant_s))
			throw std::invalid_argument("Water linear drag time-constant must be finite");
		if (!std::isfinite(m_angular_drag_time_constant_s))
			throw std::invalid_argument("Water angular drag time-constant must be finite");
	}

	// Add the recipes for the water kernels.
	void AppendWaterShaderRecipes(std::vector<ShaderRecipe>& recipes)
	{
		// The kernels do not depend on the water configuration.
		recipes.push_back({ .m_name = "Water.CSWind", .m_compile = CompileWindKernel });
		recipes.push_back({ .m_name = "Water.CSProjectOwners", .m_compile = CompileProjectionKernel });
		recipes.push_back({ .m_name = "Water.CSBuoyancySurfaceSamples", .m_compile = CompileSampleKernel });
		recipes.push_back({ .m_name = "Water.CSBuoyancySurfaceReduce", .m_compile = CompileReduceKernel });
	}

	// Compile the pipelines once; changing the water configuration later does not need new pipelines.
	GpuWater::GpuWater(Gpu& gpu, WaterConfig config, IShaderCache* shader_cache)
		: m_gpu(gpu)
		, m_config(std::move(config))
		, m_level_sweep_lo(m_config.m_field.Level())
		, m_level_sweep_hi(m_config.m_field.Level())
		, m_surface_step()
		, m_reduce_step()
		, m_shapes()
		, m_visible()
		, m_records()
		, m_patches()
		, m_active()
		, m_elements()
		, m_group_count()
		, m_dispatch_width()
		, m_elements_addr(nullptr)
		, m_headers_addr(nullptr)
		, m_group_hulls_addr(nullptr)
		, m_exclusions_static_addr(nullptr)
		, m_exclusions_dynamic_addr(nullptr)
		, m_body_masks()
		, m_r_partials()
		, m_r_diagnostics()
		, m_partial_capacity()
		, m_diagnostic_capacity()
		, m_pending_readback()
		, m_pending_keys()
		, m_diagnostics()
		, m_queries()
		, m_query_readback()
		, m_query_capacity()
		, m_query_count()
		, m_frequency()
		, m_gpu_ms()
	{
		// The sample pass reads the bodies, water elements, primitives, sample visibility masks, headers, patches, primitive records,
		// the hull of each group, and the static and dynamic water exclusions, and writes one partial sum per thread group. Root parameter order must match the binding order in Apply.
		m_config.Validate();
		m_wind_step.m_sig = RootSig(ERootSigFlags::ComputeOnly)
			.U32<CBufWater>(hlsl::ECBufReg::b0)
			.UAV(hlsl::EUAVReg::u0)
			.SRV(hlsl::ESRVReg::t0)
			.SRV(hlsl::ESRVReg::t7)
			.UAV(hlsl::EUAVReg::u5)
			.Create(gpu, "Physics.Water.Wind.RootSig");
		m_wind_step.m_pso = ComputePSO(m_wind_step.m_sig.get(), CompileWindKernel(shader_cache)).Cache(shader_cache).Create(gpu, "Physics.Water.Wind.PSO");
		m_project_step.m_sig = RootSig(ERootSigFlags::ComputeOnly)
			.U32<CBufWater>(hlsl::ECBufReg::b0)
			.UAV(hlsl::EUAVReg::u0)
			.SRV(hlsl::ESRVReg::t5)
			.UAV(hlsl::EUAVReg::u3)
			.UAV(hlsl::EUAVReg::u4)
			.Create(gpu, "Physics.Water.Project.RootSig");
		m_project_step.m_pso = ComputePSO(m_project_step.m_sig.get(), CompileProjectionKernel(shader_cache)).Cache(shader_cache).Create(gpu, "Physics.Water.Project.PSO");
		m_surface_step.m_sig = RootSig(ERootSigFlags::ComputeOnly)
			.U32<CBufWater>(hlsl::ECBufReg::b0)
			.UAV(hlsl::EUAVReg::u0)
			.SRV(hlsl::ESRVReg::t1)
			.SRV(hlsl::ESRVReg::t3)
			.SRV(hlsl::ESRVReg::t6)
			.SRV(hlsl::ESRVReg::t8)
			.SRV(hlsl::ESRVReg::t9)
			.SRV(hlsl::ESRVReg::t11)
			.SRV(hlsl::ESRVReg::t12)
			.SRV(hlsl::ESRVReg::t2)
			.SRV(hlsl::ESRVReg::t4)
			.SRV(hlsl::ESRVReg::t5)
			.SRV(hlsl::ESRVReg::t13)
			.SRV(hlsl::ESRVReg::t14)
			.UAV(hlsl::EUAVReg::u5)
			.UAV(hlsl::EUAVReg::u1)
			.Create(gpu, "Physics.Water.Samples.RootSig");
		m_surface_step.m_pso = ComputePSO(m_surface_step.m_sig.get(), CompileSampleKernel(shader_cache)).Cache(shader_cache).Create(gpu, "Physics.Water.Samples.PSO");

		// The reduce pass sums each hull's partials, applies the implicit response to the body, and optionally writes a diagnostic.
		m_reduce_step.m_sig = RootSig(ERootSigFlags::ComputeOnly)
			.U32<CBufWater>(hlsl::ECBufReg::b0)
			.UAV(hlsl::EUAVReg::u0)
			.SRV(hlsl::ESRVReg::t8)
			.UAV(hlsl::EUAVReg::u1)
			.UAV(hlsl::EUAVReg::u2)
			.Create(gpu, "Physics.Water.Reduce.RootSig");
		m_reduce_step.m_pso = ComputePSO(m_reduce_step.m_sig.get(), CompileReduceKernel(shader_cache)).Cache(shader_cache).Create(gpu, "Physics.Water.Reduce.PSO");
	}

	// Replace the water parameters.
	void GpuWater::Config(WaterConfig config)
	{
		// Shape data depends on the surface sample policy only. Each shape's request comes from the policy and the shape's own size, so a cache
		// entry for an unchanged shape stays valid while the policy is unchanged.
		config.Validate();
		if (config.m_surface != m_config.m_surface)
			ClearShapes();

		// A sleeping object that the still water passed over may now be partly wet or partly dry, so remember the levels passed through.
		m_level_sweep_lo = std::min(m_level_sweep_lo, config.m_field.Level());
		m_level_sweep_hi = std::max(m_level_sweep_hi, config.m_field.Level());
		m_config = std::move(config);
	}

	// Forget cached shape data and diagnostics.
	void GpuWater::Reset()
	{
		// Pointers to caller-owned shapes may now be dangling or reused.
		ClearShapes();
		m_diagnostics.clear();
	}

	// Forget the cached data of a shape that is about to be destroyed.
	void GpuWater::ForgetShape(collision::Shape const& shape)
	{
		// Drop dry bitsets classified from this shape, because a later prototype can reuse the same address.
		RefreshShapeTransform(shape);

		// Shape retirement also drops every sampling density of that prototype.
		if (std::erase_if(m_shapes, [&](auto const& entry) { return entry.first.first == &shape; }) != 0)
			CompactPlans();
	}

	// Reclassify the samples of a shape whose shape-to-root transform changed.
	void GpuWater::RefreshShapeTransform(collision::Shape const& shape)
	{
		// The dry bitsets are classified from the leaf transform, but their keys hold only the shape address. Emptying the host data rebuilds them.
		if (std::ranges::any_of(m_mask_keys, [&](MaskKey const& key) { return key.m_plan.first == &shape; }))
			m_body_masks.m_cpu.clear();
	}

	// Compact the resident streams once, even when a frame retires many scales together.
	void GpuWater::CompactPlans()
	{
		// Several exact scales can select one lattice. Traverse each live block once in original order so it can move down in place.
		auto blocks = std::map<int, int>{};
		for (auto const& [key, variant] : m_shapes)
			blocks.emplace(variant.m_prim_base, variant.m_prim_count);

		// A moved block invalidates the GPU copy from its destination, but the prefix before the first move stays resident.
		auto move = [](auto& arr, int from, int to, int count)
		{
			// All three resident element types are GPU buffer records, so overlapping ranges can be moved bytewise.
			if (count != 0 && from != to)
			{
				memmove(arr.m_cpu.data() + to, arr.m_cpu.data() + from, size_t(count) * sizeof(arr.m_cpu[0]));
				arr.m_uploaded = std::min(arr.m_uploaded, to);
			}
		};
		int record_end = 0, patch_end = 0, visible_end = 0;
		for (auto& [old_base, count_or_base] : blocks)
		{
			// Replace each original count with its destination for the final update of every referring variant.
			auto const count = std::exchange(count_or_base, record_end);
			auto first_sample = 0;
			for (int k = 0; k != count; ++k)
			{
				// Preserve the patch descriptors and sibling mask of this leaf while rebasing their offsets in its record.
				auto record = m_records.m_cpu[old_base + k];
				auto const words = (record.m_sample_end - first_sample + 31) / 32;
				move(m_patches, record.m_patch_begin, patch_end, record.m_patch_count);
				move(m_visible, record.m_visible_base, visible_end, words);
				if (record_end != old_base + k || record.m_patch_begin != patch_end || record.m_visible_base != visible_end)
					m_records.m_uploaded = std::min(m_records.m_uploaded, record_end);

				record.m_patch_begin = patch_end;
				record.m_visible_base = visible_end;
				m_records.m_cpu[record_end++] = record;
				patch_end += record.m_patch_count;
				visible_end += words;
				first_sample = record.m_sample_end;
			}
		}

		// Retain buffer capacity as a high-water mark, not historical geometry or sample counts.
		auto truncate = [](auto& arr, int end)
		{
			arr.m_cpu.resize(end);
			arr.m_uploaded = std::min(arr.m_uploaded, end);
		};
		truncate(m_records, record_end);
		truncate(m_patches, patch_end);
		truncate(m_visible, visible_end);
		for (auto& [key, variant] : m_shapes)
			variant.m_prim_base = blocks.at(variant.m_prim_base);
	}

	// Forget every cached shape and its resident geometry.
	void GpuWater::ClearShapes()
	{
		// Emptying the host arrays makes the next sync upload from the start, so the buffers can be reused.
		m_shapes.clear();
		m_mask_keys.clear();
		m_body_masks.m_cpu.clear();
		m_body_masks.m_uploaded = 0;
		auto clear = [](auto& arr)
		{
			arr.m_cpu.clear();
			arr.m_uploaded = 0;
		};
		clear(m_visible);
		clear(m_records);
		clear(m_patches);
	}

	// Select and stage the hulls that may be wet this frame.
	void GpuWater::BeginFrame(GpuJob& job, std::span<Hull const> hulls, float elapsed_s, int substeps, std::span<std::byte const> exclusions_static, std::span<std::byte const> exclusions_dynamic, std::span<BodyMask const> masks)
	{
		// Start an empty frame. Diagnostics and timestamps are only recorded for frames that dispatch.
		m_active.clear();
		m_elements.clear();
		m_pending_keys.clear();
		m_pending_readback = {};
		m_wake_readback = {};
		m_wake_keys.clear();
		m_query_count = 0;

		// Select the wet hulls, and cache their shapes in one batch so new shapes are built in parallel.
		auto const& field = m_config.m_field;
		auto& wet = m_wet;
		wet.clear();
		for (auto const& hull : hulls)
		{
			// A cheap conservative test first, so hulls far from the water cost nothing more.
			if (hull.m_ignore_water || hull.m_sleeping || !MayBeWet(hull, field, elapsed_s))
				continue;

			wet.push_back(&hull);
		}
		CacheShapes(wet);

		// Find the local water elements of each wet hull.
		auto const level = field.Level();
		auto buffer = std::array<terrain::water::WaterFieldElement, terrain::water::MaxElementCount>{};
		for (auto const* wet_hull : wet)
		{
			// The local elements found at the centre of the hull's bounds are used over the whole hull for the frame (see WaterConfig).
			auto const& hull = *wet_hull;
			auto const centre = terrain::v2d{hull.m_bbox_ws.m_centre.x, hull.m_bbox_ws.m_centre.y};
			auto const elements = field.LocalElements(centre, buffer);

			// The highest surface these elements can make, inflated so float rounding on the GPU can never put a wet sample above it.
			auto bound = level;
			for (auto const& element : elements)
				bound += terrain::water::shared::WaterFieldElementAmplitudeBound(element);

			bound += 1e-6 * (std::abs(bound) + static_cast<double>(elements.size()) * (bound - level));
			auto const water_max_height = std::nextafter(static_cast<float>(bound), std::numeric_limits<float>::infinity());

			// Skip hulls whose whole shape is above that surface. The shader would find every sample dry, so this does not change the result.
			// Heights are measured along world +Z, the water's up.
			auto const& shape = m_shapes.at({hull.m_shape, hull.m_shape_scale});
			auto const dry_margin = std::max(hull.m_shape_scale * shape.m_eps, 1e-4f) + hull.m_shape_scale * shape.m_max_half_cell_height;
			if (hull.m_bbox_ws.LowerZ() > water_max_height + dry_margin)
				continue;

			m_active.push_back(ActiveHull{
				.m_step_index = hull.m_step_index,
				.m_shape = &shape,
				.m_element_base = isize(m_elements),
				.m_element_count = isize(elements),
				.m_water_max_height = water_max_height,
				.m_group_base = 0,
				.m_group_count = 0,
				.m_key = hull.m_key,
				.m_wind_index = static_cast<int>(wet_hull - hulls.data()),
			});
			m_elements.insert(m_elements.end(), elements.begin(), elements.end());
		}
		// Negative entries identify bodies whose dry cells are handled by the surface pass. Keep the compact hull order across substeps.
		m_wind_count = m_wind.m_resource && m_config.m_air.m_density > 0 && m_config.m_quadratic_drag_coefficient > 0 ? isize(hulls) : 0;
		m_sample_wind = m_wind_count != 0;
		if (m_sample_wind)
		{
			// One upload word per body, including links whose packed indices may not be contiguous.
			auto upload = job.m_upload.Alloc<int>(m_wind_count);
			auto indices = upload.ptr<int>();
			for (int i = 0; i != m_wind_count; ++i)
				indices[i] = hulls[i].m_step_index;

			// Complementing also marks packed body zero.
			for (auto const& active : m_active)
				indices[active.m_wind_index] = ~active.m_step_index;

			// Sleepers stay out of the surface pass, so a sleeper wholly below the lowest surface over its footprint has no air exposure.
			// Mark it like a surface candidate so it receives no dry drag. Partly exposed sleepers keep the dry drag so strong wind can wake them.
			// Water exclusions can open air pockets below the surface, so a sleeper that may touch one also keeps the dry drag.
			for (int i = 0; i != m_wind_count; ++i)
			{
				// A sleeper does not move, so its bounds hold for the whole frame.
				auto const& hull = hulls[i];
				if (!hull.m_sleeping || hull.m_ignore_water)
					continue;

				auto const& bbox = hull.m_bbox_ws;
				auto const lo = terrain::v2d{bbox.m_centre.x - bbox.m_radius.x, bbox.m_centre.y - bbox.m_radius.y};
				auto const hi = terrain::v2d{bbox.m_centre.x + bbox.m_radius.x, bbox.m_centre.y + bbox.m_radius.y};
				if (!(static_cast<double>(bbox.m_centre.z + bbox.m_radius.z) < field.MinHeight(lo, hi)))
					continue;

				// Exclusions are rare, so test them only for sleepers that are otherwise wholly submerged.
				auto const may_be_dry =
					MayOverlapWaterExclusion(exclusions_static, bbox) ||
					MayOverlapWaterExclusion(exclusions_dynamic, bbox) ||
					std::ranges::any_of(masks, [&](BodyMask const& mask) { return MayOverlapBodyExclusion(mask, bbox); });
				if (!may_be_dry)
					indices[i] = ~hull.m_step_index;
			}

			// Retain the sampled velocities across the frame's substeps.
			m_wind_indices = upload;

			// Sleeping articulation links are wake probes at the tail of the list (see 'Hull'). Record their owners for the final readback.
			m_wake_begin = m_wind_count;
			while (m_wake_begin != 0 && hulls[m_wake_begin - 1].m_sleeping && hulls[m_wake_begin - 1].m_key.m_link >= 0)
				--m_wake_begin;

			for (int i = m_wake_begin; i != m_wind_count; ++i)
				m_wake_keys.push_back(hulls[i].m_key);

			assert(std::ranges::none_of(hulls.first(m_wake_begin), [](Hull const& h) { return h.m_sleeping && h.m_key.m_link >= 0; }) && "Sleeping articulation links must follow all other hulls");
			if (m_wind_capacity < m_wind_count)
			{
				// Grow geometrically as bodies join the world.
				m_wind_capacity = std::max(m_wind_count, 2 * m_wind_capacity);
				m_body_wind = CreateUavBuffer<v4>(m_gpu, m_wind_capacity, "Physics.Water.BodyWind");
			}
			job.m_barriers.Transition(m_body_wind.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS).Commit();
		}
		if (m_active.empty())
			return;

		// Give each hull only the sample groups its own surface needs, so small hulls do not pay for the largest one. Each group's partial
		// is reduced by one thread of the hull's reduce group, which bounds the groups per hull; larger hulls stream extra samples through them.
		auto const hull_count = isize(m_active);
		if (hull_count > 65535)
			throw std::runtime_error("Water hull count exceeds the dispatch dimension");

		m_group_count = 0;
		for (auto& active : m_active)
		{
			active.m_group_base = m_group_count;
			active.m_group_count = std::clamp((active.m_shape->m_total_surface_samples + SampleThreadCount - 1) / SampleThreadCount, 1, ReduceThreadCount);
			m_group_count += active.m_group_count;
		}
		m_dispatch_width = std::min(m_group_count, 65535);
		EnsureGpuCapacity(job, m_group_count, m_config.m_enable_diagnostics ? hull_count : 1);

		// Grow the timestamp storage to two queries per substep before any substep is recorded.
		if (substeps < 1)
			throw std::runtime_error("Water substep count must be positive");

		if (m_query_capacity < 2 * substeps)
		{
			auto const query_count = 2 * substeps;
			auto desc = D3D12_QUERY_HEAP_DESC{.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP, .Count = s_cast<UINT>(query_count)};
			auto queries = D3DPtr<ID3D12QueryHeap>{};
			Check(m_gpu->CreateQueryHeap(&desc, __uuidof(ID3D12QueryHeap), (void**)queries.address_of()));
			auto readback = ResDesc::Buf<uint64_t>(query_count, {});
			readback.HeapProps = HeapProps(D3D12_HEAP_TYPE_READBACK);
			readback.DefaultState = D3D12_RESOURCE_STATE_COPY_DEST;
			m_query_readback = m_gpu.CreateResource(readback, job, "Physics.Water.Timestamps");
			Check(job.m_queue->GetTimestampFrequency(&m_frequency));
			m_queries = std::move(queries);
			m_query_capacity = query_count;
		}

		// Upload the geometry of shapes built since the last frame. Steady-state frames upload nothing here.
		SyncResident(job, m_visible, "Physics.Water.Visible");
		SyncResident(job, m_records, "Physics.Water.PrimRecords");
		SyncResident(job, m_patches, "Physics.Water.Patches");

		// Emit one header per hull referencing its shape's resident geometry, its local elements, and its sample groups, and map each group to its hull.
		auto upload_headers = job.m_upload.Alloc<GpuWaterHeader>(hull_count);
		auto upload_elements = job.m_upload.Alloc<terrain::water::WaterFieldElement>(std::max(isize(m_elements), 1));
		auto upload_group_hulls = job.m_upload.Alloc<int>(m_group_count);
		auto headers = upload_headers.ptr<GpuWaterHeader>();
		auto group_hulls = upload_group_hulls.ptr<int>();
		for (int i = 0; i != hull_count; ++i)
		{
			auto const& active = m_active[i];
			auto const& shape = *active.m_shape;
			std::fill_n(group_hulls + active.m_group_base, active.m_group_count, i);
			headers[i] = GpuWaterHeader{
				.m_body_index = active.m_step_index,
				.m_prim_base = shape.m_prim_base,
				.m_prim_count = shape.m_prim_count,
				.m_total_surface_samples = shape.m_total_surface_samples,
				.m_element_base = active.m_element_base,
				.m_element_count = active.m_element_count,
				.m_water_max_height = active.m_water_max_height,
				.m_group_base = active.m_group_base,
				.m_group_count = active.m_group_count,
				.m_wind_index = active.m_wind_index,
			};
		}

		// Stage the local elements. A flat field has none, so the single bound entry is zeroed.
		memset(upload_elements.ptr<std::byte>(), 0, sizeof(terrain::water::WaterFieldElement));
		std::copy(m_elements.begin(), m_elements.end(), upload_elements.ptr<terrain::water::WaterFieldElement>());

		m_headers_addr = upload_headers;
		m_elements_addr = upload_elements;
		m_group_hulls_addr = upload_group_hulls;

		// Stage both exclusion blobs. Each is a whole number of words. An empty span means no volumes and is staged as a header of zeros,
		// which the shader rejects at once.
		auto stage_blob = [&job](std::span<std::byte const> blob) -> GpuAddress
		{
			assert(blob.size() % sizeof(uint32_t) == 0);
			auto const words = std::max<int>(static_cast<int>(blob.size() / sizeof(uint32_t)), static_cast<int>(geometry::shared::ExclusionHeaderSize / sizeof(uint32_t)));
			auto upload = job.m_upload.Alloc<uint32_t>(words);
			memset(upload.ptr<std::byte>(), 0, words * sizeof(uint32_t));
			if (!blob.empty())
				memcpy(upload.ptr<std::byte>(), blob.data(), blob.size());

			return upload;
		};
		m_exclusions_static_addr = stage_blob(exclusions_static);
		m_exclusions_dynamic_addr = stage_blob(exclusions_dynamic);

		// Owners and wet hulls are in packed body order. Static owners can shelter another body without sampling water themselves.
		auto& keys = m_next_keys;
		keys.clear();
		keys.reserve(masks.size());
		auto next = wet.begin();
		for (auto const& mask : masks)
		{
			// A dry or sleeping owner has no active sample ordinals.
			while (next != wet.end() && (*next)->m_step_index < mask.m_index)
				++next;

			auto plan = PlanKey{};
			if (next != wet.end() && (*next)->m_step_index == mask.m_index)
				plan = {(*next)->m_shape, (*next)->m_shape_scale};

			keys.push_back({mask.m_index, mask.m_revision, plan});
		}

		// Only the packed mask keys, not borrowed hull pointers, survive staging.
		wet.clear();

		// The sample and its owner's cavity move together. Classify that pair once, leaving only other owners for runtime point tests.
		auto& data = m_body_masks.m_cpu;
		if (!m_body_masks.m_uploaded || data.empty() || keys != m_mask_keys)
		{
			// Each entry holds the packed body index, grid byte offset and dry bitset byte offset.
			m_body_masks.m_uploaded = 0;
			data.assign(1 + 3 * masks.size(), 0u);
			data[0] = static_cast<uint32_t>(masks.size());
			m_mask_reach = 0;

			// Only identical local grids on the same sampling plan can share both their planes and their dry bits.
			auto shared = std::map<std::pair<PlanKey, std::string_view>, size_t>{};
			for (size_t i = 0; i != masks.size(); ++i)
			{
				// Keep all byte addresses representable in the shader.
				auto const& [index, revision, plan] = keys[i];
				auto const blob = masks[i].m_blob;
				data[1 + 3*i] = static_cast<uint32_t>(index);
				auto const bytes = std::string_view(reinterpret_cast<char const*>(blob.data()), blob.size());
				auto const [match, inserted] = shared.try_emplace(std::pair{plan, bytes}, i);
				if (!inserted)
				{
					// Retain a separate pose index for each instance.
					data[2 + 3*i] = data[2 + 3*match->second];
					data[3 + 3*i] = data[3 + 3*match->second];
					continue;
				}

				// Bound the distance from the owner origin under any rotation, including pockets outside the collision shape.
				auto header = geometry::shared::ExclusionLocalHeader{};
				memcpy(&header, blob.data(), sizeof(header));
				m_mask_reach = std::max(m_mask_reach, ExclusionReach(header));
				auto const shape = plan.first ? &m_shapes.at(plan) : nullptr;
				auto const bits = data.size() + blob.size() / sizeof(uint32_t);
				auto const end = bits + (shape ? (size_t(shape->m_total_surface_samples) + 31) / 32 : 0);
				if (end > UINT32_MAX / sizeof(uint32_t))
					throw std::length_error("Body water exclusions exceed GPU buffer addressing");

				auto const grid = data.size();
				data.resize(end);
				data[2 + 3*i] = static_cast<uint32_t>(grid * sizeof(uint32_t));
				data[3 + 3*i] = static_cast<uint32_t>(bits * sizeof(uint32_t));
				memcpy(data.data() + grid, blob.data(), blob.size());
				if (!shape)
					continue;

				// Use the resident patch order and float grid reader so a bit addresses the same cell as the sample shader.
				auto const prims = buoyancy::CollectPrimitives(*plan.first);
				auto ordinal = 0u;
				for (int k = 0; k != shape->m_prim_count; ++k)
				{
					// Both the leaf offset and the emitted point scale with the prototype.
					auto const& rec = m_records.m_cpu[shape->m_prim_base + k];
					auto begin = 0u;
					for (int j = 0; j != rec.m_patch_count; ++j)
					{
						// Patch ends count samples from the start of this leaf.
						auto const& patch = m_patches.m_cpu[rec.m_patch_begin + j];
						for (auto n = begin; n != patch.m_sample_end; ++n, ++ordinal)
						{
							// Dry cells retain air drag, so keep them distinct from hidden samples.
							auto const p = (prims[k]->m_s2r * surface::EmitSurfaceSample(patch, n - begin).m_pos_local) * plan.second;
							if (geometry::shared::ExclusionContains(geometry::shared::ExclusionBlobView{blob}, 0, hlsl::float3(p.x, p.y, p.z), terrain::shared::ExclusionMaskWater))
								data[bits + ordinal / 32] |= 1u << (ordinal % 32);
						}
						begin = patch.m_sample_end;
					}
				}
			}
			m_mask_keys.swap(keys);
		}
		SyncResident(job, m_body_masks, "Physics.Water.BodyMasks");
	}

	// Record one substep's sampled water forces.
	void GpuWater::Apply(GpuJob& job, GpuIntegrator& integrator, GpuSortAndSweep& broadphase, int axis, ID3D12Resource* shapes, float dt, double time_s, bool final_substep)
	{
		// Dry frames without a field have no work.
		if ((m_active.empty() && !m_wind_count) || !(dt > 0.0f))
			return;

		// Volume drag acts on the wet water columns with rho/tau coefficients; a non-positive time-constant disables its term.
		auto const bodies = integrator.Bodies().get();
		auto const& config = m_config;
		auto const cb = CBufWater{
			.m_hull_count = isize(m_active),
			.m_group_count = m_group_count,
			.m_dispatch_width = m_dispatch_width,
			.m_time_s = config.m_field.LocalTime(time_s),
			.m_water_level = static_cast<float>(config.m_field.Level()),
			.m_fluid_density = config.m_density,
			.m_linear_drag_coefficient = config.m_linear_drag_time_constant_s > 0.0f ? config.m_density / config.m_linear_drag_time_constant_s : 0.0f,
			.m_angular_drag_coefficient = config.m_angular_drag_time_constant_s > 0.0f ? config.m_density / config.m_angular_drag_time_constant_s : 0.0f,
			.m_quadratic_drag_coefficient = config.m_quadratic_drag_coefficient,
			.m_tangential_drag_coefficient = config.m_tangential_drag_coefficient,
			.m_added_mass_coefficient = config.m_added_mass_coefficient,
			.m_radiation_damping = config.m_radiation_damping,
			.m_time_step_s = dt,
			.m_enable_diagnostics = config.m_enable_diagnostics ? 1 : 0,
			.m_wave_resistance = config.m_wave_resistance,
			.m_air_density = config.m_air.m_density,
			.m_gravity = config.m_gravity,
			.m_axis = axis,
			.m_mask_reach = m_mask_reach,
			.m_wind_count = m_wind_count,
			.m_nx = m_wind.m_nx, .m_ny = m_wind.m_ny, .m_nz = m_wind.m_nz,
			.m_sample_wind = m_sample_wind,
			.m_origin_x = m_wind.m_origin_x, .m_origin_y = m_wind.m_origin_y, .m_cell_size = m_wind.m_cell_size,
			.m_wake_begin = m_wake_begin,
			.m_wake_speed = m_wake_speed,
		};

		// Only the first substep reads the climate. Subsequent substeps update drag against the current body velocity.
		auto& cmd_list = job.m_cmd_list;
		if (m_wind_count)
		{
			// The producer publishes a completed shader-readable snapshot before the step.
			cmd_list.SetPipelineState(m_wind_step.m_pso.get());
			cmd_list.SetComputeRootSignature(m_wind_step.m_sig.get());
			cmd_list.AddComputeRoot32BitConstants(cb);
			cmd_list.AddComputeRootUnorderedAccessView(bodies);
			cmd_list.AddComputeRootShaderResourceView(m_wind.m_resource);
			cmd_list.AddComputeRootShaderResourceView(m_wind_indices);
			cmd_list.AddComputeRootUnorderedAccessView(m_body_wind.get());
			cmd_list.Dispatch((m_wind_count + 63) / 64, 1, 1);
			job.m_barriers.UAV(bodies);
			job.m_barriers.UAV(m_body_wind.get()).Commit();
			m_sample_wind = false;

			// The wake flags accumulate over the frame, so only the final substep reads them back.
			if (final_substep && !m_wake_keys.empty())
			{
				m_wake_readback = job.m_readback.Alloc<v4>(isize(m_wake_keys));
				job.m_barriers.Transition(m_body_wind.get(), D3D12_RESOURCE_STATE_COPY_SOURCE).Commit();
				cmd_list.CopyBufferRegion(m_wake_readback, m_body_wind.get(), sizeof(v4) * m_wake_begin);
				job.m_barriers.Transition(m_body_wind.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS).Commit();
			}
		}
		if (m_active.empty())
			return;

		// Bracket this substep's water work with timestamps so other GPU stages are not counted.
		if (m_query_count + 2 > m_query_capacity)
			throw std::runtime_error("Water timestamp capacity exceeded");

		cmd_list.get()->EndQuery(m_queries.get(), D3D12_QUERY_TYPE_TIMESTAMP, m_query_count++);

		// Borrow the collision endpoint streams before integration overwrites them. No pose leaves the GPU.
		auto positions = integrator.AABBSortAxis();
		auto indices = integrator.AABBBodyIndices();
		auto const count = isize(m_mask_keys);
		if (count > 1)
		{
			// A single owner needs no ordering. Each registered rigid body has at most one entry.
			job.m_barriers.Transition(positions.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(indices.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Commit();
			cmd_list.SetPipelineState(m_project_step.m_pso.get());
			cmd_list.SetComputeRootSignature(m_project_step.m_sig.get());
			cmd_list.AddComputeRoot32BitConstants(cb);
			cmd_list.AddComputeRootUnorderedAccessView(bodies);
			cmd_list.AddComputeRootShaderResourceView(m_body_masks.m_res.get());
			cmd_list.AddComputeRootUnorderedAccessView(positions);
			cmd_list.AddComputeRootUnorderedAccessView(indices);
			cmd_list.Dispatch(std::min((count + 63) / 64, 65535), 1, 1);
			job.m_barriers.UAV(positions.get());
			job.m_barriers.UAV(indices.get()).Commit();
			broadphase.SortProjections(job, count, positions, indices);
			job.m_barriers.Transition(positions.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Transition(indices.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		}

		// Water can be the first reader of the shared collision shapes on this command list. Record the transition before binding them.
		job.m_barriers.Transition(shapes, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE).Commit();

		// Evaluate the surface samples into one partial record per thread group. The groups are tiled into a 2D grid because one
		// dispatch dimension is limited to 65535 groups.
		cmd_list.SetPipelineState(m_surface_step.m_pso.get());
		cmd_list.SetComputeRootSignature(m_surface_step.m_sig.get());
		cmd_list.AddComputeRoot32BitConstants(cb);
		cmd_list.AddComputeRootUnorderedAccessView(bodies);
		cmd_list.AddComputeRootShaderResourceView(m_elements_addr);
		cmd_list.AddComputeRootShaderResourceView(shapes);
		cmd_list.AddComputeRootShaderResourceView(m_visible.m_res.get());
		cmd_list.AddComputeRootShaderResourceView(m_headers_addr);
		cmd_list.AddComputeRootShaderResourceView(m_patches.m_res.get());
		cmd_list.AddComputeRootShaderResourceView(m_records.m_res.get());
		cmd_list.AddComputeRootShaderResourceView(m_group_hulls_addr);
		cmd_list.AddComputeRootShaderResourceView(m_exclusions_static_addr);
		cmd_list.AddComputeRootShaderResourceView(m_exclusions_dynamic_addr);
		cmd_list.AddComputeRootShaderResourceView(m_body_masks.m_res.get());
		cmd_list.AddComputeRootShaderResourceView(count > 1 ? positions.get() : m_body_masks.m_res.get());
		cmd_list.AddComputeRootShaderResourceView(count > 1 ? indices.get() : m_body_masks.m_res.get());
		cmd_list.AddComputeRootUnorderedAccessView(m_wind_count ? m_body_wind.get() : m_r_diagnostics.get());
		cmd_list.AddComputeRootUnorderedAccessView(m_r_partials.get());
		cmd_list.Dispatch(m_dispatch_width, (m_group_count + m_dispatch_width - 1) / m_dispatch_width, 1);
		job.m_barriers.UAV(m_r_partials.get()).Commit();

		// Reduce the partials into each body's force accumulators. The diagnostics buffer stays bound even when unused, so there is one root layout.
		cmd_list.SetPipelineState(m_reduce_step.m_pso.get());
		cmd_list.SetComputeRootSignature(m_reduce_step.m_sig.get());
		cmd_list.AddComputeRoot32BitConstants(cb);
		cmd_list.AddComputeRootUnorderedAccessView(bodies);
		cmd_list.AddComputeRootShaderResourceView(m_headers_addr);
		cmd_list.AddComputeRootUnorderedAccessView(m_r_partials.get());
		cmd_list.AddComputeRootUnorderedAccessView(m_r_diagnostics.get());
		cmd_list.Dispatch(cb.m_hull_count, 1, 1);
		job.m_barriers.UAV(bodies);
		if (config.m_enable_diagnostics)
			job.m_barriers.UAV(m_r_diagnostics.get());

		job.m_barriers.Commit();
		cmd_list.get()->EndQuery(m_queries.get(), D3D12_QUERY_TYPE_TIMESTAMP, m_query_count++);

		// The final substep copies the frame's timestamps out for CompleteStep.
		if (final_substep)
			cmd_list.get()->ResolveQueryData(m_queries.get(), D3D12_QUERY_TYPE_TIMESTAMP, 0, m_query_count, m_query_readback.get(), 0);

		// Only the final substep's diagnostics are observable after the frame, so only it is read back.
		if (config.m_enable_diagnostics && final_substep)
		{
			m_pending_readback = job.m_readback.Alloc<GpuWaterDiagnostic>(cb.m_hull_count);
			job.m_barriers.Transition(m_r_diagnostics.get(), D3D12_RESOURCE_STATE_COPY_SOURCE).Commit();
			cmd_list.CopyBufferRegion(m_pending_readback, m_r_diagnostics.get(), 0);
			job.m_barriers.Transition(m_r_diagnostics.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS).Commit();

			m_pending_keys.clear();
			for (auto const& active : m_active)
				m_pending_keys.push_back(active.m_key);
		}
	}

	// Publish the diagnostics of the completed step.
	void GpuWater::CompleteStep()
	{
		// Sum the paired substep intervals, so GPU work between the water dispatches is not counted. Dry frames record no queries.
		m_gpu_ms = 0;
		if (m_query_count != 0)
		{
			void* mapped = nullptr;
			auto range = D3D12_RANGE{0, sizeof(uint64_t) * m_query_count};
			Check(m_query_readback->Map(0, &range, &mapped));
			auto const* ticks = static_cast<uint64_t const*>(mapped);
			auto elapsed = uint64_t{};
			for (int i = 0; i + 1 < m_query_count; i += 2)
				elapsed += ticks[i + 1] - ticks[i];

			auto written = D3D12_RANGE{};
			m_query_readback->Unmap(0, &written);
			m_gpu_ms = 1000.0 * static_cast<double>(elapsed) / m_frequency;
		}

		// Publish the sleeping articulations that the wind should wake. Several links of one tree can be flagged.
		m_wind_wakes.clear();
		if (m_wake_readback.m_res != nullptr)
		{
			auto const flags = std::span{ m_wake_readback.ptr<v4>(), m_wake_keys.size() };
			for (size_t i = 0; i != m_wake_keys.size(); ++i)
			{
				auto const* owner = static_cast<Articulation const*>(m_wake_keys[i].m_owner);
				if (flags[i].w != 0 && std::ranges::find(m_wind_wakes, owner) == m_wind_wakes.end())
					m_wind_wakes.push_back(owner);
			}
		}
		m_wake_keys.clear();
		m_wake_readback = {};

		// Hulls that were not evaluated in this step have no diagnostics.
		m_diagnostics.clear();
		if (m_pending_keys.empty())
			return;

		auto const diagnostics = std::span{ m_pending_readback.ptr<GpuWaterDiagnostic>(), m_pending_keys.size() };
		for (size_t i = 0; i != m_pending_keys.size(); ++i)
		{
			auto const& diag = diagnostics[i];
			if (diag.m_valid == 0)
				continue;

			m_diagnostics[m_pending_keys[i]] = WaterDiagnostics{
				.m_volume_m3 = diag.m_volume_m3,
				.m_force_ws = diag.m_force_ws,
				.m_centre_buoyancy_ws = diag.m_centre_buoyancy_ws,
				.m_torque_ws = diag.m_torque_ws,
			};
		}
		m_pending_keys.clear();
		m_pending_readback = {};
	}

	// Return the published diagnostics of a hull.
	WaterDiagnostics const* GpuWater::Diagnostics(HullKey key) const
	{
		auto iter = m_diagnostics.find(key);
		return iter != m_diagnostics.end() ? &iter->second : nullptr;
	}

	// Wake sleeping objects that the moving surface may reach.
	void GpuWater::WakeInSurfaceBand(std::span<RigidBody* const> bodies, std::span<Articulation* const> articulations)
	{
		// A flat surface at a fixed level never moves, so resting objects keep their sleep state.
		auto const& field = m_config.m_field;
		auto const level = field.Level();
		auto const swept_below = level - m_level_sweep_lo;
		auto const swept_above = m_level_sweep_hi - level;
		if (field.IsFlat() && swept_below == 0.0 && swept_above == 0.0)
			return;

		// The sweep is consumed once nonempty input has been tested against it, as for other environment changes.
		if (!bodies.empty() || !articulations.empty())
		{
			m_level_sweep_lo = level;
			m_level_sweep_hi = level;
		}

		// True when the vertical extent of 'bbox' overlaps the heights the surface can reach over its footprint, widened by the still-water
		// levels passed through. A sleeper wholly below or wholly above that band keeps the same wet volume, so it need not wake.
		auto in_band = [&field, swept_below, swept_above](BBox const& bbox)
		{
			auto const lo = terrain::v2d{bbox.m_centre.x - bbox.m_radius.x, bbox.m_centre.y - bbox.m_radius.y};
			auto const hi = terrain::v2d{bbox.m_centre.x + bbox.m_radius.x, bbox.m_centre.y + bbox.m_radius.y};
			auto const bottom = static_cast<double>(bbox.m_centre.z - bbox.m_radius.z);
			auto const top = static_cast<double>(bbox.m_centre.z + bbox.m_radius.z);
			return bottom < field.MaxHeight(lo, hi) + swept_above && top > field.MinHeight(lo, hi) - swept_below;
		};

		// Only sleeping dynamic bodies need testing; awake bodies are handled by hull selection. Bodies that ignore water are never woken by it.
		for (auto body : bodies)
		{
			if (!body->Sleeping() || body->InvMass() == 0.0f || !body->HasShape() || body->IgnoreWater())
				continue;
			if (in_band(body->BBoxWS()))
				body->Wake();
		}

		// A sleeping articulation wakes when any of its shaped links is in the band.
		for (auto articulation : articulations)
		{
			if (!articulation->Sleeping())
				continue;

			for (int i = 0, iend = articulation->LinkCount(); i != iend; ++i)
			{
				auto const link = articulation->LinkAt(i);
				auto const& desc = articulation->LinkDescription(link);
				if (desc.m_shape == nullptr)
					continue;

				auto const o2w = articulation->LinkToWorld(link) * desc.m_shape_to_link;
				if (!in_band(o2w * (desc.m_shape->m_s2r * desc.m_shape->m_bbox)))
					continue;

				articulation->Wake();
				break;
			}
		}
	}

	// Make the water hull of a rigid body.
	bool GpuWater::MakeHull(RigidBody const& body, int step_index, Hull& hull, bool wind)
	{
		// Static bodies do not move, sleeping bodies are woken by WakeInSurfaceBand when the water can reach them, and some bodies ignore water.
		if (body.InvMass() == 0.0f || !body.HasShape() || (!wind && (body.Sleeping() || body.IgnoreWater())))
			return false;

		// The centre of mass moves at the linear momentum over the mass, which avoids forming the world-space inverse inertia.
		hull = Hull{
			.m_shape = &body.Shape(),
			.m_shape_scale = body.ShapeScale(),
			.m_bbox_ws = body.BBoxWS(),
			.m_com_ws = body.CentreOfMassPositionWS(),
			.m_speed = Length(body.MomentumWS().lin) * body.InvMass(),
			.m_fall_acceleration = Length(body.GravityWS().w0()),
			.m_step_index = step_index,
			.m_key = HullKey{ &body, -1 },
			.m_ignore_water = body.IgnoreWater(),
			.m_sleeping = body.Sleeping(),
		};
		return true;
	}

	// Make the water hull of an articulation link.
	bool GpuWater::MakeHull(Articulation const& articulation, LinkHandle link, int step_index, Hull& hull)
	{
		// Links without a collision shape displace no water.
		auto const& desc = articulation.LinkDescription(link);
		if (desc.m_shape == nullptr)
			return false;

		// The link velocity is in the link frame; the speed of the centre of mass does not depend on the frame it is measured in.
		auto const l2w = articulation.LinkToWorld(link);
		auto const o2w = l2w * desc.m_shape_to_link;
		auto const com_ls = desc.m_inertia.CoM();
		auto const velocity = articulation.LinkVelocity(link);
		hull = Hull{
			.m_shape = desc.m_shape,
			.m_shape_scale = 1.0f,
			.m_bbox_ws = o2w * (desc.m_shape->m_s2r * desc.m_shape->m_bbox),
			.m_com_ws = l2w * com_ls.w1(),
			.m_speed = Length(velocity.lin + Cross(velocity.ang, com_ls.w0())),
			.m_fall_acceleration = Length(articulation.GravityWS(link).w0()),
			.m_step_index = step_index,
			.m_key = HullKey{ &articulation, static_cast<int>(link.m_index) },
			.m_sleeping = articulation.Sleeping(),
		};
		return true;
	}

	// Conservatively test whether the hull can reach the surface of 'field' before the frame ends.
	bool GpuWater::MayBeWet(Hull const& hull, terrain::water::WaterField const& field, float elapsed_s)
	{
		// Rotation about the centre of mass cannot move any point further than this sphere, whatever the frame's spin.
		auto const reach = Length(hull.m_bbox_ws.m_centre - hull.m_com_ws) + Length(hull.m_bbox_ws.m_radius.w0());

		// Allow for the current velocity plus twice the body's own gravity displacement over the frame, to cover other bounded forces.
		auto const drop = hull.m_speed * elapsed_s + hull.m_fall_acceleration * elapsed_s * elapsed_s;

		// The highest surface over the area the hull can cover this frame. Bodies clear of that surface need no water samples.
		auto const range = static_cast<double>(reach + drop);
		auto const lo = terrain::v2d{hull.m_com_ws.x - range, hull.m_com_ws.y - range};
		auto const hi = terrain::v2d{hull.m_com_ws.x + range, hull.m_com_ws.y + range};
		return static_cast<double>(hull.m_com_ws.z) - range < field.MaxHeight(lo, hi);
	}

	// Build the data and geometry of one shape, independently of the resident arrays.
	GpuWater::PreparedShape GpuWater::PrepareShape(PlanKey key, surface::SamplePolicy const& policy)
	{
		// The physical hull size selects the lattice. Points and areas remain in the prototype's units until the GPU emits them.
		auto prepared = PreparedShape{};
		auto const& [prototype, scale] = key;
		prepared.m_plans = buoyancy::BuildHullSurfacePlans(*prototype, policy, scale);
		if (prepared.m_plans.empty())
			throw std::runtime_error("Water hull contains no primitives");

		// Build the cull-classified surface plans in the same primitive order as the flattened descriptors. The largest cell of each primitive
		// bounds how far above the water a wet sample can be.
		auto& data = prepared.m_data;
		prepared.m_half_cell_heights.assign(prepared.m_plans.size(), 0.0f);
		for (size_t k = 0; k != prepared.m_plans.size(); ++k)
		{
			// Sum the samples and patches, keeping the total sample count representable.
			auto const& plan = prepared.m_plans[k].m_plan;
			if (plan.m_count > surface::MaxSampleCount - static_cast<uint32_t>(data.m_total_surface_samples))
				throw std::runtime_error("Water hull exceeds the representable surface sample count");

			for (auto const& patch : plan.m_patches)
				prepared.m_half_cell_heights[k] = std::max(prepared.m_half_cell_heights[k], 0.5f * std::sqrt(surface::MaxSampleArea(patch)));

			data.m_total_surface_samples += static_cast<int>(plan.m_count);
			prepared.m_patch_count += plan.m_patches.size();
		}

		// Dry-cull slack and cell heights are shared prototype lengths, converted to metres for each hull.
		data.m_eps = buoyancy::HullInsideSlack(*prototype, scale);
		data.m_max_half_cell_height = std::ranges::max(prepared.m_half_cell_heights);
		return prepared;
	}

	// Keep the sampling lattices of the potentially wet hulls, reusing equal grids across scales where possible.
	void GpuWater::CacheShapes(std::span<Hull const* const> hulls)
	{
		// Mark resident variants in place. Only cache misses need a separate first-use list.
		for (auto& entry : m_shapes)
			entry.second.m_live = false;

		// Keep new plans separate until all parallel preparation succeeds.
		auto missing = std::vector<PlanKey>{};
		auto queued = std::optional<std::set<PlanKey>>{};
		auto retained = size_t{};
		for (auto hull : hulls)
		{
			// Each uncached shape is prepared once, however many hulls use it.
			auto const key = PlanKey{hull->m_shape, hull->m_shape_scale};
			auto iter = m_shapes.find(key);
			if (iter != m_shapes.end())
			{
				// Many bodies can share a single sampling variant.
				if (!std::exchange(iter->second.m_live, true))
					++retained;

				continue;
			}
			if (!queued)
				queued.emplace();

			// Append each new lattice once, preserving hull order.
			if (queued->insert(key).second)
				missing.push_back(key);
		}
		if (missing.empty() && retained == m_shapes.size())
			return;

		// Each shape's data depends only on the shape and the sampling policy, so preparing them in parallel gives the same data as preparing them in turn.
		auto const& policy = m_config.m_surface;
		auto prepared = ParallelMap(std::span<PlanKey const>(missing), [&policy](PlanKey key)
		{
			// Prepare one shape from its own inputs only.
			return PrepareShape(key, policy);
		});

		// Append new lattices in first-use order. Shape geometry comes from the collision buffer, so only sampling records need rebasing.
		for (size_t i = 0; i != missing.size(); ++i)
		{
			// Keep the patch offsets addressable before appending anything for this shape.
			auto& shape = prepared[i];
			auto const& key = missing[i];
			auto& data = shape.m_data;
			data.m_live = true;
			data.m_prim_count = isize(shape.m_plans);

			// Nearby scales often quantise to the same grid. Reuse an adjacent variant's records only when every patch and mask matches exactly:
			// two compounds can have the same visible sample count yet hide different samples.
			auto matches = [&](auto iter)
			{
				// Different prototypes need not have the same primitive frames or grids.
				if (iter == m_shapes.end() || iter->first.first != key.first || iter->second.m_total_surface_samples != data.m_total_surface_samples)
					return false;

				auto first_sample = 0;
				for (int k = 0; k != data.m_prim_count; ++k)
				{
					// Matching subdivision descriptors fix the prototype positions and area weights of all samples.
					auto const& record = m_records.m_cpu[iter->second.m_prim_base + k];
					auto const& plan = shape.m_plans[k];
					if (record.m_sample_end - first_sample != static_cast<int>(plan.m_plan.m_count) || record.m_patch_count != isize(plan.m_plan.m_patches))
						return false;
					if (record.m_patch_count != 0 && memcmp(m_patches.m_cpu.data() + record.m_patch_begin, plan.m_plan.m_patches.data(), sizeof(surface::SurfacePatch) * record.m_patch_count) != 0)
						return false;
					if (!plan.m_visible.empty() && memcmp(m_visible.m_cpu.data() + record.m_visible_base, plan.m_visible.data(), sizeof(uint32_t) * plan.m_visible.size()) != 0)
						return false;

					first_sample = record.m_sample_end;
				}
				data.m_prim_base = iter->second.m_prim_base;
				return true;
			};
			auto next = m_shapes.lower_bound(key);
			if (matches(next) || (next != m_shapes.begin() && matches(std::prev(next))))
			{
				// The host-side physical slack can still differ; share the lattice, not the variant's dry-cull values.
				m_shapes.emplace_hint(next, key, data);
				continue;
			}

			// The first variant with this lattice owns a new block.
			if (m_patches.m_cpu.size() + shape.m_patch_count > static_cast<size_t>(std::numeric_limits<int>::max()) / sizeof(surface::SurfacePatch))
				throw std::runtime_error("Water surface patches exceed the addressable buffer size");

			data.m_prim_base = isize(m_records.m_cpu);
			auto sample_end = 0;
			for (int k = 0; k != data.m_prim_count; ++k)
			{
				// Append one primitive with its plan, rebasing its offsets into the shared arrays.
				auto const& plan = shape.m_plans[k].m_plan;
				sample_end += static_cast<int>(plan.m_count);
				m_records.m_cpu.push_back(PrimRecord{
					.m_sample_end = sample_end,
					.m_patch_begin = isize(m_patches.m_cpu),
					.m_patch_count = isize(plan.m_patches),
					.m_half_cell_height = shape.m_half_cell_heights[k],
					.m_visible_base = isize(m_visible.m_cpu),
				});
				m_patches.m_cpu.insert(m_patches.m_cpu.end(), plan.m_patches.begin(), plan.m_patches.end());
				m_visible.m_cpu.insert(m_visible.m_cpu.end(), shape.m_plans[k].m_visible.begin(), shape.m_plans[k].m_visible.end());
			}
			m_shapes.emplace_hint(next, key, data);
		}

		// New hulls may reuse a retiring hull's lattice. Remove stale references only after resolving replacements, then compact the three streams once.
		if (m_shapes.size() != retained + missing.size() && std::erase_if(m_shapes, [](auto const& entry)
			{
				// Only this frame's selected variants retain geometry.
				return !entry.second.m_live;
			}) != 0)
			CompactPlans();
	}

	// Upload the newly appended entries of a resident array.
	template <typename T>
	void GpuWater::SyncResident(GpuJob& job, ResidentArray<T>& arr, std::string_view name)
	{
		// A replaced buffer is empty, so everything is uploaded into it. Capacity doubles so that a stream of new shapes costs amortised
		// linear uploads. An empty array still gets one entry because the shader binding needs a valid address.
		auto const count = isize(arr.m_cpu);
		if (arr.m_res == nullptr || count > arr.m_capacity)
		{
			arr.m_capacity = std::max({ count, 2 * arr.m_capacity, 1 });
			arr.m_res = m_gpu.CreateResource(ResDesc::Buf<T>(arr.m_capacity, {}), job, name);
			arr.m_uploaded = 0;
		}
		if (arr.m_uploaded == count)
			return;

		// Copy only the tail. Earlier entries are unchanged, so work already recorded that reads them is unaffected. Entries changed in place
		// lower 'm_uploaded', which only happens between steps.
		auto const added = count - arr.m_uploaded;
		auto upload = job.m_upload.Alloc<T>(added);
		memcpy(upload.template ptr<T>(), arr.m_cpu.data() + arr.m_uploaded, added * sizeof(T));
		job.m_barriers.Transition(arr.m_res.get(), D3D12_RESOURCE_STATE_COPY_DEST).Commit();
		job.m_cmd_list.CopyBufferRegion(arr.m_res.get(), static_cast<UINT64>(arr.m_uploaded) * sizeof(T), upload);
		job.m_barriers.Transition(arr.m_res.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE).Commit();
		arr.m_uploaded = count;
	}

	// Grow the output buffers as needed.
	void GpuWater::EnsureGpuCapacity(GpuJob& job, int partial_capacity, int diagnostic_capacity)
	{
		// Buffers only grow, so steady-state frames allocate nothing.
		if (partial_capacity > m_partial_capacity)
		{
			m_r_partials = CreateUavBuffer<GpuWaterPartial>(m_gpu, partial_capacity, "Physics.Water.Partials");
			m_partial_capacity = partial_capacity;
		}
		if (diagnostic_capacity > m_diagnostic_capacity)
		{
			m_r_diagnostics = CreateUavBuffer<GpuWaterDiagnostic>(m_gpu, diagnostic_capacity, "Physics.Water.Diagnostics");
			m_diagnostic_capacity = diagnostic_capacity;
		}

		// The unused diagnostics buffer is never accessed, so it only needs a transition when diagnostics are enabled.
		job.m_barriers.Transition(m_r_partials.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		if (m_config.m_enable_diagnostics)
			job.m_barriers.Transition(m_r_diagnostics.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);

		job.m_barriers.Commit();
	}
}
