//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#include "pr/physics/integrator/engine.h"
#include "pr/physics/integrator/integrator.h"
#include "pr/physics/integrator/impulse.h"
#include "pr/physics/rigid_body/rigid_body.h"
#include "pr/physics/collision/contact.h"
#include "pr/physics/shape/inertia.h"
#include "src/articulation/articulation_gpu_data.h"
#include "src/articulation/articulation_internal.h"
#include "src/compute/articulation_link_proxies_gpu.h"
#include "src/compute/articulation_midpoint_gpu.h"
#include "src/compute/physics_types.h"
#include "src/compute/integrate_gpu.h"
#include "src/compute/sleep_gpu.h"
#include "src/compute/sweep_gpu.h"
#include "src/compute/collide_gpu.h"
#include "src/compute/resolve_gpu.h"
#include "src/compute/constraint_solver_gpu.h"
#include "src/compute/coupled_constraint_solver_gpu.h"
#include "src/compute/coupled_contact_gpu.h"
#include "src/compute/frame_output_gpu.h"
#include "src/constraint/constraint_gpu.h"
#include "src/compute/selective_gpu.h"
#include "src/integrator/engine_buffer_cache.h"
#include "src/collision/shape_cache.h"
#include "src/surface/gpu_world_contacts.h"
#include "src/buoyancy/gpu_water.h"
#include "src/materials/material_map.h"
#include "src/diagnostics/physics_log.h"
#include "src/diagnostics/dbg_physics.h"
#include "src/utility/gpu.h"

namespace pr::physics
{
	namespace
	{
		using Clock = std::chrono::steady_clock;

		// Contact density gates individual passes, not the scene's ability to need a refresh later.
		int SelectiveCapacity(EngineConfig const& config, int body_count)
		{
			// Only rigid bodies contribute to selective work.
			if (config.selective_refresh_passes <= 0 || body_count == 0 || (config.selective_refresh_body_limit > 0 && body_count > config.selective_refresh_body_limit))
				return 0;

			// Each compact pair has one contact slot.
			return Clamp(config.selective_refresh_max_pairs, 1, config.max_collision_pairs);
		}

		// Choose the contact colour-sweep form for an expected contact count. Both forms give the same results; see EngineConfig::fused_colour_sweep_limit.
		EColourSweep ColourSweepFor(EngineConfig const& config, int expected_contacts)
		{
			// Fused sweeps run in one thread group, so they are used only when the expected work is small.
			return config.fused_colour_sweep_limit > 0 && expected_contacts <= config.fused_colour_sweep_limit
				? EColourSweep::Fused
				: EColourSweep::PerColour;
		}

		double ElapsedMs(Clock::time_point beg, Clock::time_point end)
		{
			return std::chrono::duration<double, std::milli>(end - beg).count();
		}
		// Keep the normal build policy, but allow explicit tracing to collect the same stages in a non-profiling build.
		bool ProfileEnabled()
		{
			// The destination is fixed for the life of this module.
			static bool const enabled = PR_PHYSICS_PROFILE != 0 || StepTrace::Output() != nullptr;
			return enabled;
		}
		// Measure a host stage only when the build or caller has requested profiling.
		template <auto Field> struct StepProfileScope
		{
			Engine::StepProfile& m_profile;
			Clock::time_point m_beg;

			// Start a new interval for one profile field.
			explicit StepProfileScope(Engine::StepProfile& profile)
				: m_profile(profile)
				, m_beg(ProfileEnabled() ? Clock::now() : Clock::time_point{})
			{
			}
			// Accumulate intervals from all substeps.
			~StepProfileScope()
			{
				// A disabled scope never reads the clock.
				if (ProfileEnabled())
					m_profile.*Field += ElapsedMs(m_beg, Clock::now());
			}
		};
		template <auto Field> auto ProfileScope(Engine::StepProfile& profile)
		{
			// Use one accumulator for repeated substeps.
			return StepProfileScope<Field>(profile);
		}
		GpuJob::RunHandle SubmitGpuJob(GpuJob& job, Engine::StepProfile& profile)
		{
			++profile.m_submission_count;
			if (ProfileEnabled())
			{
				auto run_profile = GpuJob::RunProfile{};
				auto run = job.Submit(&run_profile);
				profile.m_gpu_prepare_ms += run_profile.m_prepare_ms;
				profile.m_gpu_execute_ms += run_profile.m_execute_ms;
				return run;
			}
			else
			{
				return job.Submit();
			}
		}
		// Submit a recorded prefix while retaining its cost in the complete step's phase totals.
		void FlushGpuJob(GpuJob& job, Engine::StepProfile& profile)
		{
			++profile.m_flush_count;
			if (ProfileEnabled())
			{
				auto run_profile = GpuJob::RunProfile{};
				job.Flush(&run_profile);
				profile.m_gpu_prepare_ms += run_profile.m_prepare_ms;
				profile.m_gpu_execute_ms += run_profile.m_execute_ms;
				profile.m_gpu_reset_ms += run_profile.m_reset_ms;
			}
			else
			{
				job.Flush();
			}
		}
		void CompleteGpuJob(GpuJob& job, GpuJob::RunHandle& run, Engine::StepProfile& profile)
		{
			// The host wait for the GPU is timed in every build, so callers can separate GPU-bound step time from CPU work.
			++profile.m_wait_count;
			auto run_profile = GpuJob::RunProfile{};
			job.Complete(run, &run_profile);
			profile.m_gpu_wait_ms += run_profile.m_wait_ms;
			if (ProfileEnabled())
			{
				// The remaining job phases are collected only while profiling.
				profile.m_gpu_reset_ms += run_profile.m_reset_ms;
				profile.m_gpu_run_ms =
					profile.m_gpu_prepare_ms +
					profile.m_gpu_execute_ms +
					profile.m_gpu_wait_ms +
					profile.m_gpu_reset_ms;
			}
		}
		void RunGpuJob(GpuJob& job, Engine::StepProfile& profile)
		{
			auto run = SubmitGpuJob(job, profile);
			CompleteGpuJob(job, run, profile);
		}
		void CheckCollisionCapacity(Engine::CollisionStats const& stats)
		{
			if (stats.PairLimitReached())
			{
				throw std::runtime_error(std::format(
					"GPU collision pair buffer capacity reached: {} potential pairs generated for {} slots. Increase EngineConfig::max_collision_pairs.",
					stats.m_pair_count,
					stats.m_max_pairs));
			}
			if (stats.ContactLimitReached())
			{
				throw std::runtime_error(std::format(
					"GPU collision contact buffer capacity reached: {} contacts generated for {} slots. Increase EngineConfig::max_collision_pairs.",
					stats.m_contact_count,
					stats.m_max_contacts));
			}
		}

		// Return a stable diagnostic label for every known sticky midpoint failure state.
		char const* ArticulationIntegrationStatusName(int status)
		{
			switch (status)
			{
				case GpuArticulationIntegrationStatus_Success:
				{
					return "success";
				}
				case GpuArticulationIntegrationStatus_Singular:
				{
					return "singular";
				}
				case GpuArticulationIntegrationStatus_NonFinite:
				{
					return "non-finite";
				}
				case GpuArticulationIntegrationStatus_NonConverged:
				{
					return "non-converged";
				}
				default:
				{
					return "unknown";
				}
			}
		}

		// Return whether a compact non-negative range is contained by its gathered scalar stream.
		bool ArticulationOutputRangeValid(int offset, int count, size_t size)
		{
			return offset >= 0 && count >= 0 && static_cast<uint64_t>(offset) + static_cast<uint64_t>(count) <= size;
		}
	}

	// Create a recorder only for a DLL engine whose caller requested a trace.
	StepTrace* StepTrace::Get(Engine& engine)
	{
		// Check once per batch, never once per body.
		if (!Output())
			return nullptr;

		// The cache and queue share the engine's lifetime, even when restoring a checkpoint replaces the whole engine.
		auto& trace = engine.m_cache->m_trace;
		if (!trace)
			trace.reset(new (std::nothrow) StepTrace());

		// Aggregate all batches up to the next completion.
		return trace.get();
	}

	// Read only after completion. Raw list boundaries retain gaps between prefix submissions, unlike a single duration for the whole step.
	void StepTrace::AppendDevice(std::string& line, Engine& engine)
	{
		// Empty or entirely sleeping steps submit no lists. Never reuse the preceding frame's values.
		if (!m_count)
			return;

		// Release the mapped allocation before the next frame, even if formatting fails.
		auto readback = std::move(m_readback);
		auto ticks = readback.span<uint64_t>(0, std::exchange(m_count, 0u));
		auto queue = engine.m_gpu->m_job.m_queue.get();
		uint64_t gpu = 0, cpu = 0;
		auto calibrated = SUCCEEDED(queue->GetClockCalibration(&gpu, &cpu));
		line += std::format(" queue={} gpu_hz={} calibrated={} gpu_origin={} qpc_origin={}", static_cast<void*>(queue), m_frequency, calibrated, gpu, cpu);

		// The collision lane is fixed for a step. The last list also contains the frame-output readback.
		auto substeps = engine.LastStepProfile().m_substep_count;
		auto index = size_t{};
		auto broad = uint64_t{}, collide = uint64_t{}, solve = uint64_t{}, lists = uint64_t{};
		for (int i = 0; i != substeps; ++i)
		{
			// Subtract adjacent boundaries on the device clock only. Do not charge inter-list scheduling gaps to any stage.
			auto start = ticks[index++];
			if (m_collisions)
			{
				// The main solve excludes selective refresh, which may itself repeat collision and resolution.
				broad += ticks[index + 1] - ticks[index];
				collide += ticks[index + 2] - ticks[index + 1];
				solve += ticks[index + 3] - ticks[index + 2];
				index += 4;
			}
			if (i + 1 == substeps)
				++index;

			// List times are inclusive of all device work between the stamps, not shader self time.
			auto end = ticks[index++];
			lists += end - start;
			line += std::format(" gpu_list{}={}:{}", i, start, end);
		}

		// Keep the stage sums separate from the inclusive list total.
		assert(index == ticks.size());
		auto ms = 1000.0 / static_cast<double>(m_frequency);
		line += std::format(" gpu_lists_ms={:.6f} gpu_broadphase_ms={:.6f} gpu_collide_ms={:.6f} gpu_solve_ms={:.6f} gpu_readback_ms={:.6f}",
			static_cast<double>(lists) * ms, static_cast<double>(broad) * ms, static_cast<double>(collide) * ms, static_cast<double>(solve) * ms, static_cast<double>(ticks[index - 1] - ticks[index - 2]) * ms);
	}

	// Readback resources and flags that must survive between GPU submission and CPU unpack.
	struct GpuBuffers
	{
		GpuFrameOutputReadback rb_output;
		ReadbackAlloc rb_terrain;
		double pix_time_s = 0;
		// Opt-in PIX diagnostics share the submitted job's fence, never a separate synchronization round trip.
		std::vector<ReadbackAlloc> pix_resolve_counts;
		// Keep every substep's mask alive until the frame's final fence completes.
		std::vector<ReadbackAlloc> occupied_colours;
		bool emit_collisions = true;
		bool read_collision_events = false;

		// Release completed readback ranges without discarding the per-substep storage.
		void Clear()
		{
			// The pending step owns these allocations until its completion fence has passed.
			rb_output = {};
			rb_terrain = {};
			pix_time_s = 0;
			pix_resolve_counts.clear();
			occupied_colours.clear();
			emit_collisions = true;
			read_collision_events = false;
		}
	};

	// Destroy the owned world surfaces and their kernels where their complete types are available.
	void Deleter<GpuWorldContactPipeline>::operator()(GpuWorldContactPipeline* value) const
	{
		delete value;
	}
	void Deleter<GpuWorldContacts>::operator()(GpuWorldContacts* value) const
	{
		delete value;
	}

	// Create the world-contact kernels once; every later set of world sources reuses them.
	GpuWorldContactPipeline& Engine::WorldContactPipeline()
	{
		if (m_gpu_world_contact_pipeline == nullptr)
			m_gpu_world_contact_pipeline.reset(new GpuWorldContactPipeline(*m_gpu, m_shader_cache));

		return *m_gpu_world_contact_pipeline;
	}

	// Replace or disable the owned terrain between completed frames; validate a replacement before discarding the current source.
	void Engine::Terrain(std::optional<terrain::landscape::BaselineSurface> surface, surface::SamplePolicy const& policy)
	{
		// In-flight and closing owners must retain the resources already referenced by their GPU work.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Terrain cannot change while a step is pending or the engine is closing");

		// Keep the current source intact if replacement validation or pipeline creation fails.
		if (!surface && (!m_gpu_world_contacts || !m_gpu_world_contacts->m_surface))
			return;

		// The boundary remains independent when terrain is removed or replaced.
		auto replacement = decltype(m_gpu_world_contacts){};
		auto const boundary = m_gpu_world_contacts ? m_gpu_world_contacts->m_boundary : std::nullopt;
		if (surface || boundary)
			replacement.reset(new GpuWorldContacts(*m_gpu, WorldContactPipeline(), std::move(surface), policy, boundary));

		ReplaceWorldContacts(std::move(replacement));
	}

	// Replace the decals on the owned terrain, keeping its recipe and sample policy.
	void Engine::TerrainDecals(std::span<terrain::landscape::TerrainDecal const> decals)
	{
		// Decals decorate an existing terrain; a replacement surface goes through the ordinary terrain path so caches and wakes stay consistent.
		if (!m_gpu_world_contacts || !m_gpu_world_contacts->m_surface)
			throw std::runtime_error("Terrain decals require an engine terrain");

		Terrain(m_gpu_world_contacts->m_surface->WithDecals(decals), m_gpu_world_contacts->m_terrain_policy);
	}

	// Replace the terrain exclusion volumes on the owned terrain, keeping its recipe, decals and sample policy.
	void Engine::TerrainExclusions(std::span<geometry::ExclusionVolume const> volumes)
	{
		// Exclusions are part of the immutable surface value, so a change goes through the ordinary terrain path like decals.
		if (!m_gpu_world_contacts || !m_gpu_world_contacts->m_surface)
			throw std::runtime_error("Terrain exclusions require an engine terrain");

		Terrain(m_gpu_world_contacts->m_surface->WithExclusions(volumes), m_gpu_world_contacts->m_terrain_policy);
	}

	// Preserve the independent terrain source when changing the cylindrical boundary.
	void Engine::CylindricalBoundary(std::optional<CylindricalBoundaryConfig> boundary)
	{
		// A maintenance failure can retain resources without a normal pending-step handle.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Cylindrical boundary cannot change while a step is pending or the engine is closing");

		// Build and validate replacement resources before retiring the current world endpoint.
		if (!boundary && (!m_gpu_world_contacts || !m_gpu_world_contacts->m_boundary))
			return;

		// Terrain retains its immutable recipe and sample policy.
		auto replacement = decltype(m_gpu_world_contacts){};
		auto const surface = m_gpu_world_contacts ? m_gpu_world_contacts->m_surface : std::nullopt;
		auto const policy = m_gpu_world_contacts ? m_gpu_world_contacts->m_terrain_policy : surface::SamplePolicy{};
		if (surface || boundary)
			replacement.reset(new GpuWorldContacts(*m_gpu, WorldContactPipeline(), surface, policy, boundary));

		ReplaceWorldContacts(std::move(replacement));
	}

	// Install new world sources between completed frames, keeping caches that depend only on shapes.
	void Engine::ReplaceWorldContacts(std::unique_ptr<GpuWorldContacts, Deleter<GpuWorldContacts>> replacement)
	{
		// Retained contact impulses were solved against the previous world geometry and its static endpoint, so they must not warm start the new
		// one. Shape plans, water hull plans and joint solvers do not depend on the world sources; keeping them avoids rebuilding every body's plans.
		m_gpu_resolver->InvalidateWarmStart();
		m_gpu_selective_resolver->InvalidateWarmStart();
		if (m_gpu_coupled_contact_solver != nullptr)
			m_gpu_coupled_contact_solver->Deactivate();

		m_coupled_contacts_active = false;

		// Request a wake only when a world source is added, removed, or replaced, because resting support may have changed.
		m_world_surfaces_changed = m_world_surfaces_changed || m_gpu_world_contacts != nullptr || replacement != nullptr;
		m_gpu_world_contacts = std::move(replacement);
	}

	// Destroy the water pipeline where its complete type is available.
	void Deleter<GpuWater>::operator()(GpuWater* value) const
	{
		delete value;
	}

	// Replace or disable the water environment; validate a replacement before changing the current one.
	void Engine::Water(std::optional<WaterConfig> water)
	{
		// The existing pipeline and configuration remain owned until explicit closure succeeds.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Water cannot change while a step is pending or the engine is closing");

		// Removing absent water is not an environment change.
		if (!water && !m_water_active)
			return;

		// Wave motion and changes of still-water level are handled each step by waking bodies in the swept surface band, so only changes to
		// the body response or the depth correction need resting bodies to re-evaluate their support. This lets callers replace the waves and
		// move the level every step without waking the world.
		auto changed = water.has_value() != m_water_active;
		if (water && !changed)
		{
			auto const& current = m_gpu_water->m_config;
			changed =
				water->m_field.TerrainHeights() != current.m_field.TerrainHeights() ||
				water->m_density != current.m_density ||
				water->m_linear_drag_time_constant_s != current.m_linear_drag_time_constant_s ||
				water->m_angular_drag_time_constant_s != current.m_angular_drag_time_constant_s ||
				water->m_quadratic_drag_coefficient != current.m_quadratic_drag_coefficient ||
				water->m_tangential_drag_coefficient != current.m_tangential_drag_coefficient ||
				water->m_added_mass_coefficient != current.m_added_mass_coefficient ||
				water->m_radiation_damping != current.m_radiation_damping ||
				water->m_wave_resistance != current.m_wave_resistance ||
				water->m_surface != current.m_surface ||
				water->m_air.m_density != current.m_air.m_density;
		}

		// Keep the compiled pipeline and only replace its configuration.
		if (water)
		{
			water->Validate();
			if (m_gpu_water == nullptr)
				m_gpu_water.reset(new GpuWater(*m_gpu, std::move(*water), m_shader_cache));
			else
				m_gpu_water->Config(std::move(*water));
		}

		// Resting bodies must re-evaluate their support against the new water.
		m_water_active = water.has_value();
		m_water_surfaces_changed = m_water_surfaces_changed || changed;
	}
	WaterConfig const* Engine::Water() const
	{
		return m_water_active ? &m_gpu_water->m_config : nullptr;
	}

	// Replace the volumes of a water exclusion set, keeping it unchanged when validation fails.
	void Engine::AssignWaterExclusions(WaterExclusionState& state, std::span<geometry::ExclusionVolume const> volumes)
	{
		// Keep only the volumes that remove water. The filtered list reuses its capacity, so repeated updates do not allocate.
		state.m_filtered.clear();
		for (auto const& volume : volumes)
		{
			// Physics gives meaning only to the terrain and water bits, so any other mask is invalid.
			if (!terrain::shared::ExclusionMaskValid(volume.m_mask))
				throw std::invalid_argument("Exclusion volume mask must be a non-zero combination of the terrain and water bits");
			if ((volume.m_mask & terrain::shared::ExclusionMaskWater) != 0)
				state.m_filtered.push_back(volume);
		}

		// Validate into the staging set, then swap, so a rejected replacement leaves the current set and blob intact.
		state.m_staging.Assign(state.m_filtered);
		state.m_staging.Local({0, 0}, state.m_blob);
		std::swap(state.m_set, state.m_staging);
	}

	// Replace the static water exclusion volumes.
	void Engine::WaterExclusions(std::span<geometry::ExclusionVolume const> volumes)
	{
		// The GPU step reads the blob, so it must not change while a step is in flight.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Water exclusions cannot change while a step is pending or the engine is closing");

		// Removing absent volumes is not an environment change.
		if (volumes.empty() && m_water_exclusions_static.m_set.Empty())
			return;

		// A change of the static water can remove or restore the support of any resting body, as for a water replacement.
		AssignWaterExclusions(m_water_exclusions_static, volumes);
		m_water_surfaces_changed = true;
	}

	// Replace the dynamic water exclusion volumes.
	void Engine::DynamicWaterExclusions(std::span<geometry::ExclusionVolume const> volumes)
	{
		// The GPU step reads the blob, so it must not change while a step is in flight.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Water exclusions cannot change while a step is pending or the engine is closing");

		// Sleepers inside the old or the new volumes may change wetness, so the wake region covers both.
		auto const before = m_water_exclusions_dynamic.m_set.Bounds();
		AssignWaterExclusions(m_water_exclusions_dynamic, volumes);
		auto const after = m_water_exclusions_dynamic.m_set.Bounds();
		for (auto const& bounds : { before, after })
		{
			// Empty bounds have min > max and add nothing.
			if (bounds.m_min.x > bounds.m_max.x)
				continue;

			auto& wake = m_dynamic_water_wake;
			if (wake.m_min.x > wake.m_max.x)
			{
				wake = bounds;
				continue;
			}
			wake.m_min = {std::min(wake.m_min.x, bounds.m_min.x), std::min(wake.m_min.y, bounds.m_min.y), std::min(wake.m_min.z, bounds.m_min.z)};
			wake.m_max = {std::max(wake.m_max.x, bounds.m_max.x), std::max(wake.m_max.y, bounds.m_max.y), std::max(wake.m_max.z, bounds.m_max.z)};
		}
	}

	// Replace the geometry attached to one body without changing any world-space exclusions.
	void Engine::BodyWaterExclusions(RigidBody const& body, std::span<geometry::ExclusionVolume const> volumes)
	{
		// A pending frame still owns the current registration.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Water exclusions cannot change during a step or shutdown");

		// Build before replacing so a rejected edit leaves the previous geometry intact.
		auto state = WaterExclusionState{};
		if (!volumes.empty())
			AssignWaterExclusions(state, volumes);

		// Removing a body that had no exclusions must not disturb sleeping bodies.
		if (state.m_set.Empty())
		{
			// The body pointer must not outlive its owner.
			if (m_body_water_exclusions.erase(&body) == 0)
				return;
		}
		else
		{
			// Source point spans are borrowed only for compilation.
			m_body_water_exclusions.insert_or_assign(&body, BodyWaterMask{++m_mask_revision, std::move(state.m_set), std::move(state.m_blob), body.O2W()});
		}
		m_water_surfaces_changed = true;
	}

	// Return the static or dynamic water exclusion set.
	geometry::ExclusionSet const& Engine::WaterExclusions() const
	{
		return m_water_exclusions_static.m_set;
	}
	geometry::ExclusionSet const& Engine::DynamicWaterExclusions() const
	{
		return m_water_exclusions_dynamic.m_set;
	}

	// Return true if a point is in any water exclusion volume.
	bool Engine::WaterExcludes(terrain::v3d point) const noexcept
	{
		// CPU queries see the last published pose, including the final contact corrections.
		for (auto const& [body, state] : m_body_water_exclusions)
		{
			// The geometry is in physical metres, not unscaled prototype units.
			auto const p = body->W2O() * v4{float(point.x), float(point.y), float(point.z), 1};
			if (state.m_set.Contains({p.x, p.y, p.z}, terrain::shared::ExclusionMaskWater))
				return true;
		}

		// Each set rejects at once when it is empty or the point is outside its bounds.
		return
			m_water_exclusions_static.m_set.Contains(point, terrain::shared::ExclusionMaskWater) ||
			m_water_exclusions_dynamic.m_set.Contains(point, terrain::shared::ExclusionMaskWater);
	}

	// Return true if a point is below the water surface and outside every water exclusion volume.
	bool Engine::WaterWet(terrain::v3d point, double time_s) const
	{
		// Wetness needs a water surface; the exclusion test is cheaper than the field, so it goes second only to keep the surface the authority.
		if (!m_water_active)
			throw std::runtime_error("The engine has no water");

		return point.z < m_gpu_water->m_config.m_field.Height(terrain::v2d{point.x, point.y}, time_s) && !WaterExcludes(point);
	}

	// Wake sleepers that overlap the region where dynamic water exclusions changed.
	void Engine::WakeInDynamicWaterExclusions(std::span<RigidBody* const> bodies, std::span<Articulation* const> articulations, float elapsed_seconds)
	{
		// Grow the pending world-space wake region to include a point, padded by 'margin' on every axis.
		auto merge = [this](v4 p, double margin)
		{
			// An empty region starts at the first point.
			auto& box = m_dynamic_water_wake;
			if (box.m_min.x > box.m_max.x)
				box.m_min = box.m_max = {p.x, p.y, p.z};

			box.m_min = {std::min(box.m_min.x, p.x - margin), std::min(box.m_min.y, p.y - margin), std::min(box.m_min.z, p.z - margin)};
			box.m_max = {std::max(box.m_max.x, p.x + margin), std::max(box.m_max.y, p.y + margin), std::max(box.m_max.z, p.z + margin)};
		};

		// A moving owner can expose a sleeper at the old pose or shelter it at the new one. An owner still moving at frame start keeps moving
		// through the substeps, so its cavity can also reach sleepers ahead of it before the next frame starts.
		for (auto& [owner, mask] : m_body_water_exclusions)
		{
			// Stationary exclusions do not prevent a cargo stack from sleeping.
			auto const& pose = owner->O2W();
			auto const twist = owner->VelocityWS();
			auto const moving = LengthSq(twist.ang) != 0.0f || LengthSq(twist.lin) != 0.0f;
			if (!moving && All(pose == mask.m_previous))
				continue;

			// Predict the end-of-frame pose by holding the twist constant about the centre of mass. This is exact for kinematic owners and an
			// estimate for dynamic owners.
			auto const com = owner->CentreOfMassPositionWS();
			auto const angle = Length(twist.ang.xyz) * elapsed_seconds;
			auto const next_rot = m3x3::Rotation(twist.ang.xyz * elapsed_seconds) * pose.rot;
			auto const next = m4x4{next_rot, com + twist.lin * elapsed_seconds - next_rot * owner->CentreOfMassOS()};

			// The mask can extend beyond collision stock. Transform its own local bounds, not the body's shape bounds.
			auto const bounds = mask.m_set.Bounds();
			for (int i = 0; i != 8; ++i)
			{
				// Include all corner extrema at the previous, current and predicted poses.
				auto const corner = v4{float(i & 1 ? bounds.m_max.x : bounds.m_min.x), float(i & 2 ? bounds.m_max.y : bounds.m_min.y), float(i & 4 ? bounds.m_max.z : bounds.m_min.z), 1};
				merge(mask.m_previous * corner, 0.0);
				merge(pose * corner, 0.0);
				if (!moving)
					continue;

				// A corner turning about the centre of mass follows an arc of radius r. Up to half a turn, the arc bulges past its end points by at
				// most r(1 - cos(angle/2)). Beyond half a turn it can reach the far side of its circle, up to 2r from the current corner.
				auto const p = pose * corner;
				auto const r = double(Length((p - com).xyz));
				auto const bulge = angle <= math::constants<double>::tau_by_2 ? r * (1.0 - std::cos(0.5 * angle)) : 2.0 * r;
				merge(next * corner, bulge);
				merge(p, bulge);
			}
			mask.m_previous = pose;
		}

		// Nothing changed, or there is no input to test yet; keep the region until nonempty input observes it.
		auto const& wake = m_dynamic_water_wake;
		if (wake.m_min.x > wake.m_max.x || (bodies.empty() && articulations.empty()))
			return;

		// True when a world-space box overlaps the changed region.
		auto overlaps = [&wake](BBox const& bbox)
		{
			return
				bbox.m_centre.x + bbox.m_radius.x >= wake.m_min.x && bbox.m_centre.x - bbox.m_radius.x <= wake.m_max.x &&
				bbox.m_centre.y + bbox.m_radius.y >= wake.m_min.y && bbox.m_centre.y - bbox.m_radius.y <= wake.m_max.y &&
				bbox.m_centre.z + bbox.m_radius.z >= wake.m_min.z && bbox.m_centre.z - bbox.m_radius.z <= wake.m_max.z;
		};

		// Only sleeping dynamic shaped bodies can change their water response.
		for (auto body : bodies)
		{
			// A water-only change cannot affect a body that ignores water.
			if (!body->Sleeping() || body->InvMass() == 0.0f || !body->HasShape() || body->IgnoreWater())
				continue;

			if (overlaps(body->BBoxWS()))
				body->Wake();
		}

		// A sleeping articulation wakes when any of its shaped links overlaps the region.
		for (auto articulation : articulations)
		{
			if (!articulation->Sleeping())
				continue;

			for (int i = 0, iend = articulation->LinkCount(); i != iend; ++i)
			{
				auto const link = articulation->LinkAt(i);
				auto const& desc = articulation->LinkDescription(link);
				if (desc.m_shape == nullptr || !overlaps(articulation->LinkToWorld(link) * desc.m_shape_to_link * (desc.m_shape->m_s2r * desc.m_shape->m_bbox)))
					continue;

				articulation->Wake();
				break;
			}
		}

		// Consume the region once nonempty input has been tested against it.
		m_dynamic_water_wake = {.m_min = {1, 1, 1}, .m_max = {-1, -1, -1}};
	}

	// Return the water diagnostics of a body or articulation link from the last completed step.
	WaterDiagnostics const* Engine::WaterDiagnosticsFor(RigidBody const& body) const
	{
		return m_water_active ? m_gpu_water->Diagnostics(GpuWater::HullKey{ &body, -1 }) : nullptr;
	}
	WaterDiagnostics const* Engine::WaterDiagnosticsFor(Articulation const& articulation, LinkHandle link) const
	{
		return m_water_active ? m_gpu_water->Diagnostics(GpuWater::HullKey{ &articulation, static_cast<int>(link.m_index) }) : nullptr;
	}

	// Identify only this engine's current world endpoint, not arbitrary shapeless or static bodies.
	bool Engine::IsWorldContactBody(RigidBody const* body) const
	{
		return m_gpu_world_contacts && body == &m_gpu_world_contacts->m_endpoint;
	}

	// Keep the opaque GPU readback state allocated once with the pending-step state.
	Engine::PendingStep::PendingStep()
		: m_bodies()
		, m_articulations()
		, m_sleep_rollback()
		, m_articulation_ranges()
		, m_constraints()
		, m_constraint_topology_revision()
		, m_constraint_parameter_revision()
		, m_buffers(new GpuBuffers())
		, m_run()
		, m_substep_seconds()
		, m_elapsed_seconds()
		, m_active()
		, m_submitted()
	{
	}

	// Start tracking a begin/complete step pair using stable copies of every caller-owned object pointer.
	void Engine::PendingStep::Begin(std::span<RigidBody*> bodies, std::span<Articulation*> articulations, ConstraintSet const* constraints, float substep_seconds, float elapsed_seconds, bool sleeping_enabled, pr::vector_hash_map<uint64_t, int>& tree_indices)
	{
		// A range overload already populated this vector. Do not invalidate its input span before the wake passes finish.
		if (bodies.data() != m_bodies.data() || bodies.size() != m_bodies.size())
		{
			// Leave room for the optional world endpoint without growing again after the copy.
			m_bodies.reserve(bodies.size() + 1);
			m_bodies.assign(bodies.begin(), bodies.end());
		}

		// Validate and retain the original sleeping set before any constraint or configuration rule wakes complete trees.
		m_sleep_rollback.clear();
		m_sleep_rollback.reserve(articulations.size());
		for (auto* articulation : articulations)
		{
			if (articulation == nullptr)
				throw std::invalid_argument("Engine articulation inputs cannot contain null pointers");
			if (articulation->Sleeping())
				m_sleep_rollback.push_back(articulation);
		}

		// Mark the transaction active before wake-up so any subsequent failure restores caller-visible sleep state.
		m_active = true;
		if (constraints != nullptr && !articulations.empty())
			WakeCoupledConstraintArticulations(*constraints, articulations, tree_indices);

		// Sleeping colliders remain discoverable; only wholly shapeless inactive trees can omit all GPU work.
		m_articulations.clear();
		m_articulations.reserve(articulations.size());
		for (auto* articulation : articulations)
		{
			if ((!sleeping_enabled || articulation->NeverSleep()) && articulation->Sleeping())
				articulation->Wake();

			auto retain_tree = !articulation->Sleeping();
			for (int link_index = 0; !retain_tree && link_index != articulation->LinkCount(); ++link_index)
				retain_tree = articulation->LinkDescription(articulation->LinkAt(link_index)).m_shape != nullptr;

			if (retain_tree)
				m_articulations.push_back(articulation);
		}

		m_articulation_ranges.clear();
		m_constraints = constraints;
		m_constraint_topology_revision = constraints != nullptr ? constraints->TopologyRevision() : 0;
		m_constraint_parameter_revision = constraints != nullptr ? constraints->ParameterRevision() : 0;
		m_run = {};
		m_substep_seconds = substep_seconds;
		m_elapsed_seconds = elapsed_seconds;
		m_submitted = false;
	}

	// Restore trees that were asleep before a frame whose CPU-visible result is rejected.
	void Engine::PendingStep::RestoreRejectedSleepState()
	{
		for (auto* articulation : m_sleep_rollback)
		{
			if (!articulation->Sleeping())
				articulation->Sleep();
		}
		m_sleep_rollback.clear();
	}

	// Clear all per-step state once the GPU result has been consumed.
	void Engine::PendingStep::Clear()
	{
		m_bodies.clear();
		m_articulations.clear();
		m_sleep_rollback.clear();
		m_articulation_ranges.clear();
		m_constraints = nullptr;
		m_constraint_topology_revision = 0;
		m_constraint_parameter_revision = 0;
		m_buffers->Clear();
		m_run = {};
		m_substep_seconds = 0.0f;
		m_elapsed_seconds = 0.0f;
		m_active = false;
		m_submitted = false;
	}

	// Return 'config' after checking the limits every step relies on, so steps never re-check unchanged configuration.
	static EngineConfig const& ValidatedConfig(EngineConfig const& config)
	{
		// Collision buffers are sized from these counts.
		if (config.max_collision_pairs < 1)
			throw std::runtime_error("EngineConfig::max_collision_pairs must be positive");
		if (config.max_collision_events < 0)
			throw std::runtime_error("EngineConfig::max_collision_events must be non-negative");

		// Sleep tests compare speeds and timers with these values, so they must be ordinary non-negative numbers.
		if (config.sleeping_enabled &&
			(!std::isfinite(config.sleep_velocity_threshold_lin) || config.sleep_velocity_threshold_lin < 0.0f ||
			 !std::isfinite(config.sleep_velocity_threshold_ang) || config.sleep_velocity_threshold_ang < 0.0f ||
			 !std::isfinite(config.sleep_delay_s) || config.sleep_delay_s < 0.0f))
			throw std::runtime_error("Engine articulation sleep thresholds and delay must be finite and non-negative");

		return config;
	}

	Engine::Engine(EngineConfig const& config, IShaderCache* shader_cache, ID3D12Device4* existing_device, ID3D12CommandQueue* existing_queue)
		: m_config(ValidatedConfig(config))
		, m_shader_cache(shader_cache)
		, m_gpu(new Gpu(existing_device, existing_queue))
		, m_gpu_integrator()
		, m_gpu_sleep_manager()
		, m_gpu_sort_and_sweep()
		, m_gpu_collision_detector()
		, m_gpu_resolver()
		, m_gpu_constraint_solver()
		, m_gpu_coupled_constraint_solver()
		, m_gpu_coupled_contact_solver()
		, m_gpu_articulation_force_aba()
		, m_gpu_articulation_link_proxies()
		, m_gpu_articulation_midpoint()
		, m_gpu_frame_output()
		, m_gpu_selective_resolver()
		, m_gpu_selective_refresher()
		, m_materials(new MaterialMap)
		, m_cache(new EngineBufferCache())
		, m_pending_step()
		, m_constraints_active()
		, m_coupled_constraints_active()
		, m_coupled_contacts_active()
		, m_last_step_profile()
		, m_last_collision_stats()
		, m_last_feature_stats()
	{
		// Build the GPU stages concurrently. Each stage only creates its root signatures and pipelines, and the driver compiles every pipeline
		// when its disk cache is cold, which takes tens of seconds in sequence. The device and the shader cache accept concurrent pipeline creation.
		// The selective resolver follows the main resolver on the same task, so its identical pipelines load from the shader cache instead of
		// being compiled twice at the same time.
		auto& gpu = *m_gpu;
		auto const& cfg = m_config;
		auto integrator = std::async(std::launch::async, [&] { return GpuIntegratorPtr(new GpuIntegrator(gpu, cfg)); });
		auto sleep_manager = std::async(std::launch::async, [&] { return GpuSleepManagerPtr(new GpuSleepManager(gpu, cfg)); });
		// The broadphase and the resolvers build the same sorter pipelines. Build them once first, so both tasks load them from the shader cache instead
		// of compiling them twice at the same time. Each task waits on its own copy of the shared future, because a shared future object is not thread-safe.
		auto sorter_ready = std::async(std::launch::async, [&]
		{
			// Without a shader cache nothing is shared, so prewarming would only add work
			if (shader_cache != nullptr)
				ContactSorter(gpu.m_gpu, ContactSorter::TuningParams{}, shader_cache);
		}).share();
		auto sort_and_sweep = std::async(std::launch::async, [&, sorter_ready]
		{
			// Wait for the shared sorter pipelines
			sorter_ready.get();
			return GpuSortAndSweepPtr(new GpuSortAndSweep(gpu, cfg, shader_cache));
		});
		auto collision_detector = std::async(std::launch::async, [&] { return GpuCollisionDetectorPtr(new GpuCollisionDetector(gpu, cfg)); });
		auto resolvers = std::async(std::launch::async, [&, sorter_ready]
		{
			// The resolvers use the shared sorter pipelines, and the selective resolver reuses the main resolver's cached pipelines
			sorter_ready.get();
			auto main = GpuResolverPtr(new GpuResolver(gpu, cfg, shader_cache));
			auto selective = GpuResolverPtr(new GpuResolver(gpu, cfg, shader_cache));
			return std::pair{ std::move(main), std::move(selective) };
		});
		auto selective_refresher = std::async(std::launch::async, [&] { return GpuSelectiveRefresherPtr(new GpuSelectiveRefresher(gpu, cfg)); });

		// Frame output registers a readback buffer with the shared GPU sync, which is not thread-safe, so it is built here while the others compile.
		m_gpu_frame_output = GpuFrameOutputPtr(new GpuFrameOutput(gpu));

		// Collect the stages. A stage that threw rethrows here, and the futures of the other stages wait for their tasks as they are destroyed.
		m_gpu_integrator = integrator.get();
		m_gpu_sleep_manager = sleep_manager.get();
		m_gpu_sort_and_sweep = sort_and_sweep.get();
		m_gpu_collision_detector = collision_detector.get();
		std::tie(m_gpu_resolver, m_gpu_selective_resolver) = resolvers.get();
		m_gpu_selective_refresher = selective_refresher.get();
	}

	// Access the physics material properties for a given material ID.
	physics::Material Engine::Material(int id) const
	{
		return (*m_materials)[id];
	}
	void Engine::Material(physics::Material mat)
	{
		if (m_pending_step.m_active)
			throw std::runtime_error("Engine::Material cannot be modified while a step is pending");

		(*m_materials).Set(mat);
		m_gpu_resolver->MaterialsDirty();
		m_gpu_selective_resolver->MaterialsDirty();
	}

	// Update runtime-tunable engine configuration.
	EngineConfig const& Engine::Config() const
	{
		return m_config;
	}
	void Engine::Config(EngineConfig const& config)
	{
		if (m_pending_step.m_active)
			throw std::runtime_error("Engine::Config cannot be modified while a step is pending");

		m_config = ValidatedConfig(config);
	}
	ID3D12Device4* Engine::Device() const
	{
		return *m_gpu;
	}

	// Snapshot optional GPU lane capacities and work without exposing implementation-specific resource types.
	void Engine::UpdateFeatureResourceStats(bool include_frame_output)
	{
		// Persistent constraints own stable-slot compiler state, split-position scratch, and optional break latches.
		if (m_gpu_constraint_solver != nullptr)
		{
			auto const stats = m_gpu_constraint_solver->Stats();
			m_last_feature_stats.m_constraints.m_slot_capacity = stats.m_slot_capacity;
			m_last_feature_stats.m_constraints.m_body_capacity = stats.m_body_capacity;
			m_last_feature_stats.m_constraints.m_break_capacity = stats.m_break_capacity;
			m_last_feature_stats.m_constraints.m_resources = FeatureResourceStats{
				.m_dispatch_count = stats.m_dispatch_count,
				.m_logical_bytes = stats.m_logical_bytes,
				.m_allocated_bytes = stats.m_allocated_feature_bytes,
			};
		}

		// The articulation category includes the shared ABA state, midpoint scratch, and hidden link-proxy lane exactly once.
		if (m_gpu_articulation_force_aba != nullptr)
		{
			auto const& stats = m_gpu_articulation_force_aba->Stats();
			m_last_feature_stats.m_articulations.m_articulation_capacity = stats.m_articulation_capacity;
			m_last_feature_stats.m_articulations.m_link_capacity = stats.m_link_capacity;
			m_last_feature_stats.m_articulations.m_dof_capacity = stats.m_dof_capacity;
			m_last_feature_stats.m_articulations.m_position_capacity = stats.m_position_capacity;
			m_last_feature_stats.m_articulations.m_velocity_capacity = stats.m_velocity_capacity;
			m_last_feature_stats.m_articulations.m_resources.m_dispatch_count += stats.m_dispatch_count;
			m_last_feature_stats.m_articulations.m_resources.m_logical_bytes += stats.m_logical_feature_bytes;
			m_last_feature_stats.m_articulations.m_resources.m_allocated_bytes += stats.m_allocated_feature_bytes;
		}
		if (m_gpu_articulation_midpoint != nullptr)
		{
			auto const& stats = m_gpu_articulation_midpoint->Stats();
			m_last_feature_stats.m_articulations.m_resources.m_dispatch_count += stats.m_dispatch_count;
			m_last_feature_stats.m_articulations.m_resources.m_logical_bytes += stats.m_logical_scratch_bytes;
			m_last_feature_stats.m_articulations.m_resources.m_allocated_bytes += stats.m_allocated_feature_bytes;
		}
		if (m_gpu_articulation_link_proxies != nullptr)
		{
			auto const& stats = m_gpu_articulation_link_proxies->Stats();
			m_last_feature_stats.m_articulations.m_resources.m_dispatch_count += stats.m_refresh_dispatch_count;
			m_last_feature_stats.m_articulations.m_resources.m_logical_bytes += stats.m_logical_bytes;
			m_last_feature_stats.m_articulations.m_resources.m_allocated_bytes += stats.m_allocated_feature_bytes;
		}

		// Coupled persistent constraints and transient articulation contacts retain separate topology and transactional scratch.
		if (m_gpu_coupled_constraint_solver != nullptr)
		{
			auto const stats = m_gpu_coupled_constraint_solver->Stats();
			m_last_feature_stats.m_coupled.m_constraint_slot_capacity = stats.m_slot_capacity;
			m_last_feature_stats.m_coupled.m_target_capacity = stats.m_target_capacity;
			m_last_feature_stats.m_coupled.m_island_capacity = stats.m_island_capacity;
			m_last_feature_stats.m_coupled.m_island_block_capacity = stats.m_island_block_capacity;
			m_last_feature_stats.m_coupled.m_resources.m_dispatch_count += stats.m_dispatch_count;
			m_last_feature_stats.m_coupled.m_resources.m_logical_bytes += stats.m_logical_bytes;
			m_last_feature_stats.m_coupled.m_resources.m_allocated_bytes += stats.m_allocated_feature_bytes;
		}
		if (m_gpu_coupled_contact_solver != nullptr)
		{
			auto const stats = m_gpu_coupled_contact_solver->Stats();
			m_last_feature_stats.m_coupled.m_contact_capacity = stats.m_contact_capacity;
			m_last_feature_stats.m_coupled.m_contact_target_capacity = stats.m_target_capacity;
			m_last_feature_stats.m_coupled.m_contact_participant_capacity = stats.m_participant_capacity;
			m_last_feature_stats.m_coupled.m_contact_tree_capacity = stats.m_tree_capacity;
			m_last_feature_stats.m_coupled.m_resources.m_dispatch_count += stats.m_dispatch_count;
			m_last_feature_stats.m_coupled.m_resources.m_logical_bytes += stats.m_logical_bytes;
			m_last_feature_stats.m_coupled.m_resources.m_allocated_bytes += stats.m_allocated_feature_bytes;
		}

		// Retained frame-output capacity remains observable on early-outs, while logical work belongs only to a frame that established a new layout.
		auto const frame_output_stats = m_gpu_frame_output->Stats();
		m_last_feature_stats.m_frame_output.m_allocated_bytes = frame_output_stats.m_allocated_feature_bytes;
		if (include_frame_output)
		{
			m_last_feature_stats.m_frame_output = FrameOutputFeatureStats{
				.m_body_count = frame_output_stats.m_body_count,
				.m_event_capacity = frame_output_stats.m_event_capacity,
				.m_articulation_count = frame_output_stats.m_articulation_count,
				.m_constraint_break_count = frame_output_stats.m_constraint_break_count,
				.m_coupled_failure_count = frame_output_stats.m_coupled_failure_count,
				.m_dispatch_count = frame_output_stats.m_dispatch_count,
				.m_readback_count = frame_output_stats.m_readback_count,
				.m_logical_bytes = frame_output_stats.m_logical_bytes,
				.m_allocated_bytes = frame_output_stats.m_allocated_feature_bytes,
				.m_readback_bytes = frame_output_stats.m_readback_bytes,
			};
		}
	}

	// Refresh cached data derived from a leaf shape's transform.
	void Engine::RefreshShapeTransform(collision::Shape const& shape)
	{
		// The packed shape buffer is read by an in-flight step, so it can only change between steps.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Engine::RefreshShapeTransform cannot run while a step is pending or the engine is closing");

		m_cache->m_shape_cache.RefreshTransform(shape);
		if (m_gpu_water)
			m_gpu_water->RefreshShapeTransform(shape);
	}

	// Drop the cached data of one caller-owned shape before it is destroyed.
	void Engine::ForgetShape(collision::Shape const& shape)
	{
		// The packed shape buffer is read by an in-flight step, so it can only change between steps.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Engine::ForgetShape cannot run while a step is pending or the engine is closing");

		// Only the address-keyed caches can confuse a later shape with this one. World-contact plans are keyed by shape content and replan
		// when the shape cache changes, and no body uses the shape, so no contact or warm start refers to it.
		m_cache->m_shape_cache.Evict(shape);
		if (m_gpu_water)
			m_gpu_water->ForgetShape(shape);
	}

	// Drop all internally-cached references to caller-supplied data.
	void Engine::ResetCaches()
	{
		// Failed maintenance recording can retain GPU resources even without a submitted simulation frame.
		if (m_pending_step.m_active || Closing())
			throw std::runtime_error("Engine::ResetCaches cannot run while a step is pending or the engine is closing");

		// Forget every topology-derived cache so subsequent caller-owned objects cannot inherit stale warm starts or resources.
		m_cache->Reset();
		if (m_gpu_world_contacts)
			m_gpu_world_contacts->Reset();
		if (m_gpu_water)
			m_gpu_water->Reset();

		// Solver caches share the same topology lifetime as the geometry plans.
		m_gpu_resolver->InvalidateWarmStart();
		m_gpu_selective_resolver->InvalidateWarmStart();
		m_gpu_coupled_constraint_solver.reset();
		m_gpu_constraint_solver.reset();
		if (m_gpu_coupled_contact_solver != nullptr)
			m_gpu_coupled_contact_solver->Deactivate();

		m_constraints_active = false;
		m_coupled_constraints_active = false;
		m_coupled_contacts_active = false;
		m_last_collision_stats = {};
		m_selective_refresh_hold_steps = 0;
		m_selective_refresh_previous_contact_count = 0;
		m_colour_sweep_contact_estimate = std::numeric_limits<int>::max();
		m_gpu_resolver->m_colour_head = MaxColours;
	}

	// Evolve the physics objects forward in time and resolve any collisions.
	void Engine::Step(float dt, std::span<RigidBody*> rigid_bodies, double time_s)
	{
		Step(StepInput{
			.m_bodies = rigid_bodies,
			.m_elapsed_seconds = dt,
			.m_time_s = time_s,
		});
	}

	// Evolve rigid bodies while resolving one persistent constraint collection in the same GPU submission.
	void Engine::Step(float dt, std::span<RigidBody*> rigid_bodies, ConstraintSet const& constraints, double time_s)
	{
		Step(StepInput{
			.m_bodies = rigid_bodies,
			.m_constraints = &constraints,
			.m_elapsed_seconds = dt,
			.m_time_s = time_s,
		});
	}

	// Evolve a complete frame with one GPU wait and readback regardless of the requested internal substep count.
	void Engine::Step(StepInput const& input)
	{
		BeginStep(input);
		CompleteStep();
	}

	// Begin evolving the physics objects by submitting GPU work without waiting for it to finish.
	void Engine::BeginStep(float dt, std::span<RigidBody*> rigid_bodies, double time_s)
	{
		BeginStep(StepInput{
			.m_bodies = rigid_bodies,
			.m_elapsed_seconds = dt,
			.m_time_s = time_s,
		});
	}

	// Begin a constrained step while retaining the same single GPU wait and gathered readback contract.
	void Engine::BeginStep(float dt, std::span<RigidBody*> rigid_bodies, ConstraintSet const& constraints, double time_s)
	{
		BeginStep(StepInput{
			.m_bodies = rigid_bodies,
			.m_constraints = &constraints,
			.m_elapsed_seconds = dt,
			.m_time_s = time_s,
		});
	}

	// Submit a complete frame without waiting; intermediate substeps remain entirely GPU-resident.
	void Engine::BeginStep(StepInput const& input)
	{
		// Reject re-entry before establishing this call's recovery scope so an existing unsubmitted empty frame remains completable.
		if (Closing())
			throw std::runtime_error("A closing physics engine cannot begin another step");

		if (m_pending_step.m_active)
			throw std::runtime_error("Engine::BeginStep called while a previous step is pending");

		try
		{
			BeginStepInternal(input);
		}
		catch (...)
		{
			if (m_pending_step.m_active && !m_pending_step.m_submitted)
			{
				// Stop the failed recording without executing it. Submitted prefixes and their resources remain owned until explicit closure.
				m_pending_step.RestoreRejectedSleepState();
				m_gpu->m_job.Stop();
			}
			throw;
		}
	}

	// Submit one frame with optional persistent constraints and internal GPU substeps.
	void Engine::BeginStepInternal(StepInput const& input)
	{
		// Notes:
		//  - There is a limitation on the number of collision pairs that can be generated per frame.
		//    If this limit becomes a problem, the options are increase the max number of collision pairs
		//    or run Engine::Step() multiple times on "islands" of physics objects
		if (m_pending_step.m_active)
			throw std::runtime_error("Engine::BeginStep called while a previous step is pending");
		if (input.m_substep_count < 1 || input.m_substep_count > m_config.max_internal_substeps)
			throw std::runtime_error(std::format("Engine::BeginStep substep count {} is outside the configured range [1, {}]", input.m_substep_count, m_config.max_internal_substeps));
		if (!std::isfinite(input.m_elapsed_seconds) || input.m_elapsed_seconds < 0.0f)
			throw std::runtime_error("Engine::BeginStep elapsed time must be finite and non-negative");

		#if PR_DBG_PHYSICS
		{
			// Empty frames never resolve constraint endpoints, so only Debug builds check that live endpoints were submitted.
			// The check runs before the pending step begins, so the caller error is reported without stopping the engine.
			// Packing throws for an unsubmitted live endpoint, and the assertion treats that exception as a failure.
			if (input.m_bodies.empty() && input.m_articulations.empty() && input.m_constraints != nullptr && input.m_constraints->Count() != 0)
				PR_ASSERT(PR_DBG_PHYSICS, (static_cast<void>(PackGpuConstraints(*input.m_constraints, BodyRemap{std::span<RigidBody* const>{}})), true), "Live constraint endpoints must be submitted with the step");
		}
		#endif

		auto const dt = input.m_elapsed_seconds / input.m_substep_count;
		m_last_feature_stats = {};
		m_pending_step.Begin(input.m_bodies, input.m_articulations, input.m_constraints, dt, input.m_elapsed_seconds, m_config.sleeping_enabled, m_cache->m_packing.m_forest.m_indices);
		m_pending_step.m_buffers->pix_time_s = input.m_time_s;
		if ((m_world_surfaces_changed || m_water_surfaces_changed) && (!input.m_bodies.empty() || !input.m_articulations.empty()))
		{
			// Terrain and boundaries affect every body; water-only changes affect only bodies that respond to water.
			for (auto body : input.m_bodies)
			{
				// Preserve sleep for bodies that are unaffected by the changed support.
				if (m_world_surfaces_changed || !body->IgnoreWater())
					body->Wake();
			}

			// Articulation support belongs to the whole tree rather than individual link proxies.
			for (auto articulation : input.m_articulations)
				articulation->Wake();

			// Consume the environment change once nonempty input has observed it.
			m_world_surfaces_changed = false;
			m_water_surfaces_changed = false;
		}

		// A body that changed motion type may have been the support of a sleeping island, so the rest of that island must re-check its contacts.
		WakeLeftSleepIslands(input.m_bodies);

		// A moving water surface, or a moving still-water level, can reach resting bodies without any environment change.
		if (m_water_active)
			m_gpu_water->WakeInSurfaceBand(input.m_bodies, input.m_articulations);

		// Moving dynamic water exclusions can add or remove water around resting bodies.
		WakeInDynamicWaterExclusions(input.m_bodies, input.m_articulations, input.m_elapsed_seconds);

		// Keep the world endpoint last among rigid bodies so contacts can address it before articulation proxies.
		if (m_gpu_world_contacts && (!input.m_bodies.empty() || !input.m_articulations.empty()))
			m_pending_step.m_bodies.push_back(&m_gpu_world_contacts->m_endpoint);

		// Use the retained frame lists, including any owned static endpoint, for subsequent packing.
		auto bodies = std::span{ m_pending_step.m_bodies };
		auto articulations = std::span{ m_pending_step.m_articulations };

		if (bodies.empty() && articulations.empty())
		{
			// Empty input releases retained optional articulation buffers after their last completed use.
			if (m_gpu_articulation_midpoint != nullptr)
				m_gpu_articulation_midpoint->Upload(m_gpu->m_job, GpuArticulationUpload{});
			if (m_gpu_articulation_link_proxies != nullptr)
				m_gpu_articulation_link_proxies->Upload(m_gpu->m_job);
			if (m_gpu_coupled_constraint_solver != nullptr)
				m_gpu_coupled_constraint_solver->Deactivate();
			if (m_gpu_constraint_solver != nullptr)
				m_gpu_constraint_solver->Deactivate();
			if (m_gpu_coupled_contact_solver != nullptr)
				m_gpu_coupled_contact_solver->Deactivate();

			m_constraints_active = false;
			m_coupled_constraints_active = false;
			m_coupled_contacts_active = false;
			m_last_step_profile = {};
			m_last_step_profile.m_substep_count = input.m_substep_count;
			m_last_collision_stats = {};
			m_selective_refresh_hold_steps = 0;
			m_selective_refresh_previous_contact_count = 0;
			UpdateFeatureResourceStats(false);
			m_last_feature_stats.m_constraints.m_declared_count = input.m_constraints != nullptr ? s_cast<int>(input.m_constraints->Count()) : 0;
			return;
		}

		#if PR_PIX_ENABLED
		static bool capture = false;
		::pr::compute::pix::CaptureScope pix_capture("E:/Dump/PIXCaptures/Physics.wpix", capture);
		capture = false;
		#endif

		m_last_step_profile = {};
		m_last_step_profile.m_substep_count = input.m_substep_count;
		m_selective_refresh_previous_contact_count = m_last_collision_stats.m_contact_count;

		// An unknown count (no completed readback) selects the per-colour form so a large first frame never runs in a single thread group.
		m_colour_sweep_contact_estimate = m_last_collision_stats.m_max_contacts != 0 ? m_last_collision_stats.m_contact_count : std::numeric_limits<int>::max();
		if (m_last_collision_stats.m_max_contacts == 0)
			m_gpu_resolver->m_colour_head = MaxColours;

		m_last_collision_stats = {};
		{
			// Keep the step marker balanced even if command recording fails before submission. Each flushed segment carries its own marker,
			// because a command list's events must begin and end within that list.
			auto pix_step = std::optional<pr::compute::pix::EventScope<ID3D12GraphicsCommandList>>{};
			pix_step.emplace(m_gpu->m_job.m_cmd_list.get(), 0xFF45BCF2, "Physics::Step");
			pr::compute::pix::DetailMarker(m_gpu->m_job.m_cmd_list.get(), "engine=%p time_s=%.9f dt=%.9f substeps=%d", this, input.m_time_s, input.m_elapsed_seconds, input.m_substep_count);

			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_new_frame_ms>(m_last_step_profile);
				m_cache->NewFrame();
			}

			// Pack all bodies into a GPU-friendly format
			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_pack_ms>(m_last_step_profile);
				Pack(bodies);
			}

			// Flatten each independent tree once; all internal substeps retain these immutable topology and force ranges on the GPU.
			auto& packing = m_cache->m_packing;
			auto& articulation_upload = packing.m_forest.m_upload;
			auto& extra_collision_exclusions = packing.m_exclusions;
			extra_collision_exclusions.clear();
			auto articulation_contacts_active = false;
			{
				// An empty forest also clears the previous lookup and reports zero stream lengths.
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_articulation_pack_ms>(m_last_step_profile);
				packing.m_forest.Build(articulations);
				m_pending_step.m_articulation_ranges.reserve(articulation_upload.m_articulations.size());
				for (auto const& articulation : articulation_upload.m_articulations)
				{
					auto const identity = static_cast<uint64_t>(articulation.identity_low) | (static_cast<uint64_t>(articulation.identity_high) << 32);
					m_pending_step.m_articulation_ranges.push_back(PendingStep::ArticulationOutputRange{
						.m_identity = identity,
						.m_position_offset = articulation.position_offset,
						.m_position_count = articulation.position_count,
						.m_velocity_offset = articulation.velocity_offset,
						.m_velocity_count = articulation.velocity_count,
						.m_proxy_body_offset = m_cache->RigidBodyCount() + articulation.link_offset,
						.m_link_count = articulation.link_count,
					});
				}

				// Append one hidden body per link so every GPU force producer can target rigid bodies and articulation links through the same accumulator ABI.
				auto& proxy_shape_ids = packing.m_forest.m_shape_ids;
				proxy_shape_ids.reserve(articulation_upload.m_links.size());
				for (auto const* articulation : articulations)
				{
					for (int link_index = 0; link_index != articulation->LinkCount(); ++link_index)
					{
						auto const& link = articulation->LinkDescription(articulation->LinkAt(link_index));
						proxy_shape_ids.push_back(link.m_shape != nullptr ? m_cache->m_shape_cache.GetOrAdd(*link.m_shape) : -1);
						articulation_contacts_active |= link.m_shape != nullptr;
					}
				}
				if (!articulations.empty())
					AppendGpuArticulationProxies(m_cache->m_rb_dynamics, articulation_upload, articulations, proxy_shape_ids, m_cache->RigidBodyCount(), packing.m_forest.m_cursors);

				// Adjacent-link suppression needs one pair per tree edge, while broader same-tree policy remains compactly encoded in each proxy body.
				extra_collision_exclusions.reserve(articulation_upload.m_links.size());
				for (int articulation_index = 0; articulation_index != isize(articulations); ++articulation_index)
				{
					auto const* articulation = articulations[articulation_index];
					auto const& packed_articulation = articulation_upload.m_articulations[articulation_index];
					for (int local_link_index = 0; local_link_index != articulation->LinkCount(); ++local_link_index)
					{
						auto const packed_link_index = packed_articulation.link_offset + local_link_index;
						auto const parent_link_index = articulation_upload.m_links[packed_link_index].parent_link_index;
						auto const& desc = articulation->LinkDescription(articulation->LinkAt(local_link_index));
						if (parent_link_index < 0 || desc.m_collide_parent || desc.m_shape == nullptr)
							continue;

						auto const parent_local_link_index = parent_link_index - packed_articulation.link_offset;
						auto const& parent_desc = articulation->LinkDescription(articulation->LinkAt(parent_local_link_index));
						if (parent_desc.m_shape == nullptr)
							continue;

						auto const body_index = m_cache->RigidBodyCount() + packed_link_index;
						auto const parent_body_index = m_cache->RigidBodyCount() + parent_link_index;
						extra_collision_exclusions.push_back(GpuCollisionExclusion{
							.body_idx_a_plus_one = static_cast<uint32_t>(std::min(body_index, parent_body_index) + 1),
							.body_idx_b_plus_one = static_cast<uint32_t>(std::max(body_index, parent_body_index) + 1),
						});
					}
				}
			}

			// Caller ignore pairs share the broadphase exclusion table. A pair is skipped when either body is not stepped this frame.
			if (!input.m_collision_ignore_pairs.empty())
			{
				// Pairs can refer to unsubmitted bodies. Compare pointer values without dereferencing them.
				auto& body_indices = packing.m_ignore_indices;
				body_indices.clear();
				body_indices.reserve(bodies.size());
				for (int i = 0; i != isize(bodies); ++i)
					body_indices.try_emplace(bodies[i], i);

				for (auto const& pair : input.m_collision_ignore_pairs)
				{
					assert(pair.m_body_a != pair.m_body_b && "A collision ignore pair needs two different bodies");
					auto iter_a = body_indices.find(pair.m_body_a);
					auto iter_b = body_indices.find(pair.m_body_b);
					if (iter_a == body_indices.end() || iter_b == body_indices.end())
						continue;

					extra_collision_exclusions.push_back(GpuCollisionExclusion{
						.body_idx_a_plus_one = static_cast<uint32_t>(std::min(iter_a->second, iter_b->second) + 1),
						.body_idx_b_plus_one = static_cast<uint32_t>(std::max(iter_a->second, iter_b->second) + 1),
					});
				}
			}

			// Resolve stable identities before submission and retain only compact transfer data for the GPU upload.
			auto const& constraint_upload = packing.m_constraints.m_upload;
			{
				// Rebuild borrowed identity mappings only for submissions that resolve descriptors.
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_constraint_pack_ms>(m_last_step_profile);
				if (input.m_constraints != nullptr)
					packing.m_remap.Build(bodies, articulations);

				// Exclusions can remain active without a constraint set.
				packing.m_constraints.Build(input.m_constraints, packing.m_remap, extra_collision_exclusions);
			}
			m_constraints_active = constraint_upload.m_rigid_active_count != 0;
			m_coupled_constraints_active = constraint_upload.m_coupled_active_count != 0;
			m_coupled_contacts_active = articulation_contacts_active;
			m_last_feature_stats.m_constraints.m_declared_count = input.m_constraints != nullptr ? s_cast<int>(input.m_constraints->Count()) : 0;
			m_last_feature_stats.m_constraints.m_active_count = s_cast<int>(constraint_upload.m_rigid_active_count + constraint_upload.m_coupled_active_count);
			m_last_feature_stats.m_constraints.m_breakable_count = s_cast<int>(constraint_upload.m_breakable_count);
			m_last_feature_stats.m_articulations.m_articulation_count = isize(articulation_upload.m_articulations);
			m_last_feature_stats.m_articulations.m_link_count = isize(articulation_upload.m_links);
			m_last_feature_stats.m_articulations.m_dof_count = isize(articulation_upload.m_dofs);
			m_last_feature_stats.m_articulations.m_position_count = isize(articulation_upload.m_positions);
			m_last_feature_stats.m_articulations.m_velocity_count = isize(articulation_upload.m_velocities);
			m_last_feature_stats.m_coupled.m_constraint_count = s_cast<int>(constraint_upload.m_coupled_active_count);
			if (!m_constraints_active && !m_coupled_constraints_active && m_gpu_constraint_solver != nullptr)
				m_gpu_constraint_solver->Deactivate();
			if (!m_coupled_contacts_active && m_gpu_coupled_contact_solver != nullptr)
				m_gpu_coupled_contact_solver->Deactivate();

			// Distinguish occupied entries from the power-of-two table sent to the broadphase.
			auto trace = m_cache->m_trace.get();
			if (trace)
			{
				// Explicit ignored pairs and constraint exclusions share this packed table.
				trace->m_host.m_exclusions = constraint_upload.m_collision_exclusions.m_count;
				trace->m_host.m_exclusion_bytes = constraint_upload.m_collision_exclusions.m_slots.size() * sizeof(GpuCollisionExclusion);
			}

			// Persistent constraints may wake sleeping bodies, while active articulations always require their independent pure-tree dispatch.
			if (!(m_water_active && m_wind_field.m_resource) && m_config.sleeping_enabled && m_cache->MovingBodyCount() == 0 && !m_constraints_active && !m_coupled_constraints_active && articulations.empty() &&
				!(m_gpu_world_contacts && m_gpu_world_contacts->m_boundary))
			{
				if (m_gpu_articulation_midpoint != nullptr)
					m_gpu_articulation_midpoint->Upload(m_gpu->m_job, GpuArticulationUpload{});
				if (m_gpu_articulation_link_proxies != nullptr)
					m_gpu_articulation_link_proxies->Upload(m_gpu->m_job);
				UpdateFeatureResourceStats(false);
				return;
			}

			// Timestamp only submitted frames, starting before the first upload.
			if (trace)
				trace->Begin(m_gpu->m_job, input.m_substep_count);

			// Upload -> transfers staged body dynamics and resets GPU counters
			auto const selective_capacity = SelectiveCapacity(m_config, m_cache->RigidBodyCount());
			if (m_cache->BodyCount() != 0)
			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_upload_ms>(m_last_step_profile);
				Upload(input.m_substep_count > 1);

				// Prepare both sides of the compact solve before a residual contact can trigger the first pass.
				auto const body_count = m_cache->RigidBodyCount();
				if (selective_capacity != 0)
				{
					// Keep the compact streams independent of full broadphase capacity.
					m_gpu_selective_refresher->Prepare(m_gpu->m_job, body_count, selective_capacity);
					m_gpu_selective_resolver->Prepare(m_gpu->m_job, body_count, selective_capacity, isize(m_materials->span()));
				}
			}

			// Dry bodies still need the local air speed. The integrator tests the wind impulse against its normal sleep thresholds.
			if (m_water_active)
			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_external_forces_ms>(m_last_step_profile);
				auto& hulls = m_gpu_water->m_hulls;
				m_gpu_water->m_wind = m_wind_field;
				m_gpu_water->m_wake_speed = m_config.sleep_velocity_threshold_lin;
				hulls.clear();
				hulls.reserve(bodies.size());
				auto hull = GpuWater::Hull{};
				for (int i = 0, iend = isize(bodies); i != iend; ++i)
				{
					if (GpuWater::MakeHull(*bodies[i], i, hull, m_wind_field.m_resource != nullptr))
						hulls.push_back(hull);
				}

				// Articulation links are addressed through their proxy bodies, which follow the rigid bodies in packed link order.
				for (int a = 0, aend = isize(articulations); a != aend; ++a)
				{
					auto const& articulation = *articulations[a];
					if (articulation.Sleeping())
						continue;

					auto const proxy_base = m_cache->RigidBodyCount() + articulation_upload.m_articulations[a].link_offset;
					for (int link_index = 0; link_index != articulation.LinkCount(); ++link_index)
					{
						if (GpuWater::MakeHull(articulation, articulation.LinkAt(link_index), proxy_base + link_index, hull))
							hulls.push_back(hull);
					}
				}

				// A sleeping tree skips the midpoint pass, so its links can only test whether the wind should wake it (see 'GpuWater::Hull').
				// These wake probes must be the last hulls.
				if (m_wind_field.m_resource != nullptr)
				{
					for (int a = 0, aend = isize(articulations); a != aend; ++a)
					{
						auto const& articulation = *articulations[a];
						if (!articulation.Sleeping())
							continue;

						auto const proxy_base = m_cache->RigidBodyCount() + articulation_upload.m_articulations[a].link_offset;
						for (int link_index = 0; link_index != articulation.LinkCount(); ++link_index)
						{
							if (GpuWater::MakeHull(articulation, articulation.LinkAt(link_index), proxy_base + link_index, hull))
								hulls.push_back(hull);
						}
					}
				}

				// An owner can be static or ignore water itself, so use the complete packed list, not just buoyancy candidates.
				auto& local = m_gpu_water->m_owners;
				local.clear();
				if (!hulls.empty() && !m_body_water_exclusions.empty())
				{
					// Packed indices can change whenever bodies are added or removed.
					local.reserve(m_body_water_exclusions.size());
					for (int i = 0, end = isize(bodies); i != end; ++i)
					{
						// All masks on one body share one local spatial index.
						auto found = m_body_water_exclusions.find(bodies[i]);
						if (found != m_body_water_exclusions.end())
							local.push_back({i, found->second.m_blob, found->second.m_revision, bodies[i]->O2W().pos});
					}
				}
				m_gpu_water->BeginFrame(m_gpu->m_job, hulls, input.m_elapsed_seconds, input.m_substep_count, m_water_exclusions_static.m_blob, m_water_exclusions_dynamic.m_blob, local);
			}

			// Shared stable-slot streams back both the independent and articulation-coupled constraint lanes.
			if (m_constraints_active || m_coupled_constraints_active)
			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_constraint_upload_ms>(m_last_step_profile);
				if (m_gpu_constraint_solver == nullptr)
					m_gpu_constraint_solver.reset(new GpuConstraintSolver(*m_gpu, m_config));
				m_gpu_constraint_solver->Upload(m_gpu->m_job, constraint_upload);
			}

			// Instantiate and populate articulation resources only when a frame actually contains reduced-coordinate trees.
			auto articulation_output = GpuArticulationMidpointOutput{};
			if (!articulations.empty())
			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_articulation_upload_ms>(m_last_step_profile);
				if (m_gpu_articulation_force_aba == nullptr)
					m_gpu_articulation_force_aba.reset(new GpuArticulationForceAba(*m_gpu));
				if (m_gpu_articulation_midpoint == nullptr)
					m_gpu_articulation_midpoint.reset(new GpuArticulationMidpoint(*m_gpu_articulation_force_aba));
				if (m_gpu_articulation_link_proxies == nullptr)
					m_gpu_articulation_link_proxies.reset(new GpuArticulationLinkProxies(*m_gpu_articulation_force_aba, m_config));
				if (!m_gpu_articulation_midpoint->Upload(m_gpu->m_job, articulation_upload))
					throw std::runtime_error("GPU articulation midpoint rejected a non-empty packed forest");
				m_gpu_articulation_link_proxies->Upload(m_gpu->m_job);

				articulation_output = m_gpu_articulation_midpoint->Output();
			}
			else if (m_gpu_articulation_midpoint != nullptr)
			{
				m_gpu_articulation_midpoint->Upload(m_gpu->m_job, articulation_upload);
				if (m_gpu_articulation_link_proxies != nullptr)
					m_gpu_articulation_link_proxies->Upload(m_gpu->m_job);
			}

			// Coupled topology depends on both preceding uploads and remains absent for rigid-only or articulation-only frames.
			if (m_coupled_constraints_active)
			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_constraint_upload_ms>(m_last_step_profile);
				if (m_gpu_articulation_force_aba == nullptr || m_gpu_articulation_link_proxies == nullptr || m_gpu_constraint_solver == nullptr)
					throw std::logic_error("Coupled constraint upload requires matching shared constraint and articulation resources");
				if (m_gpu_coupled_constraint_solver == nullptr)
					m_gpu_coupled_constraint_solver.reset(new GpuCoupledConstraintSolver(*m_gpu, *m_gpu_constraint_solver, *m_gpu_articulation_force_aba, *m_gpu_articulation_link_proxies, m_config));
				if (!m_gpu_coupled_constraint_solver->Upload(m_gpu->m_job, constraint_upload, articulation_upload))
					throw std::logic_error("GPU coupled constraint solver rejected active packed topology");
			}
			else if (m_gpu_coupled_constraint_solver != nullptr)
			{
				m_gpu_coupled_constraint_solver->Deactivate();
			}

			// Transient contact response exists only for frames containing shaped articulation links.
			if (m_coupled_contacts_active)
			{
				if (m_gpu_articulation_force_aba == nullptr || m_gpu_articulation_link_proxies == nullptr)
					throw std::logic_error("Coupled contact upload requires matching articulation resources");
				if (m_gpu_coupled_contact_solver == nullptr)
					m_gpu_coupled_contact_solver.reset(new GpuCoupledContactSolver(*m_gpu, *m_gpu_articulation_force_aba, *m_gpu_articulation_link_proxies, m_config));
				if (!m_gpu_coupled_contact_solver->Upload(m_gpu->m_job, articulation_upload))
					throw std::logic_error("GPU coupled contact solver rejected active packed topology");
			}
			else if (m_gpu_coupled_contact_solver != nullptr)
			{
				m_gpu_coupled_contact_solver->Deactivate();
			}

			// Allocate optional event storage only when the caller has requested collision records.
			auto const collect_collision_events = !bodies.empty() && static_cast<bool>(Collisions);
			auto const event_capacity = collect_collision_events ? m_config.max_collision_events : 0;
			auto const constraint_break_output = m_gpu_constraint_solver != nullptr
				? m_gpu_constraint_solver->BreakOutput()
				: GpuConstraintBreakOutput{};
			auto const coupled_failure_output = m_gpu_coupled_constraint_solver != nullptr
				? m_gpu_coupled_constraint_solver->FailureOutput()
				: GpuCoupledConstraintFailureOutput{};
			auto const capture_substep_state = !bodies.empty() || articulation_contacts_active;
			m_gpu_frame_output->BeginFrame(m_gpu->m_job, m_cache->RigidBodyCount(), event_capacity, input.m_substep_count, articulation_output, constraint_break_output, coupled_failure_output, capture_substep_state);

			// Record every substep with GPU-resident state, warm starts, and counters. Each recorded substep is submitted before the next one is recorded,
			// so the GPU starts executing early instead of waiting for the whole step. The queue's submit-to-execute latency is then hidden behind recording,
			// which shortens the wait for step completion by more than the extra list close and state restore costs.
			for (int substep_index = 0; substep_index != input.m_substep_count; ++substep_index)
			{
				// Submit the previous substep. The last substep is submitted with the readback by 'SubmitGpuJob'.
				if (substep_index != 0)
				{
					// Close this device interval before the prefix is submitted and its command list is reset.
					if (trace)
						trace->Stamp(m_gpu->m_job);

					// Keep each list's marker and timestamps balanced independently.
					pix_step.reset();
					FlushGpuJob(m_gpu->m_job, m_last_step_profile);
					pix_step.emplace(m_gpu->m_job.m_cmd_list.get(), 0xFF45BCF2, "Physics::Step");
					if (trace)
						trace->Stamp(m_gpu->m_job);
				}

				// Keep each internal integration pass distinct within the submission.
				auto pix_substep = pr::compute::pix::EventScope<ID3D12GraphicsCommandList>(m_gpu->m_job.m_cmd_list.get(), 0xFF7EB8E5, "Physics::Substep");
				pr::compute::pix::DetailMarker(m_gpu->m_job.m_cmd_list.get(), "substep=%d", substep_index);
				if (m_cache->BodyCount() != 0)
				{
					// Upload supplies the first substep's counters and working forces; later substeps restore both transient inputs.
					if (substep_index != 0)
					{
						m_gpu_integrator->ResetCounters(m_gpu->m_job);
						m_gpu_integrator->SeedWorkingForces(m_gpu->m_job, m_cache->BodyCount());
					}
					{
						auto profile_scope = ProfileScope<&Engine::StepProfile::m_external_forces_ms>(m_last_step_profile);
						auto const substep_time_s = input.m_time_s + static_cast<double>(dt) * substep_index;
						ApplyExternalForces(dt, substep_time_s, substep_index, input.m_substep_count);

						// Water goes last because its implicit response treats the other accumulated forces as part of the body's load.
						if (m_water_active)
							m_gpu_water->Apply(m_gpu->m_job, *m_gpu_integrator, *m_gpu_sort_and_sweep, m_cache->BroadphaseSortAxis(), m_gpu_collision_detector->Shapes().get(), dt, substep_time_s, substep_index + 1 == input.m_substep_count);
					}

					// Advance both independent prediction lanes before any shared collision or constraint work so every broadphase consumer sees current-substep poses.
					if (!bodies.empty())
					{
						auto profile_scope = ProfileScope<&Engine::StepProfile::m_integrate_ms>(m_last_step_profile);

						// Later substeps drift with the clamps written by the previous substep's Collide. The first substep has no such pass,
						// and uploaded poses or instance lists may have changed since the last frame, so its clamps are rebuilt from the current poses.
						if (m_gpu_world_contacts && substep_index == 0)
							RefreshDriftClamps(dt);

						Integrate(dt, m_gpu_world_contacts != nullptr);
					}

					if (!articulations.empty())
					{
						auto profile_scope = ProfileScope<&Engine::StepProfile::m_articulation_integrate_ms>(m_last_step_profile);
						m_gpu_articulation_midpoint->Integrate(m_gpu->m_job, dt, nullptr, m_gpu_integrator->Bodies().get());
						m_gpu_articulation_link_proxies->Refresh(m_gpu->m_job, *m_gpu_integrator, m_cache->BroadphaseSortAxis());
					}

					if (!bodies.empty() || articulation_contacts_active || m_coupled_constraints_active)
					{
						// Broadphase admits shaped proxies, while rigid-only consumers retain the caller-owned body prefix.
						if (!bodies.empty())
						{
							auto profile_scope = ProfileScope<&Engine::StepProfile::m_sleepwake_ms>(m_last_step_profile);
							SleepWake();
						}
						if (trace)
						{
							// Only steps with a collision lane have the four additional boundaries on each list.
							trace->m_collisions = true;
							trace->Stamp(m_gpu->m_job);
						}
						{
							auto profile_scope = ProfileScope<&Engine::StepProfile::m_broadphase_ms>(m_last_step_profile);
							BroadPhase(m_config.sleeping_enabled, constraint_upload.m_collision_exclusions.m_slots);
						}
						if (trace)
							trace->Stamp(m_gpu->m_job);

						{
							auto profile_scope = ProfileScope<&Engine::StepProfile::m_collide_ms>(m_last_step_profile);
							Collide(dt);
						}
						if (trace)
							trace->Stamp(m_gpu->m_job);

						{
							auto profile_scope = ProfileScope<&Engine::StepProfile::m_resolve_ms>(m_last_step_profile);
							Resolve(dt, substep_index);
						}
						if (trace)
							trace->Stamp(m_gpu->m_job);

						// The final normal solve supplies next frame's admission without adding a CPU-visible GPU wait.
						if (substep_index == input.m_substep_count - 1 && selective_capacity != 0)
						{
							// Score the final contacts against the corrected poses.
							m_gpu_selective_refresher->DetectNeed(m_gpu->m_job, m_cache->RigidBodyCount(), m_config.max_collision_pairs, m_config.selective_refresh_contact_limit,
								m_gpu_integrator->Counters().get(), m_gpu_collision_detector->Contacts().get(),
								m_gpu_collision_detector->ResolveDispatchArgs().get(), m_gpu_integrator->Bodies().get(),
								m_gpu_frame_output->OutputResource());
						}

						// Publish the main coupled solve before selective passes recompile rows against the corrected articulation configuration.
						if (m_coupled_constraints_active || m_coupled_contacts_active)
							m_gpu_articulation_link_proxies->Refresh(m_gpu->m_job, *m_gpu_integrator, m_cache->BroadphaseSortAxis());
						{
							auto profile_scope = ProfileScope<&Engine::StepProfile::m_selective_ms>(m_last_step_profile);
							if (selective_capacity != 0 && m_selective_refresh_hold_steps != 0)
								SelectiveRefresh(dt, substep_index, selective_capacity);
						}
						{
							auto profile_scope = ProfileScope<&Engine::StepProfile::m_sleepupdate_ms>(m_last_step_profile);
							if (!bodies.empty())
								SleepUpdate(dt);
						}

						// Preserve raw capacity counters and resolved collision records before transient buffers are reused.
						if (!bodies.empty() || articulation_contacts_active)
							CaptureSubstepOutput(substep_index, input.m_substep_count, collect_collision_events);
					}
				}
			}

			// ReadBody -> read back body dynamics and contact data
			// Keep the diagnostic timestamp copy outside the frame-output interval.
			if (trace)
				trace->Stamp(m_gpu->m_job);

			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_readback_ms>(m_last_step_profile);
				auto pix_readback = pr::compute::pix::EventScope<ID3D12GraphicsCommandList>(m_gpu->m_job.m_cmd_list.get(), 0xFF45BCF2, "Physics::Readback");
				Readback(*m_pending_step.m_buffers, articulation_output, true);
			}
			if (trace)
				trace->Resolve(m_gpu->m_job);

			// Report the production features, not diagnostic storage.
			UpdateFeatureResourceStats(true);

		}

		// Submit all GPU work for this step without waiting so callers can overlap other CPU work.
		m_pending_step.m_run = SubmitGpuJob(m_gpu->m_job, m_last_step_profile);
		m_pending_step.m_submitted = true;
	}

	// Complete a previously-begun step and unpack the GPU results into the caller-owned bodies.
	void Engine::CompleteStep()
	{
		if (!m_pending_step.m_active)
			throw std::runtime_error("Engine::CompleteStep called without a pending step");

		if (!m_pending_step.m_submitted)
		{
			m_pending_step.Clear();
			return;
		}

		try
		{
			// Preserve the pending frame if waiting, notification, or recording reset fails.
			CompleteGpuJob(m_gpu->m_job, m_pending_step.m_run, m_last_step_profile);
		}
		catch (...)
		{
			// Completion failure cannot be treated as a reusable recording or as safely retired GPU work.
			m_gpu->m_job.Stop();
			throw;
		}

		// Publish the water diagnostics and GPU time read back by this step.
		if (m_gpu_water)
		{
			m_gpu_water->CompleteStep();
			m_last_step_profile.m_water_gpu_ms = m_gpu_water->GpuTimeMs();
		}

		// Unpack the results back into the caller-owned bodies.
		auto output_committed = false;
		try
		{
			m_last_feature_stats.m_frame_output.m_readback_bytes = GpuFrameOutput::TransferredBytes(m_pending_step.m_buffers->rb_output);
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_unpack_ms>(m_last_step_profile);
			Unpack(
				*m_pending_step.m_buffers,
				m_pending_step.m_bodies,
				m_pending_step.m_articulations,
				m_pending_step.m_articulation_ranges,
				m_pending_step.m_constraints,
				m_pending_step.m_substep_seconds,
				m_pending_step.m_elapsed_seconds,
				output_committed
			);
			auto const& header = GpuFrameOutput::Header(m_pending_step.m_buffers->rb_output);
			m_selective_refresh_hold_steps = header.selective_refresh_needed != 0 ? 4 : std::max(0, m_selective_refresh_hold_steps - 1);

			// Wake the sleeping trees that the wind pushed beyond the sleep threshold. The next frame packs them awake, with gravity.
			if (m_gpu_water)
			{
				auto const woken = m_gpu_water->WindWakes();
				for (auto* articulation : m_pending_step.m_articulations)
				{
					if (articulation->Sleeping() && std::ranges::find(woken, articulation) != woken.end())
						articulation->Wake();
				}
			}
		}
		catch (...)
		{
			if (m_gpu_constraint_solver != nullptr)
				m_gpu_constraint_solver->InvalidateRuntimeState();

			// A rejected gathered result cannot retain contact impulses derived from simulation state that never became caller-visible.
			if (!output_committed)
			{
				m_gpu_resolver->InvalidateWarmStart();
				m_gpu_selective_resolver->InvalidateWarmStart();
				m_pending_step.RestoreRejectedSleepState();
			}

			m_pending_step.Clear();
			throw;
		}

		m_pending_step.Clear();
	}

	// Report whether completion can still be retried or abandoned after a native exception.
	bool Engine::StepPending() const
	{
		return m_pending_step.m_active;
	}

	// Retire GPU work under caller control before releasing any pending allocation or body references.
	HRESULT Engine::TryClose(DWORD timeout) noexcept
	{
		// A failed wait retains the complete frame, including allocations referenced by queued commands.
		auto const result = m_gpu->m_job.TryClose(timeout);
		if (result != S_OK)
			return result;

		// Terminal closure does not publish or mutate caller-owned simulation state.
		m_pending_step.Clear();
		return S_OK;
	}

	// Report whether the engine is restricted to retrying closure.
	bool Engine::Closing() const
	{
		// The job owns the terminal submission state.
		return m_gpu->m_job.m_closing;
	}

	// Explicitly initialise missing sleep islands for newly-created sleeping bodies.
	void Engine::UpdateSleepIslands(std::span<RigidBody*> rigid_bodies)
	{
		// Maintenance must not reopen an engine stopped by an earlier failure.
		if (Closing())
			throw std::runtime_error("Engine::UpdateSleepIslands cannot run after closure has started");

		if (m_pending_step.m_active)
			throw std::runtime_error("Engine::UpdateSleepIslands cannot run while a step is pending");

		if (rigid_bodies.empty())
			return;

		// Collision-only updates use the same final rigid-body slot for the owned terrain endpoint.
		if (m_gpu_world_contacts)
		{
			// No step is pending. Reuse its pointer storage, including room for the owned endpoint.
			auto& terrain_bodies = m_pending_step.m_bodies;
			terrain_bodies.reserve(rigid_bodies.size() + 1);
			terrain_bodies.assign(rigid_bodies.begin(), rigid_bodies.end());
			terrain_bodies.push_back(&m_gpu_world_contacts->m_endpoint);
			rigid_bodies = terrain_bodies;
		}

		// Start diagnostics for this collision-only update.
		m_last_step_profile = {};
		m_last_collision_stats = {};

		GpuBuffers buffers;
		buffers.emit_collisions = false;

		// A recording failure stops the engine; explicit closure owns any already submitted work.
		try
		{
			{
				// Rebuild the staging state from the caller-owned bodies. Bodies that are already sleeping but have no island id are deliberately
				// left out of the uploaded island list; the GPU contact graph below creates their first transient ids.
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_new_frame_ms>(m_last_step_profile);
				m_cache->NewFrame();
			}
			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_pack_ms>(m_last_step_profile);
				Pack(rigid_bodies);
			}
			{
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_upload_ms>(m_last_step_profile);
				Upload(false);
			}
			m_gpu_frame_output->BeginFrame(m_gpu->m_job, m_cache->RigidBodyCount(), 0, 1);
			{
				// A zero-length integrate pass updates the GPU AABBs from the current transforms without advancing the simulation.
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_integrate_ms>(m_last_step_profile);
				Integrate(0.0f, false);
			}
			{
				// Run the same broadphase, narrowphase, and sleep-update graph as a normal frame, but with
				// sleeping-pair filtering disabled so sleeping/sleeping contacts are visible while the initial islands are being built.
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_sleepupdate_ms>(m_last_step_profile);
				BroadPhase(false);
				Collide(0.0f);
				SleepUpdate(0.0f);
			}
			CaptureSubstepOutput(0, 1, false);
			{
				// Retained constraint diagnostics belong to the preceding simulation frame, not this rigid-only maintenance layout.
				auto profile_scope = ProfileScope<&Engine::StepProfile::m_readback_ms>(m_last_step_profile);
				Readback(buffers, GpuArticulationMidpointOutput{}, false);
			}

			// Submit only the complete maintenance frame; wait and observer failures belong to the same fail-stop boundary.
			RunGpuJob(m_gpu->m_job, m_last_step_profile);
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_unpack_ms>(m_last_step_profile);
			auto output_committed = false;
			Unpack(buffers, rigid_bodies, {}, {}, nullptr, 0.0f, 0.0f, output_committed);
		}
		catch (...)
		{
			// Never execute a partial maintenance recording during exception unwinding.
			m_gpu->m_job.Stop();
			throw;
		}

	}

	// Pack the body data into GPU buffers for the current frame.
	void Engine::WakeLeftSleepIslands(std::span<RigidBody*> rigid_bodies)
	{
		// Collect and clear the islands that bodies left. Few bodies change motion type per step, so a linear search is enough.
		auto& left_island_ids = m_cache->m_packing.m_left_islands;
		left_island_ids.clear();
		for (auto* body : rigid_bodies)
		{
			// Record each island once
			auto& left_id = body->m_sleep.m_left_island_id;
			if (left_id < 0)
				continue;

			if (std::ranges::find(left_island_ids, left_id) == left_island_ids.end())
				left_island_ids.push_back(left_id);

			left_id = -1;
		}
		if (left_island_ids.empty())
			return;

		// Wake every body still asleep in one of those islands
		for (auto* body : rigid_bodies)
		{
			// Bodies outside a sleeping island keep their state
			if (!body->Sleeping() || body->m_sleep.m_island_id < 0)
				continue;

			if (std::ranges::find(left_island_ids, body->m_sleep.m_island_id) != left_island_ids.end())
				body->Wake();
		}
	}

	void Engine::Pack(std::span<RigidBody*> rigid_bodies)
	{
		for (auto body : rigid_bodies)
		{
			// Populate the shape cache
			auto shape_id = m_cache->m_shape_cache.GetOrAdd(body->Shape());

			// Clear prior-frame collision state only in detached staging so a rejected mixed frame cannot mutate caller-owned bodies.
			auto dyn = PackDynamics(*body, shape_id);
			dyn.state_flags = static_cast<uint32_t>(SetBits(static_cast<ERigidBodyStateFlags>(dyn.state_flags), ERigidBodyStateFlags::Collided, false));
			m_cache->CountMovingBody(*body);
			m_cache->PackSleepIsland(*body, dyn, m_cache->BodyCount());
			m_cache->AddBroadphaseSortSample(dyn);
			m_cache->m_rb_dynamics.push_back(dyn);
		}
		m_cache->FinaliseSleepIslands();
		m_cache->FinaliseBroadphaseSortAxis();
		m_cache->FinaliseRigidBodyPack();
	}

	// Upload staged body data and retain immutable forces only when later internal substeps need them.
	void Engine::Upload(bool retain_frame_forces)
	{
		m_gpu_integrator->Upload(m_gpu->m_job, m_cache->m_rb_dynamics, retain_frame_forces);
		m_gpu_sleep_manager->Upload(m_gpu->m_job, m_cache->m_sleep_islands, m_cache->m_sleep_island_members);

		// Prepare world-surface plans and terrain timestamps against the packed shape indices.
		if (m_gpu_world_contacts)
		{
			// The culling choice is read when this frame's dispatches are recorded.
			m_gpu_world_contacts->m_cull_terrain = m_config.terrain_block_culling;
			m_gpu_world_contacts->Upload(m_gpu->m_job, m_cache->m_shape_cache, m_cache->m_rb_dynamics, std::max(1, m_last_step_profile.m_substep_count), m_config.world_collision_layer, m_config.world_collision_mask);
		}

		// The broadphase reads shape data to expand compound bodies into their convex leaves, so shapes
		// must be resident before the sweep rather than only before the narrowphase.
		m_gpu_collision_detector->UploadShapes(m_gpu->m_job, m_cache->m_shape_cache);
	}

	// Apply user-supplied GPU forces before one internal substep.
	void Engine::ApplyExternalForces(float dt, double time_s, int substep_index, int substep_count)
	{
		if (!ExternalForces)
			return;

		auto bodies = m_gpu_integrator->Bodies();
		auto args = ExternalForceArgs{
			.m_job = m_gpu->m_job,
			.m_bodies = bodies.get(),
			.m_body_count = m_cache->BodyCount(),
			.m_rigid_body_count = m_cache->RigidBodyCount(),
			.m_dt = dt,
			.m_time_s = time_s,
			.m_substep_index = substep_index,
			.m_substep_count = substep_count,
		};
		ExternalForces(*this, args);
	}

	// Resolve a stable articulation link to its hidden body index while a frame's force targets are live.
	int Engine::ArticulationLinkStepIndex(ArticulationId articulation_id, LinkHandle link) const
	{
		if (!m_pending_step.m_active)
			throw std::logic_error("Articulation link step indices are only available during a pending engine step");

		auto const& indices = m_cache->m_packing.m_forest.m_indices;
		auto const iter = indices.find(articulation_id.m_value);
		if (iter == indices.end() || iter->second >= isize(m_pending_step.m_articulation_ranges))
			return -1;

		auto const range_index = iter->second;
		auto const& range = m_pending_step.m_articulation_ranges[range_index];
		auto const* articulation = m_pending_step.m_articulations[range_index];
		if (link.m_index >= static_cast<uint32_t>(range.m_link_count) || articulation->LinkAt(static_cast<int>(link.m_index)) != link)
			throw std::invalid_argument("Articulation link handle does not belong to the resolved tree");

		return range.m_proxy_body_offset + static_cast<int>(link.m_index);
	}

	// Apply forces, evolve body dynamics forward in time, and generate AABBs for broadphase.
	// 'drift_clamped' applies the world-contact drift clamps, which must have been written for this 'dt' from the current poses.
	void Engine::Integrate(float dt, bool drift_clamped)
	{
		auto body_count = m_cache->RigidBodyCount();
		auto clamps = GpuIntegrator::DriftClamps{};
		if (drift_clamped)
		{
			clamps = GpuIntegrator::DriftClamps{
				.m_ranges = m_gpu_world_contacts->DriftClampRanges(),
				.m_planes = m_gpu_world_contacts->DriftClamps(),
				.m_body_count = m_gpu_world_contacts->DriftClampBodyCount(),
				.m_modes = m_gpu_world_contacts->DriftClampModes(),
			};
		}
		m_gpu_integrator->Integrate(m_gpu->m_job, body_count, dt, m_cache->BroadphaseSortAxis(), clamps, m_gpu_collision_detector->Shapes().get());

		if constexpr (PR_PHYSICS_DIAGNOSTICS)
		{
			//DbgPhysics(*this).ReadbackIntegrate(body_count);
		}
	}

	// Mark sleeping islands disturbed by awake dynamic or moving kinematic bodies before broadphase filtering.
	void Engine::SleepWake()
	{
		auto body_count = m_cache->RigidBodyCount();
		auto island_count = m_cache->SleepIslandCount();
		auto bodies = m_gpu_integrator->Bodies();
		auto aabb_box = m_gpu_integrator->AABBBoxes();
		m_gpu_sleep_manager->SleepWake(m_gpu->m_job, body_count, island_count, bodies, aabb_box);
	}

	// Broadphase collision detection with optional connected-body pair suppression.
	void Engine::BroadPhase(bool sleeping_enabled, std::span<GpuCollisionExclusion const> collision_exclusions)
	{
		auto body_count = m_cache->BodyCount();

		// GPU broadphase is only useful when GPU detect will consume the pairs
		auto counters = m_gpu_integrator->Counters();
		auto aabb_sort = m_gpu_integrator->AABBSortAxis();
		auto aabb_idx = m_gpu_integrator->AABBBodyIndices();
		auto aabb_box = m_gpu_integrator->AABBBoxes();
		auto bodies = m_gpu_integrator->Bodies();
		auto sleep_islands = m_gpu_sleep_manager->SleepIslands();
		auto sleep_island_count = m_cache->SleepIslandCount();
		auto shapes = m_gpu_collision_detector->Shapes();
		if (body_count != 0)
			m_gpu_sort_and_sweep->SortProjections(m_gpu->m_job, 2 * body_count, aabb_sort, aabb_idx);
		m_gpu_sort_and_sweep->Sweep(m_gpu->m_job, body_count, m_config.max_collision_pairs, counters, aabb_idx, aabb_box, bodies, shapes, sleep_island_count, sleep_islands, sleeping_enabled, collision_exclusions);

		if constexpr (PR_PHYSICS_DIAGNOSTICS)
		{
			//DbgPhysics(*this).ReadbackSweep(counters);
		}
	}

	// Narrow phase collision detection to generate contact points. 'dt' is the duration of the next integration drift; world contacts use it
	// to write drift clamps for surfaces that bodies would cross within it. Zero clears the drift clamps.
	void Engine::Collide(float dt)
	{
		auto counters = m_gpu_integrator->Counters();
		auto dispatch = m_gpu_sort_and_sweep->CDDispatchArgs();
		auto col_pairs = m_gpu_sort_and_sweep->CollisionPairs();
		m_gpu_collision_detector->DetectCollisions(m_gpu->m_job, m_config.max_collision_pairs, m_config.max_collision_pairs, dispatch, col_pairs, counters, m_cache->m_shape_cache);

		// Append world constraints before the shared solver reads the final contact count and dispatch.
		if (m_gpu_world_contacts)
			m_gpu_world_contacts->Collide(m_gpu->m_job, dt, m_cache->RigidBodyCount() - 1, m_config.max_collision_pairs, m_config.sleeping_enabled, m_cache->SleepIslandCount(), m_gpu_sleep_manager->SleepIslands().get(),
				m_gpu_integrator->Bodies().get(), m_gpu_collision_detector->Shapes().get(), m_gpu_collision_detector->Contacts().get(), counters.get(), m_gpu_collision_detector->ResolveDispatchArgs().get());

		if constexpr (PR_PHYSICS_DIAGNOSTICS)
		{
			//DbgPhysics(*this).ReadbackCollide(counters);
		}
	}

	// Write world-contact drift clamps for an integration drift of 'dt' seconds from the current poses, without generating contacts.
	void Engine::RefreshDriftClamps(float dt)
	{
		m_gpu_world_contacts->RefreshDriftClamps(m_gpu->m_job, dt, m_cache->RigidBodyCount() - 1, m_config.max_collision_pairs, m_config.sleeping_enabled, m_cache->SleepIslandCount(), m_gpu_sleep_manager->SleepIslands().get(),
			m_gpu_integrator->Bodies().get(), m_gpu_collision_detector->Shapes().get(), m_gpu_collision_detector->Contacts().get(), m_gpu_integrator->Counters().get());
	}

	// Apply impulses to resolve collisions and update body dynamics.
	void Engine::Resolve(float dt, int substep_index)
	{
		auto body_count = m_cache->BodyCount();
		auto rigid_body_count = m_cache->RigidBodyCount();

		auto counters = m_gpu_integrator->Counters();
		auto dispatch = m_gpu_collision_detector->ResolveDispatchArgs();
		auto contacts = m_gpu_collision_detector->Contacts();
		auto bodies = m_gpu_integrator->Bodies();
		if (pr::compute::pix::DetailEnabled())
		{
			// Retain this substep's actual counters and indirect dimensions before transient buffers are reused.
			// Only the existing CompleteStep fence makes these bytes CPU-visible; no shader or dispatch arguments change.
			auto& job = m_gpu->m_job;
			auto detail = pr::compute::pix::DetailScope(job.m_cmd_list.get(), "Physics::DiagnosticCountsCopy");
			auto const counter_state = job.m_cmd_list.ResState(counters.get()).Mip0State();
			auto const dispatch_state = job.m_cmd_list.ResState(dispatch.get()).Mip0State();
			auto allocation = job.m_readback.Alloc(sizeof(GpuCollisionCounters) + sizeof(D3D12_DISPATCH_ARGUMENTS), alignof(GpuCollisionCounters));
			job.m_barriers.Transition(counters.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
			job.m_barriers.Transition(dispatch.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
			job.m_barriers.Commit();
			job.m_cmd_list.CopyBufferRegion(allocation.m_res, allocation.m_ofs, counters.get(), 0, sizeof(GpuCollisionCounters));
			job.m_cmd_list.CopyBufferRegion(allocation.m_res, allocation.m_ofs + sizeof(GpuCollisionCounters), dispatch.get(), 0, sizeof(D3D12_DISPATCH_ARGUMENTS));
			job.m_barriers.Transition(counters.get(), counter_state);
			job.m_barriers.Transition(dispatch.get(), dispatch_state);
			job.m_barriers.Commit();
			assert(substep_index == isize(m_pending_step.m_buffers->pix_resolve_counts));
			m_pending_step.m_buffers->pix_resolve_counts.push_back(std::move(allocation));
		}
		auto* constraint_solver = m_constraints_active ? m_gpu_constraint_solver.get() : nullptr;
		auto* coupled_constraint_solver = m_coupled_constraints_active ? m_gpu_coupled_constraint_solver.get() : nullptr;
		auto* coupled_contact_solver = m_coupled_contacts_active ? m_gpu_coupled_contact_solver.get() : nullptr;
		m_gpu_resolver->m_colour_sweep = ColourSweepFor(m_config, std::min(m_config.max_collision_pairs, m_colour_sweep_contact_estimate));
		m_gpu_resolver->Resolve(m_gpu->m_job, dt, body_count, rigid_body_count, m_config.max_collision_pairs, dispatch, counters, contacts, bodies, m_materials->span(), 1.0f, -1, -1, 1.0f, false, constraint_solver, coupled_constraint_solver, coupled_contact_solver, false, substep_index);
		switch (m_gpu_resolver->m_colour_sweep)
		{
			case EColourSweep::PerColour:
			{
				// The pending frame owns these allocations; they are read only after its existing completion wait.
				auto occupied_colours = m_gpu->m_job.m_readback.Alloc(sizeof(uint32_t), alignof(uint32_t));
				m_gpu_resolver->CopyOccupiedColours(m_gpu->m_job, occupied_colours);
				m_pending_step.m_buffers->occupied_colours.push_back(std::move(occupied_colours));
				break;
			}
			case EColourSweep::Fused:
			{
				break;
			}
			default:
			{
				throw std::logic_error("Unknown contact colour sweep");
			}
		}
		if (m_gpu_constraint_solver != nullptr)
			m_gpu_constraint_solver->DetectBreakage(m_gpu->m_job, dt, substep_index, body_count, bodies);

		if constexpr (PR_PHYSICS_DIAGNOSTICS)
		{
			//DbgPhysics(*this).ReadbackResolve(body_count, bodies);
		}
	}

	// Extra narrowphase/resolve passes over problematic contacts.
	void Engine::SelectiveRefresh(float dt, int substep_index, int capacity)
	{
		// The selective pass is intended for local residual stack cleanup. Large body counts or dense contact graphs usually mean the compact
		// set is broad enough that a full substep is the right tool, so avoid paying the extra GPU passes by default. Contact stats are from
		// the previous frame because the current counters stay GPU-resident until readback.
		if (m_config.selective_refresh_contact_limit > 0 && m_selective_refresh_previous_contact_count > m_config.selective_refresh_contact_limit)
			return;

		// Seed the first pass with the full solve's contacts.
		auto const body_count = m_cache->RigidBodyCount();
		auto const pass_count = m_config.selective_refresh_passes;
		auto const full_max_pairs = m_config.max_collision_pairs;
		auto full_counters = m_gpu_integrator->Counters();
		auto full_pairs = m_gpu_sort_and_sweep->CollisionPairs();
		auto full_pair_dispatch = m_gpu_sort_and_sweep->CDDispatchArgs();
		auto bodies = m_gpu_integrator->Bodies();
		auto source_counters = full_counters;
		auto source_contacts = m_gpu_collision_detector->Contacts();
		auto source_dispatch = m_gpu_collision_detector->ResolveDispatchArgs();
		auto source_max_contacts = full_max_pairs;
		auto solver_iterations = m_config.selective_refresh_solver_iterations;
		auto* constraint_solver = m_constraints_active ? m_gpu_constraint_solver.get() : nullptr;
		auto* coupled_constraint_solver = m_coupled_constraints_active ? m_gpu_coupled_constraint_solver.get() : nullptr;
		if (m_config.selective_refresh_adaptive_body_limit > 0 && body_count <= m_config.selective_refresh_adaptive_body_limit)
			solver_iterations = std::max(solver_iterations, m_config.selective_refresh_adaptive_solver_iterations);

		for (int pass = 0; pass != pass_count; ++pass)
		{
			// Each pass scores the contacts produced by the previous resolve, then refreshes
			// narrowphase only for nearby pairs that share those problem bodies.
			++m_last_step_profile.m_selective_refresh_pass_count;
			auto& work_set = m_gpu_selective_refresher->BuildWorkSet(
				m_gpu->m_job,
				pass,
				body_count,
				capacity,
				source_max_contacts,
				full_max_pairs,
				source_counters,
				source_contacts,
				source_dispatch,
				full_pair_dispatch,
				full_counters,
				full_pairs,
				bodies);

			// Keep the active bound independent of larger buffers retained from a previous configuration.
			m_gpu_selective_resolver->m_colour_sweep = ColourSweepFor(m_config, std::min(capacity, m_colour_sweep_contact_estimate));
			m_gpu_collision_detector->DetectCollisions(
				m_gpu->m_job,
				capacity,
				capacity,
				work_set.m_cd_dispatch,
				work_set.m_pairs,
				work_set.m_counters,
				work_set.m_contacts,
				work_set.m_resolve_dispatch,
				m_cache->m_shape_cache);

			m_gpu_selective_resolver->Resolve(
				m_gpu->m_job,
				dt,
				body_count,
				body_count,
				capacity,
				work_set.m_resolve_dispatch,
				work_set.m_counters,
				work_set.m_contacts,
				bodies,
				m_materials->span(),
				m_config.selective_refresh_bias_scale,
				solver_iterations,
				m_config.selective_refresh_position_iterations,
				m_config.selective_refresh_restitution_scale,
				m_config.selective_refresh_resolve_support_only,
				constraint_solver,
				coupled_constraint_solver,
				nullptr,
				true,
				substep_index);
			if (m_gpu_constraint_solver != nullptr)
				m_gpu_constraint_solver->DetectBreakage(m_gpu->m_job, dt, substep_index, body_count, bodies);

			// Each continuation may change generalized coordinates, so the next pass must consume current link frames.
			if (coupled_constraint_solver != nullptr)
				m_gpu_articulation_link_proxies->Refresh(m_gpu->m_job, *m_gpu_integrator, m_cache->BroadphaseSortAxis());

			source_counters = work_set.m_counters;
			source_contacts = work_set.m_contacts;
			source_dispatch = work_set.m_resolve_dispatch;
			source_max_contacts = capacity;
		}
	}

	// Persist wake-ups and update sleep state after collision resolution.
	void Engine::SleepUpdate(float dt)
	{
		auto body_count = m_cache->RigidBodyCount();
		auto island_count = m_cache->SleepIslandCount();
		auto bodies = m_gpu_integrator->Bodies();
		auto counters = m_gpu_integrator->Counters();
		auto contacts = m_gpu_collision_detector->Contacts();
		auto contact_dispatch = m_gpu_collision_detector->ResolveDispatchArgs();
		m_gpu_sleep_manager->SleepUpdate(m_gpu->m_job, dt, body_count, island_count, m_config.max_collision_pairs, counters, contacts, contact_dispatch, bodies);
	}

	// Append aggregate counters and optional collision records for one completed GPU substep.
	void Engine::CaptureSubstepOutput(int substep_index, int substep_count, bool collect_events)
	{
		auto counters = m_gpu_integrator->Counters();
		auto contacts = m_gpu_collision_detector->Contacts();
		auto contact_order = m_gpu_resolver->ContactOrder();
		auto contact_dispatch = m_gpu_collision_detector->ResolveDispatchArgs();
		auto bodies = m_gpu_integrator->Bodies();
		m_gpu_frame_output->CaptureSubstep(
			m_gpu->m_job,
			m_config.max_collision_pairs,
			m_config.max_collision_pairs,
			substep_index,
			substep_count,
			collect_events,
			m_coupled_contacts_active,
			counters.get(),
			contacts.get(),
			contact_order,
			contact_dispatch.get(),
			bodies.get());
	}

	// Gather selected output in one readback allocation, skipping unused event ranges on the GPU.
	void Engine::Readback(GpuBuffers& buffers, GpuArticulationMidpointOutput const& articulations, bool include_constraints)
	{
		auto body_count = m_cache->RigidBodyCount();
		auto bodies = m_gpu_integrator->Bodies();
		auto const constraint_break_output = include_constraints && m_gpu_constraint_solver != nullptr
			? m_gpu_constraint_solver->BreakOutput()
			: GpuConstraintBreakOutput{};
		auto const coupled_failure_output = include_constraints && m_gpu_coupled_constraint_solver != nullptr
			? m_gpu_coupled_constraint_solver->FailureOutput()
			: GpuCoupledConstraintFailureOutput{};
		buffers.read_collision_events = buffers.emit_collisions && static_cast<bool>(Collisions);
		auto const proxy_count = articulations.m_articulation_count != 0 ? m_cache->BodyCount() - body_count : 0;
		auto* constraint_state = include_constraints && m_gpu_constraint_solver != nullptr ? m_gpu_constraint_solver->FrameState() : nullptr;
		buffers.rb_output = m_gpu_frame_output->GatherAndReadback(m_gpu->m_job, body_count, bodies.get(), articulations, constraint_break_output, coupled_failure_output, proxy_count, constraint_state);

		// Retain world-contact failure status for validation before any caller-owned body state is published.
		if (m_gpu_world_contacts)
			buffers.rb_terrain = m_gpu_world_contacts->Readback(m_gpu->m_job);

		// Count the gathered frame-output readback independently of optional terrain status.
		++m_last_step_profile.m_readback_copy_count;
	}

	// Validate the complete gathered frame before publishing rigid or articulation state, and report when rollback is no longer safe.
	void Engine::Unpack(GpuBuffers const& buffers, std::span<RigidBody*> rigid_bodies, std::span<Articulation*> articulations, std::span<PendingStep::ArticulationOutputRange const> articulation_ranges, ConstraintSet const* constraints, float articulation_substep_seconds, float articulation_elapsed_seconds, bool& output_committed)
	{
		output_committed = false;

		// Reject invalid world geometry or exhausted contact storage before committing the frame's detached outputs.
		if (m_gpu_world_contacts)
		{
			auto const* status = buffers.rb_terrain.ptr<uint32_t>();
			m_last_step_profile.m_terrain_gpu_ms = m_gpu_world_contacts->GpuTimeMs();
			m_last_step_profile.m_terrain_cull_units_tested = s_cast<int>(status[6]);
			m_last_step_profile.m_terrain_cull_units_culled = s_cast<int>(status[7]);
			if (status[0] != 0)
			{
				// Name the producing geometry/query stage so an invariant failure is investigated at its source.
				auto source = [&]() -> char const*
				{
					switch (status[1])
					{
						case 1: { return "predicted body/leaf bounds are non-finite"; }
						case 2: { return "body/leaf exceeds the configured terrain query domain"; }
						case 3: { return "terrain evaluator rejected its query"; }
						case 4: { return "surface-sample contact arithmetic is not representable"; }
						case 5: { return "contact normal-group storage is exhausted"; }
						default: { throw std::runtime_error("Invalid world-contact failure record"); }
					}
				};
				throw std::runtime_error(std::format("World contact generation: {}; body={}, shape={}, sample={}, detail={}, flags={}", source(), status[2], status[3], status[4], status[5], status[0]));
			}
		}

		// Validate the remaining body and constraint outputs before publishing state.
		auto body_count = m_cache->RigidBodyCount();
		auto max_contacts = m_config.max_collision_pairs;
		if (constraints != nullptr &&
			(constraints->TopologyRevision() != m_pending_step.m_constraint_topology_revision ||
			 constraints->ParameterRevision() != m_pending_step.m_constraint_parameter_revision))
			throw std::runtime_error("Constraint topology or parameters changed while an Engine step was pending");

		auto const& output_header = GpuFrameOutput::Header(buffers.rb_output);
		// PIX diagnostics consume the existing completed readback; these are frame maxima, not individual substep counts.
		pr::compute::pix::CompletedDetailMarker("Physics::Completed engine=%p time_s=%.9f max_pairs=%u max_contacts=%u substeps=%u",
			this, buffers.pix_time_s, output_header.max_pair_count, output_header.max_contact_count, output_header.substep_count);
		for (int substep = 0; substep != isize(buffers.pix_resolve_counts); ++substep)
		{
			// Correlate completed GPU-authored work with the matching recorded substep, not the next submitted step.
			// The allocation contains two different records, not an array of either record type.
			auto const* bytes = buffers.pix_resolve_counts[substep].ptr<std::byte>();
			auto const* counts = reinterpret_cast<GpuCollisionCounters const*>(bytes);
			auto const* dispatch = reinterpret_cast<D3D12_DISPATCH_ARGUMENTS const*>(bytes + sizeof(GpuCollisionCounters));
			auto const sort_keys = std::min(counts->contact_count, m_config.max_collision_pairs);
			auto const tile_size = int(ContactSorter::TileSize);
			auto const sort_tiles = (sort_keys + tile_size - 1) / tile_size;
			pr::compute::pix::CompletedDetailMarker("Physics::ResolveCounts engine=%p time_s=%.9f substep=%d pairs=%d contacts=%d groups_x=%u groups_y=%u groups_z=%u sort_keys=%d sort_tiles=%d",
				this, buffers.pix_time_s, substep, counts->pair_count, counts->contact_count, dispatch->ThreadGroupCountX, dispatch->ThreadGroupCountY, dispatch->ThreadGroupCountZ, sort_keys, sort_tiles);
		}
		// Estimate the next head from all completed substeps. A spare colour accommodates small growth; the complete tail covers any larger growth.
		if (!buffers.occupied_colours.empty())
		{
			auto occupied = 0u;
			for (auto const& allocation : buffers.occupied_colours)
				occupied |= *allocation.ptr<uint32_t>();

			auto constexpr spare_colours = 1;
			m_gpu_resolver->m_colour_head = std::min(MaxColours, (32 - std::countl_zero(occupied)) + spare_colours);
		}

		// Estimate the next constraint colour head in the same way. The header holds all bits when no constraint state was copied, giving a full head.
		if (m_gpu_constraint_solver != nullptr)
		{
			auto constexpr spare_colours = 1;
			m_gpu_constraint_solver->SetColourHead(std::min(MaxColours, (32 - std::countl_zero(output_header.constraint_used_colours)) + spare_colours));
		}
		{
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_readback_access_ms>(m_last_step_profile);
			m_last_collision_stats = Engine::CollisionStats{
				.m_pair_count = output_header.max_pair_count,
				.m_contact_count = output_header.max_contact_count,
				.m_max_pairs = m_config.max_collision_pairs,
				.m_max_contacts = max_contacts,
				.m_event_count = output_header.event_count,
				.m_event_capacity = output_header.event_capacity,
				.m_pair_limit_substep = output_header.pair_limit_substep,
				.m_contact_limit_substep = output_header.contact_limit_substep,
				.m_event_overflow_substep = output_header.event_overflow_substep,
			};
			if (m_last_collision_stats.PairLimitReached())
			{
				m_last_feature_stats.m_failure = StepFailureStats{
					.m_reason = EStepFailure::CollisionPairCapacity,
					.m_substep_index = m_last_collision_stats.m_pair_limit_substep,
				};
			}
			else if (m_last_collision_stats.ContactLimitReached())
			{
				m_last_feature_stats.m_failure = StepFailureStats{
					.m_reason = EStepFailure::CollisionContactCapacity,
					.m_substep_index = m_last_collision_stats.m_contact_limit_substep,
				};
			}
			CheckCollisionCapacity(m_last_collision_stats);
		}

		// Validate every tree, identity, status, range, and scalar before any collision callback or caller-owned state mutation.
		auto& articulation_outputs = m_cache->m_results.m_trees;
		articulation_outputs.clear();
		{
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_articulation_unpack_ms>(m_last_step_profile);
			auto const output_articulations = GpuFrameOutput::Articulations(buffers.rb_output);
			auto const output_positions = GpuFrameOutput::Positions(buffers.rb_output);
			auto const output_velocities = GpuFrameOutput::Velocities(buffers.rb_output);
			auto const output_accelerations = GpuFrameOutput::Accelerations(buffers.rb_output);
			if (articulations.size() != articulation_ranges.size() || output_articulations.size() != articulations.size())
				throw std::runtime_error("GPU frame output articulation count does not match the pending forest");

			articulation_outputs.reserve(articulations.size());
			auto position_cursor = 0;
			auto velocity_cursor = 0;
			for (int articulation_index = 0; articulation_index != isize(articulations); ++articulation_index)
			{
				auto* articulation = articulations[articulation_index];
				auto const& range = articulation_ranges[articulation_index];
				auto const& gathered = output_articulations[articulation_index];
				auto const gathered_identity = static_cast<uint64_t>(gathered.identity_low) | (static_cast<uint64_t>(gathered.identity_high) << 32);
				if (articulation == nullptr || articulation->Id().m_value != range.m_identity || gathered_identity != range.m_identity)
					throw std::runtime_error(std::format("GPU frame output articulation identity mismatch at packed index {}", articulation_index));
				if (range.m_position_offset != position_cursor || range.m_velocity_offset != velocity_cursor ||
					!ArticulationOutputRangeValid(range.m_position_offset, range.m_position_count, output_positions.size()) ||
					!ArticulationOutputRangeValid(range.m_velocity_offset, range.m_velocity_count, output_velocities.size()) ||
					!ArticulationOutputRangeValid(range.m_velocity_offset, range.m_velocity_count, output_accelerations.size()))
					throw std::runtime_error(std::format("GPU frame output articulation range mismatch at packed index {}", articulation_index));
				if (gathered.status != GpuArticulationIntegrationStatus_Success)
				{
					m_last_feature_stats.m_failure = StepFailureStats{
						.m_reason = EStepFailure::ArticulationIntegration,
						.m_item_index = articulation_index,
						.m_status = gathered.status,
						.m_iteration_count = gathered.iteration_count,
						.m_identity = range.m_identity,
						.m_residual = gathered.residual,
					};
					throw std::runtime_error(std::format(
						"GPU articulation {} failed implicit-midpoint integration with {} status after {} iterations (residual {})",
						range.m_identity,
						ArticulationIntegrationStatusName(gathered.status),
						gathered.iteration_count,
						gathered.residual));
				}
				if (gathered.iteration_count < 0 || !std::isfinite(gathered.residual) || gathered.residual < 0.0f)
					throw std::runtime_error(std::format("GPU articulation {} returned invalid convergence diagnostics", range.m_identity));
				if ((gathered.sleeping != 0 && gathered.sleeping != 1) || (gathered.sleeping != 0 && !articulation->Sleeping()))
					throw std::runtime_error(std::format("GPU articulation {} returned an invalid whole-tree sleep state", range.m_identity));

				auto output = detail::ArticulationIntegrationOutput{
					.m_root_to_world = UnpackGpuTransform(gathered.root_to_world),
					.m_positions = output_positions.subspan(range.m_position_offset, range.m_position_count),
					.m_velocities = output_velocities.subspan(range.m_velocity_offset, range.m_velocity_count),
					.m_accelerations = output_accelerations.subspan(range.m_velocity_offset, range.m_velocity_count),
					.m_substep_seconds = articulation_substep_seconds,
				};
				detail::ValidateArticulationIntegrationOutput(*articulation, output);
				if (gathered.sleeping != 0 && std::ranges::any_of(output.m_velocities, [](float velocity)
					{
						return velocity != 0.0f;
					}))
					throw std::runtime_error(std::format("GPU articulation {} changed sleeping velocities without waking its tree", range.m_identity));

				articulation_outputs.push_back(output);
				position_cursor += range.m_position_count;
				velocity_cursor += range.m_velocity_count;
			}
			if (position_cursor != isize(output_positions) || velocity_cursor != isize(output_velocities) || velocity_cursor != isize(output_accelerations))
				throw std::runtime_error("GPU frame output generalized streams are not partitioned by the pending articulation forest");
		}

		// Arithmetic failures reject the frame before publishing any partial rigid solve or collision callback.
		if (output_header.constraint_failure_slot_plus_one != 0u)
		{
			if (constraints == nullptr || output_header.constraint_failure_slot_plus_one > constraints->SlotRange())
				throw std::runtime_error("GPU frame output returned an invalid failing constraint slot");

			auto const slot_index = static_cast<int>(output_header.constraint_failure_slot_plus_one - 1u);
			m_last_feature_stats.m_failure = StepFailureStats{
				.m_reason = EStepFailure::ConstraintNumerics,
				.m_item_index = slot_index,
				.m_status = static_cast<int>(ConstraintBlockFlags_NumericalFailure),
			};
			throw std::runtime_error(std::format("GPU constraint slot {} failed its numerical solve", slot_index));
		}

		// Validate every overload latch before any caller-owned body, articulation, or constraint state is changed.
		auto const constraint_break_states = GpuFrameOutput::ConstraintBreaks(buffers.rb_output);
		auto& constraint_break_events = m_cache->m_results.m_breaks;
		constraint_break_events.clear();
		if (!constraint_break_states.empty())
		{
			if (constraints == nullptr || constraint_break_states.size() != constraints->SlotRange())
				throw std::runtime_error("GPU frame output constraint-break slots do not match the pending constraint set");

			for (auto const [state, slot_index] : with_index(constraint_break_states))
			{
				if ((state.flags & ~GpuConstraintBreakFlags_Broken) != 0u)
					throw std::runtime_error("GPU frame output returned unknown constraint-break flags");
				if (!AllSet(state.flags, GpuConstraintBreakFlags_Broken))
					continue;
				if (!std::isfinite(state.peak_force) || state.peak_force < 0.0f ||
					!std::isfinite(state.peak_torque) || state.peak_torque < 0.0f ||
					state.substep_index < 0 || state.substep_index >= output_header.substep_count)
					throw std::runtime_error("GPU frame output returned invalid constraint-break diagnostics");

				auto const handle = ConstraintHandle{
					.m_index = s_cast<uint32_t>(slot_index),
					.m_generation = state.generation,
				};
				if (!constraints->Contains(handle))
					throw std::runtime_error("GPU frame output constraint-break generation does not match the pending constraint set");

				constraint_break_events.push_back(ConstraintBreakEvent{
					.m_constraint = handle,
					.m_force = state.peak_force,
					.m_torque = state.peak_torque,
					.m_substep_index = state.substep_index,
				});
			}
		}

		// Validate sparse coupled rejections before publication while retaining them as non-terminal solver diagnostics.
		auto& coupled_failure_events = m_cache->m_results.m_failures;
		coupled_failure_events.clear();
		auto const coupled_failure_states = GpuFrameOutput::CoupledFailures(buffers.rb_output);
		auto constexpr known_coupled_failure_flags =
			GpuCoupledConstraintFailure_Preconditioner |
			GpuCoupledConstraintFailure_NonFinite |
			GpuCoupledConstraintFailure_Topology |
			GpuCoupledConstraintFailure_Articulation |
			GpuCoupledConstraintFailure_Merit |
			GpuCoupledConstraintFailure_Projection;
		for (auto const [state, island_index] : with_index(coupled_failure_states))
		{
			if (state.substep_index < 0)
				continue;
			if (state.failure_flags == GpuCoupledConstraintFailure_None ||
				(state.failure_flags & ~known_coupled_failure_flags) != 0u ||
				state.status != GpuCoupledConstraintIslandStatus_Rejected ||
				state.substep_index >= output_header.substep_count ||
				(state.phase != GpuCoupledConstraintFailurePhase_Velocity && state.phase != GpuCoupledConstraintFailurePhase_Position) ||
				state.iteration_count <= 0 ||
				!(state.relaxation > 0.0f) || !std::isfinite(state.relaxation) ||
				(!std::isfinite(state.merit_change) && !AllSet(state.failure_flags, GpuCoupledConstraintFailure_NonFinite)))
				throw std::runtime_error("GPU frame output returned invalid coupled-constraint failure diagnostics");

			coupled_failure_events.push_back(CoupledConstraintFailureEvent{
				.m_failure_flags = state.failure_flags,
				.m_substep_index = state.substep_index,
				.m_phase = state.phase,
				.m_island_index = s_cast<int>(island_index),
				.m_iteration_count = state.iteration_count,
				.m_relaxation = state.relaxation,
				.m_merit_change = state.merit_change,
			});
		}
		std::ranges::sort(coupled_failure_events, {}, [](CoupledConstraintFailureEvent const& event)
		{
			return std::tuple{event.m_substep_index, event.m_phase, event.m_island_index};
		});
		if (!coupled_failure_events.empty())
		{
			auto const& failure = coupled_failure_events.front();
			m_last_feature_stats.m_failure = StepFailureStats{
				.m_reason = EStepFailure::CoupledConstraintNonConvergence,
				.m_substep_index = failure.m_substep_index,
				.m_item_index = failure.m_island_index,
				.m_status = s_cast<int>(failure.m_failure_flags),
				.m_iteration_count = failure.m_iteration_count,
				.m_identity = s_cast<uint64_t>(failure.m_island_index),
				.m_residual = failure.m_merit_change,
			};
		}

		auto const output_bodies = GpuFrameOutput::Bodies(buffers.rb_output);
		if (body_count != 0)
		{
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_body_readback_copy_ms>(m_last_step_profile);
			std::memcpy(m_cache->m_rb_dynamics.data(), output_bodies.data(), body_count * sizeof(GpuRigidBody));
		}

		// Before updating the bodies with new dynamics, raise the collision events
		auto const event_count = std::min(output_header.event_count, output_header.event_capacity);
		if (event_count != 0 && buffers.read_collision_events)
		{
			// Reuse the completed frame's host contact storage.
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_collision_events_ms>(m_last_step_profile);
			m_cache->m_contacts_cpu.clear();

			// Grow geometrically for small increases, but never reserve beyond this frame's event limit.
			auto const next_capacity = std::min(static_cast<size_t>(output_header.event_capacity), m_cache->m_contacts_cpu.capacity() * 2);
			if (static_cast<size_t>(event_count) > m_cache->m_contacts_cpu.capacity())
				m_cache->m_contacts_cpu.reserve(std::max(static_cast<size_t>(event_count), next_capacity));

			// Only the current event prefix is visible to observers.
			auto const events = GpuFrameOutput::Events(buffers.rb_output);
			for (int event_index = 0; event_index != event_count; ++event_index)
			{
				auto const& collision_event = events[event_index];

				// Report every field that identifies the producer, so one occurrence is enough to tell a stale slot from a bad contact.
				if (collision_event.body_idx_a < 0 || collision_event.body_idx_a >= body_count || collision_event.body_idx_b < 0 || collision_event.body_idx_b >= body_count || collision_event.frame_stamp != output_header.frame_stamp)
				{
					throw std::runtime_error(std::format(
						"GPU frame output returned an invalid collision endpoint: event={}/{} (capacity={}), bodies=({}, {}), body_count={}, substep={}/{}, contact_index={}, "
						"frame_stamp={} (header {}), feature={}, mat_ids=({}, {}), child_idx=({}, {}), contacts={} (max seen {}), overflow={}",
						event_index, event_count, output_header.event_capacity,
						collision_event.body_idx_a, collision_event.body_idx_b, body_count,
						collision_event.substep_index, output_header.substep_count, collision_event.contact_index,
						collision_event.frame_stamp, output_header.frame_stamp,
						collision_event.feature, collision_event.mat_id_a, collision_event.mat_id_b, collision_event.child_idx_a, collision_event.child_idx_b,
						output_header.final_counters.contact_count, output_header.max_contact_count, output_header.event_overflow));
				}

				m_cache->m_contacts_cpu.emplace_back(*rigid_bodies[collision_event.body_idx_a], *rigid_bodies[collision_event.body_idx_b], collision_event);
			}

			Collisions(*this, m_cache->m_contacts_cpu);
		}

		// Crossing this boundary mutates caller-owned simulation state, so later notification failures cannot trigger pre-submit rollback.
		output_committed = true;

		// Unpack the GPU results into the RigidBody objects
		{
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_sleep_island_unpack_ms>(m_last_step_profile);
			for (int i = 0; i != body_count; ++i)
				m_cache->UnpackSleepIsland(m_cache->m_rb_dynamics[i]);
		}
		{
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_body_unpack_ms>(m_last_step_profile);
			for (auto [body, i] : with_index(rigid_bodies))
				UnpackDynamics(m_cache->m_rb_dynamics[i], *body);
		}

		// Publish the already-validated forest only after callbacks and rigid output validation have succeeded.
		{
			auto profile_scope = ProfileScope<&Engine::StepProfile::m_articulation_unpack_ms>(m_last_step_profile);
			auto const output_articulations = GpuFrameOutput::Articulations(buffers.rb_output);
			for (int articulation_index = 0; articulation_index != isize(articulations); ++articulation_index)
			{
				// Unchanged sleepers retain their exact CPU state; a GPU contact wake resets their complete-tree sleep timer.
				if (output_articulations[articulation_index].sleeping != 0)
					continue;

				if (articulations[articulation_index]->Sleeping())
					articulations[articulation_index]->Wake();

				detail::CommitArticulationIntegrationOutput(*articulations[articulation_index], articulation_outputs[articulation_index]);
				if (m_config.sleeping_enabled)
				{
					articulations[articulation_index]->UpdateSleeping(
						articulation_elapsed_seconds,
						m_config.sleep_velocity_threshold_lin,
						m_config.sleep_velocity_threshold_ang,
						m_config.sleep_delay_s);
				}
			}
		}

		// Publish each break exactly once after every gathered simulation output has passed validation and committed successfully.
		if (!constraint_break_events.empty())
		{
			for (auto const& event : constraint_break_events)
				if (!constraints->MarkBroken(event.m_constraint.m_index, event.m_constraint.m_generation))
					throw std::runtime_error("GPU frame output attempted to publish an already-broken constraint");

			if (m_gpu_constraint_solver == nullptr)
				throw std::logic_error("Constraint break output requires its owning GPU solver");
			m_gpu_constraint_solver->AcknowledgeBreaks(constraint_break_states);
			if (ConstraintsBroken)
				ConstraintsBroken(*this, constraint_break_events);
		}

		// Non-convergence is observable without rejecting a safely published frame or repeating the event on later frames.
		if (!coupled_failure_events.empty() && CoupledConstraintFailures)
			CoupledConstraintFailures(*this, coupled_failure_events);
	}

	// Present one scaled shape to the CPU reference collider, which expects rigid transforms and dimensions in body metres.
	// Scratch is local to this query. The simulation always retains and packs the original shared shape.
	static collision::Shape const& ReferenceShape(RigidBody const& body, byte_data<16>& scratch)
	{
		// Unit-scale callers can use the prototype directly.
		auto const& prototype = body.Shape();
		auto scale = body.ShapeScale();
		if (scale == 1)
			return prototype;

		// Every child stores its translation in root space, so scale each one exactly once without composing parent transforms.
		scratch.resize(prototype.m_size);
		auto root = scratch.begin<collision::Shape>();
		memcpy(root, &prototype, prototype.m_size);
		auto resize = [&](this auto&& self, collision::Shape& s) -> void
		{
			// A positive uniform factor preserves face/edge directions and local rotations.
			s.m_s2r.pos.xyz *= scale;
			s.m_bbox.m_centre.xyz *= scale;
			s.m_bbox.m_radius *= scale;
			using namespace collision;
			switch (s.m_type)
			{
				case EShape::NoShape: { break; }
				case EShape::Sphere: { shape_cast<ShapeSphere>(s).m_radius *= scale; break; }
				case EShape::Box: { shape_cast<ShapeBox>(s).m_radius *= scale; break; }
				case EShape::Cylinder:
				{
					auto& cylinder = shape_cast<ShapeCylinder>(s);
					cylinder.m_radius *= scale;
					cylinder.m_hlength *= scale;
					break;
				}
				case EShape::Line:
				{
					auto& line = shape_cast<ShapeLine>(s);
					line.m_radius *= scale;
					line.m_hlength *= scale;
					break;
				}
				case EShape::Triangle:
				{
					auto& verts = shape_cast<ShapeTriangle>(s).m_v;
					for (int i = 0; i != 3; ++i)
						verts[i].xyz *= scale;

					break;
				}
				case EShape::Polytope:
				{
					// Edge and face normals are unit vectors, while vertices and signed plane offsets are lengths.
					auto& hull = shape_cast<ShapePolytope>(s);
					for (auto* p = hull.vert_beg(); p != hull.vert_end(); ++p)
						p->xyz *= scale;

					for (auto* p = hull.volume_vert_beg(); p != hull.volume_vert_end(); ++p)
						p->xyz *= scale;

					for (auto* f = hull.face_beg(); f != hull.face_end(); ++f)
						f->m_plane.m_dir_dist.w *= scale;

					break;
				}
				case EShape::Array:
				{
					auto& array = shape_cast<ShapeArray>(s);
					for (auto* child = array.begin(); child != array.end(); child = next(child))
						self(*child);

					break;
				}
				default: { throw std::invalid_argument("Unknown collision shape"); }
			}
		};
		resize(*root);
		return *root;
	}

	// Narrow phase collision detection.
	bool Engine::NarrowPhaseCollision(float dt, RbContact& c)
	{
		// Notes:
		//  - This is the CPU reference implementation. Keep.
		//  - Tests whether 'objA' and 'objB' are geometrically in contact using GJK/SAT.
		//    All collision data (point, axis, depth) is computed in objA's object space to
		//    minimise floating-point error. Returns true if the objects are in contact and
		//    the contact is approaching (not separating).

		auto& objA = *c.m_objA;
		auto& objB = *c.m_objB;

		// Collision detection in objA space: objA is at identity, objB is at c.m_b2a.
		byte_data<16> scratch_a, scratch_b;
		if (!collision::Collide(ReferenceShape(objA, scratch_a), m4x4::Identity(), ReferenceShape(objB, scratch_b), c.m_b2a, c))
			return false;

		// If the collision point is moving out of collision, ignore the collision.
		// This prevents re-resolving contacts that are already separating.
		auto point = c.Point();
		auto rel_vel_at_point = c.m_velocity.LinAt(point);
		if (Dot(rel_vel_at_point, c.m_axis) > 0)
			return false;

		// Look up the combined material properties for this contact pair
		c.m_mat = (*m_materials)(c.m_mat_idA, c.m_mat_idB);

		// Estimate the sub-step time when the collision actually occurred.
		// The bodies have already been evolved past the collision point, so we
		// need to estimate how far back in time the actual contact was. We project
		// the contact point backward along the relative velocity to find the
		// pre-overlap position, then compute sub_step as the fraction of dt to
		// rewind. This gives a more accurate contact point and lever arms for
		// the impulse calculation.
		auto point_at_t0 = point - dt * c.m_velocity.LinAt(point);
		auto distance = Abs(Dot(point - point_at_t0, c.m_axis));
		auto sub_step = distance > c.m_depth ? -c.m_depth / distance : 0.0f;

		// Recompute contact data (b2a, velocity, contact point) at the estimated collision time.
		c.Update(sub_step * dt);

		return true;
	}

	// Calculate and apply the restitution impulse to resolve a collision.
	void Engine::ResolveCollision(RbContact& c)
	{
		// Notes:
		//  - This is the CPU reference implementation. Keep.
		//  - The impulse is computed in objA's space (where all contact data lives),
		//    then transformed to each body's own object space before being applied.
		//
		//  Important: When multiple collisions are resolved in a single time step,
		//  earlier resolutions change body momenta. We must recompute the relative
		//  velocity using CURRENT momenta before computing each impulse, otherwise
		//  stale velocity data causes catastrophic energy injection.

		auto& objA = const_cast<RigidBody&>(*c.m_objA);
		auto& objB = const_cast<RigidBody&>(*c.m_objB);

		// Recompute relative velocity using current momenta.
		// The geometric data (contact point, axis, depth) is still valid because
		// only momenta changed, not positions. But the velocity field is stale.
		auto va = Shift(objA.VelocityOS(), -objA.CentreOfMassOS());
		auto vb = Shift(objB.VelocityOS(), -objB.CentreOfMassOS());
		c.m_velocity = c.m_b2a * vb - va;

		// Re-check the separating condition with updated velocities.
		// A previous impulse in this step may have already resolved this contact.
		auto rel_vel_at_point = c.m_velocity.LinAt(c.m_point_at_t);
		auto sep_dot = Dot(rel_vel_at_point, c.m_axis);
		if (sep_dot > 0)
			return;

		// Measure pre-collision kinetic energy of the pair
		auto ke_before = objA.KineticEnergy() + objB.KineticEnergy();

		// Compute the equal-and-opposite impulse pair as spatial force wrenches.
		// Each wrench is expressed at the body's own model origin, in its own frame.
		auto impulse_pair = RestitutionImpulse(c);
		auto ja = impulse_pair.m_os_impulse_objA;
		auto jb = impulse_pair.m_os_impulse_objB;

		// Pre-compute the "impulse kinetic energy" term: the KE that the impulse
		// alone would create if applied to stationary bodies. This is the coefficient
		// of the α² term in KE(α) = KE₀ + αB + α²A.
		auto va_j = objA.InertiaInvOS() * ja;
		auto vb_j = objB.InertiaInvOS() * jb;
		auto A = 0.5f * (Dot(va_j, ja) + Dot(vb_j, jb));

		// Apply the impulses to each body's momentum (stored as spatial force at CoM).
		// The impulse changes both linear momentum (causing velocity change) and angular
		// momentum (causing spin change proportional to the lever arm from CoM to contact).
		objA.MomentumOS(objA.MomentumOS() + ja);
		objB.MomentumOS(objB.MomentumOS() + jb);

		// Energy conservation guard: if the impulse injected energy, scale it back.
		// For elastic collisions (e=1), KE should be conserved exactly. For inelastic (e<1),
		// KE must decrease. Numerical errors in contact geometry, sub-step approximation,
		// or the collision mass matrix can cause small energy gains that compound over
		// many collisions, leading to objects "exploding" apart.
		//
		// KE(α) = KE₀ + αB + α²A is quadratic in the impulse scale factor α.
		// At α=1: KE₁ = KE₀ + B + A, so B = (KE₁ - KE₀) - A = δ - A.
		// For KE(α) = KE₀: α²A + αB = 0 → α = -B/A = (A - δ)/A.
		auto ke_after = objA.KineticEnergy() + objB.KineticEnergy();
		auto delta = ke_after - ke_before;
		if (delta > 0 && A > math::tiny<float>)
		{
			auto alpha = Clamp((A - delta) / A, 0.0f, 1.0f);
			auto correction = 1.0f - alpha;
			objA.MomentumOS(objA.MomentumOS() - correction * ja);
			objB.MomentumOS(objB.MomentumOS() - correction * jb);
		}
	}

	// Deleter implementations
	template <>
	void Deleter<GpuBuffers>::operator()(GpuBuffers* buffers) const
	{
		delete buffers;
	}
	template <>
	void Deleter<EngineBufferCache>::operator()(EngineBufferCache* cache) const
	{
		delete cache;
	}
	template <>
	void Deleter<MaterialMap>::operator()(MaterialMap* map) const
	{
		delete map;
	}
	template <>
	void Deleter<Gpu>::operator()(Gpu* gpu) const
	{
		delete gpu;
	}
}
