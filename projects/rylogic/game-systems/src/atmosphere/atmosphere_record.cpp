//*********************************************
// Game Systems
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#include "game-systems/src/atmosphere/atmosphere_record.h"

namespace pr::game_systems::atmosphere
{
	namespace
	{
		// Convert a native atmosphere call's returned input check into the ABI call's rejection. A rejected native call changed no state and
		// did no work, so the atmosphere stays usable. Exceptions from the native call are failures and are not converted.
		ApiRejection InvalidInput(atmosphere::AtmosphereInputCheck check)
		{
			// The native message is a static string.
			if (!check.Accepted())
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = check.m_rejection };

			return {};
		}
	}

	// Create the solver and optional tracers and wind snapshots.
	AtmosphereRecord::AtmosphereRecord(ID3D12Device4* device, atmosphere::AtmosphereConfig config, atmosphere::AtmosphereTracerConfig const& tracers, IShaderCache* shader_cache, bool publish_wind_buffer)
		: m_gpu(device)
		, m_solver(m_gpu, std::move(config), shader_cache)
		, m_tracers()
		, m_probes(m_solver, m_gpu, shader_cache)
		, m_surface_wind(m_solver, m_gpu, shader_cache)
		, m_published_slot(-1)
		, m_pending()
		, m_step_dt()
		, m_step_probes()
		, m_step_surface_wind_height()
		, m_step_submitted(true)
		, m_probe_samples()
		, m_surface_wind_field()
		, m_failed(false)
	{
		// Tracers are optional so field-only atmospheres pay no particle cost.
		if (tracers.m_particle_count > 0)
		{
			m_tracers = std::make_unique<atmosphere::AtmosphereTracers>(m_solver, m_gpu, tracers, shader_cache);
			m_published_slot = m_tracers->CurrentSlot();
		}

		// Only GPU wind consumers need the packing kernel and two full-grid snapshots.
		if (publish_wind_buffer)
			m_wind_field.emplace(m_solver, m_gpu, shader_cache);
	}

	// Borrow the last finished wind snapshot without advancing the solver.
	ID3D12Resource* AtmosphereRecord::WindBuffer()
	{
		// Do not expose a partly published snapshot after a failure.
		auto result = static_cast<ID3D12Resource*>(nullptr);
		Call([&]() -> ApiRejection
		{
			// The pending slot is still private even if its fence has already signalled.
			result = m_published_wind;
			return {};
		});
		return result;
	}

	// Validate the common ABI arguments and the idle owner requirement.
	ApiRejection AtmosphereRecord::CheckFieldTransfer(float const* field, std::int32_t count) const
	{
		// The solver validates the exact payload shape against its own grid.
		if (GetCurrentThreadId() != m_owner_thread)
			return { EStatus::InvalidArgument, "Atmosphere field transfers require the creating thread" };

		if (Pending())
			return { EStatus::StepPending, "Atmosphere field transfers require an idle solver" };

		if (field == nullptr || count <= 0)
			return { EStatus::InvalidArgument, "Atmosphere field requires a non-empty buffer" };

		return {};
	}

	// Save the field without advancing the simulation.
	void AtmosphereRecord::ExportField(float* field, std::int32_t count)
	{
		// Keep readback failures inside the record's failure boundary.
		Call([&]() -> ApiRejection
		{
			// An invalid request must not submit work.
			if (auto const rejection = CheckFieldTransfer(field, count); rejection.Rejected())
				return rejection;

			return InvalidInput(m_solver.ExportField(m_gpu.m_job, std::span{ field, static_cast<size_t>(count) }));
		});
	}

	// Restore the field and finish any wind publication before releasing the caller.
	void AtmosphereRecord::ImportField(float const* field, std::int32_t count)
	{
		// Keep the upload and snapshot in one submission.
		Call([&]() -> ApiRejection
		{
			// Reject invalid input before touching the published snapshot.
			if (auto const rejection = CheckFieldTransfer(field, count); rejection.Rejected())
				return rejection;

			// The solver records both velocity slots before the packing kernel reads them.
			auto& job = m_gpu.m_job;
			if (auto const rejection = InvalidInput(m_solver.ImportField(job, std::span{ field, static_cast<size_t>(count) })); rejection.Rejected())
				return rejection;

			// Only publish a complete snapshot. Probes, surface wind and tracers still describe the last finished step.
			auto wind = m_wind_field ? m_wind_field->Record(job) : nullptr;
			job.Run();
			m_published_wind = wind;
			return {};
		});
	}

	// Run the recorded initialization after ownership is established.
	void AtmosphereRecord::Initialise()
	{
		// The handle owner, rather than a constructor stack frame, retains every submitted resource if this fails.
		Call([&]() -> ApiRejection
		{
			// Initialization failures have the same terminal state as failures in later work.
			m_gpu.m_job.Run();
			return {};
		});
	}

	// Retire the job before releasing resources or pending readback handles.
	HRESULT AtmosphereRecord::TryClose(DWORD timeout) noexcept
	{
		// Closure is terminal even when the caller needs to retry the wait.
		m_failed = true;
		auto const result = m_gpu.m_job.TryClose(timeout);
		if (result == S_OK)
		{
			m_pending = {};
			m_step_submitted = true;
		}
		return result;
	}

	// Record and submit the first part of one step.
	void AtmosphereRecord::BeginStep(AtmosphereStepDesc const& s)
	{
		Call([&]() -> ApiRejection
		{
			// Reject the request before anything is recorded, so a rejected step leaves the atmosphere usable. These checks do not allocate.
			if (Pending())
				return ApiRejection{ .m_status = EStatus::StepPending, .m_message = "An atmosphere step is already in flight" };
			if (s.m_heat_source_count < 0 || (s.m_heat_source_count != 0) != (s.m_heat_sources != nullptr))
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere heat source pointer and count disagree" };
			auto const heat_in = std::span{ s.m_heat_sources, static_cast<size_t>(s.m_heat_source_count) };
			if (!std::ranges::all_of(heat_in, [](AtmosphereHeatSource const& h) { return h.m_centre.w == 1.0f; }))
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere heat source centre is not a point" };
			if (s.m_probe_count < 0 || s.m_probe_count > atmosphere::AtmosphereProbes::MaxPoints || (s.m_probe_count != 0) != (s.m_probes != nullptr))
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere probe pointer and count disagree, or the count exceeds the limit" };
			if (!std::isfinite(s.m_surface_wind_height) || s.m_surface_wind_height < 0.0f)
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere surface wind height must be finite and not negative" };
			auto const probes_in = std::span{ s.m_probes, static_cast<size_t>(s.m_probe_count) };
			if (!std::ranges::all_of(probes_in, [](Vector4 const& p) { return p.w == 1.0f && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }))
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Invalid atmosphere probe point" };
			if (m_tracers && !m_tracers->HasFreeSlot())
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Every atmosphere tracer slot is held; release a held slot before stepping" };

			// Convert the inputs to the solver's layouts.
			auto heat_sources = std::vector<atmosphere::AtmosphereHeatSource>{};
			heat_sources.reserve(heat_in.size());
			for (auto const& h : heat_in)
			{
				heat_sources.push_back(atmosphere::AtmosphereHeatSource{
					.m_centre = v4{ h.m_centre.x, h.m_centre.y, h.m_centre.z, h.m_centre.w },
					.m_radius = h.m_radius,
					.m_heating_rate = h.m_heating_rate,
					.m_target_temperature = h.m_target_temperature,
					.m_relaxation_rate = h.m_relaxation_rate,
				});
			}
			auto probes = std::vector<v4>{};
			probes.reserve(probes_in.size());
			for (auto const& p : probes_in)
				probes.push_back(v4{ p.x, p.y, p.z, p.w });

			// Record the step's first part, which ends with the restriction legs of the solver's first pressure V-cycle. The solver's own step checks are the last rejection;
			// after them, every failure leaves a partly recorded step. The tracer, probe, and surface wind work reads the finished field, so it is
			// recorded by the last part, from the inputs kept here.
			auto& job = m_gpu.m_job;
			if (auto const rejection = InvalidInput(m_solver.BeginStep(job, s.m_dt, heat_sources)); rejection.Rejected())
				return rejection;

			m_step_dt = s.m_dt;
			m_step_probes = std::move(probes);
			m_step_surface_wind_height = s.m_surface_wind_height;
			m_step_submitted = false;
			m_pending = job.Submit();
			return {};
		});
	}

	// Submit the next part of the step in flight, or finish it, once the GPU has executed the previous part.
	bool AtmosphereRecord::PollStep()
	{
		auto idle = false;
		Call([&]() -> ApiRejection
		{
			// Nothing is submitted until the GPU has executed the previous part, so the parts never queue back to back on the GPU.
			auto& job = m_gpu.m_job;
			if (Pending() && job.m_gsync.CompletedSyncPoint() >= m_pending.m_sync_point)
			{
				if (m_step_submitted)
				{
					// The last part has run, so the step's outputs can be published.
					FinishStep();
				}
				else
				{
					// 'Complete' does not wait here; it only reopens recording for the next part.
					job.Complete(m_pending);
					RecordNextPart();
					m_pending = job.Submit();
				}
			}

			idle = !Pending();
			return {};
		});
		return idle;
	}

	// Submit every remaining part of the step in flight, then wait for and finish it.
	void AtmosphereRecord::CompleteStep()
	{
		Call([&]() -> ApiRejection
		{
			// There is nothing to wait for without a submitted step.
			if (!Pending())
				return ApiRejection{ .m_status = EStatus::NoStepPending, .m_message = "No atmosphere step is in flight" };

			// The caller is waiting anyway, so the remaining parts go in one submission.
			if (!m_step_submitted)
			{
				auto& job = m_gpu.m_job;
				job.Complete(m_pending);
				while (!m_step_submitted)
					RecordNextPart();

				m_pending = job.Submit();
			}

			FinishStep();
			return {};
		});
	}

	// Copy the probe samples of the last finished step.
	void AtmosphereRecord::CopyProbes(AtmosphereProbeSample* samples, std::uint32_t capacity, std::uint32_t& required)
	{
		Call([&]() -> ApiRejection
		{
			// The published samples are CPU memory, so copying them never touches the GPU or the step in flight.
			// Report the size first so a sizing call succeeds with no buffer.
			auto const count = static_cast<std::uint32_t>(m_probe_samples.size());
			required = count;
			if (capacity < count || (count != 0 && samples == nullptr))
				return ApiRejection{ .m_status = EStatus::BufferTooSmall, .m_message = "Probe sample buffer is too small" };

			// Convert to the ABI layout.
			for (auto i = std::uint32_t{}; i != count; ++i)
			{
				auto const& p = m_probe_samples[i];
				samples[i] = AtmosphereProbeSample{
					.m_velocity = { p.m_velocity.x, p.m_velocity.y, p.m_velocity.z, 0.0f },
					.m_temperature = p.m_temperature,
					.m_inside = p.m_inside ? 1 : 0,
				};
			}
			return {};
		});
	}

	// Copy the surface wind of the last finished step.
	void AtmosphereRecord::CopySurfaceWind(Vector2* wind, std::uint32_t capacity, std::uint32_t& required)
	{
		Call([&]() -> ApiRejection
		{
			// The published wind is CPU memory, so copying it never touches the GPU or the step in flight.
			// Report the size first so a sizing call succeeds with no buffer.
			auto const count = static_cast<std::uint32_t>(m_surface_wind_field.size());
			required = count;
			if (capacity < count || (count != 0 && wind == nullptr))
				return ApiRejection{ .m_status = EStatus::BufferTooSmall, .m_message = "Surface wind buffer is too small" };

			// Convert to the ABI layout.
			for (auto i = std::uint32_t{}; i != count; ++i)
				wind[i] = Vector2{ m_surface_wind_field[i].x, m_surface_wind_field[i].y };
			return {};
		});
	}

	// Change the column floors and remap the field.
	void AtmosphereRecord::SetFloors(float const* floor_heights, std::int32_t count)
	{
		Call([&]() -> ApiRejection
		{
			// Reject the request before the field is read back or changed.
			if (Pending())
				return ApiRejection{ .m_status = EStatus::StepPending, .m_message = "Atmosphere floors cannot change while a step is in flight" };
			if (count < 0 || (count != 0) != (floor_heights != nullptr))
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere floor pointer and count disagree" };

			// Remapping records GPU work, which is run to completion here so the next step starts from the new layers. The solver rejects
			// invalid floors before it reads back the field. Its read back runs the job's sync observers, so anything they throw is a failure.
			auto const floors = std::span{ floor_heights, static_cast<size_t>(count) };
			auto& job = m_gpu.m_job;
			if (auto const rejection = InvalidInput(m_solver.RemapFloors(job, floors)); rejection.Rejected())
				return rejection;

			job.Run();
			return {};
		});
	}

	// Set the floor temperature under each column.
	void AtmosphereRecord::SetFloorTemperatures(float const* floor_temperatures, std::int32_t count)
	{
		Call([&]() -> ApiRejection
		{
			// The solver keeps a CPU copy that the next step uploads, so this is allowed while a step is in flight.
			if (count < 0 || (count != 0) != (floor_temperatures != nullptr))
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere floor temperature pointer and count disagree" };

			// The solver rejects invalid values without changing the stored ones.
			auto const temperatures = std::span{ floor_temperatures, static_cast<size_t>(count) };
			return InvalidInput(m_solver.SetFloorTemperatures(temperatures));
		});
	}

	// Set the air outside the open faces.
	void AtmosphereRecord::SetOutsideAir(AtmosphereOutsideAir const* outside_air, std::int32_t count)
	{
		Call([&]() -> ApiRejection
		{
			// The solver keeps a CPU copy that the next step uploads, so this is allowed while a step is in flight.
			// Reject the ABI layout's own invalid fields before converting.
			if (count < 0 || (count != 0) != (outside_air != nullptr))
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere outside air pointer and count disagree" };
			auto const air_in = std::span{ outside_air, static_cast<size_t>(count) };
			if (!std::ranges::all_of(air_in, [](AtmosphereOutsideAir const& a) { return a.m_reserved == 0; }))
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Invalid atmosphere outside air reserved field" };

			// Convert to the solver's layout. The solver checks the whole input before its pending values change.
			auto air = std::vector<atmosphere::AtmosphereOutsideAir>{};
			air.reserve(air_in.size());
			for (auto const& a : air_in)
				air.push_back(atmosphere::AtmosphereOutsideAir{ .m_wind = v2{ a.m_wind.x, a.m_wind.y }, .m_temperature_offset = a.m_temperature_offset });

			return InvalidInput(m_solver.SetOutsideAir(air));
		});
	}

	// Read back all tracer particles.
	void AtmosphereRecord::CopyTracers(AtmosphereTracerParticle* particles, std::uint32_t capacity, std::uint32_t& required)
	{
		Call([&]() -> ApiRejection
		{
			// The read back uses the atmosphere's queue, so no step may be in flight.
			if (Pending())
				return ApiRejection{ .m_status = EStatus::StepPending, .m_message = "Atmosphere tracers cannot be read while a step is in flight" };

			// Report the size before the read back so a sizing call does not touch the GPU.
			auto const count = m_tracers ? static_cast<std::uint32_t>(m_tracers->Config().m_particle_count) : 0U;
			required = count;
			if (capacity < count || (count != 0 && particles == nullptr))
				return ApiRejection{ .m_status = EStatus::BufferTooSmall, .m_message = "Tracer buffer is too small" };
			if (count == 0)
				return {};

			// No step is in flight, so the current slot is the published one.
			auto const source = m_tracers->ReadBack(m_gpu.m_job);
			for (auto i = std::uint32_t{}; i != count; ++i)
			{
				auto const& p = source[i];
				particles[i] = AtmosphereTracerParticle{
					.m_position = { p.m_position.x, p.m_position.y, p.m_position.z, 1.0f },
					.m_temperature = p.m_temperature,
					.m_age = p.m_age,
					.m_speed = p.m_speed,
					.m_reserved = 0.0f,
				};
			}
			return {};
		});
	}

	// Hold the published tracer slot and return an owned COM reference to its buffer.
	void AtmosphereRecord::AcquireTracers(AtmosphereTracerSlot& slot)
	{
		Call([&]() -> ApiRejection
		{
			// Holding the published slot is safe while a step is in flight, because that step reads it and writes another slot.
			if (!m_tracers)
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere has no tracers" };

			// Hold before handing out the reference, so the hold and the COM reference are both owned by the caller on return.
			auto const index = m_published_slot;
			auto* resource = m_tracers->Slot(index);
			m_tracers->Hold(index);
			resource->AddRef();
			slot = AtmosphereTracerSlot{
				.m_resource = resource,
				.m_slot = index,
				.m_count = static_cast<std::uint32_t>(m_tracers->Config().m_particle_count),
				.m_stride = static_cast<std::uint32_t>(sizeof(AtmosphereTracerParticle)),
				.m_reserved = 0,
			};
			return {};
		});
	}

	// Release one hold on tracer 'slot'.
	void AtmosphereRecord::ReleaseTracers(std::int32_t slot, ID3D12Fence* fence, std::uint64_t value)
	{
		Call([&]() -> ApiRejection
		{
			// A release must match a hold. The next step that writes the slot makes its queue wait for the fence, so no CPU wait is needed here.
			// The tracers reject an out-of-range or unheld slot without changing any hold.
			if (!m_tracers)
				return ApiRejection{ .m_status = EStatus::InvalidArgument, .m_message = "Atmosphere has no tracers" };

			return InvalidInput(m_tracers->Release(slot, fence, value));
		});
	}

	// Read back the field as cell-centre samples, with optional stats.
	void AtmosphereRecord::CopyCellStates(AtmosphereCellState* cells, std::uint32_t capacity, std::uint32_t& required, AtmosphereStats* stats)
	{
		Call([&]() -> ApiRejection
		{
			// The read back uses the atmosphere's queue, so no step may be in flight.
			if (Pending())
				return ApiRejection{ .m_status = EStatus::StepPending, .m_message = "Atmosphere cells cannot be read while a step is in flight" };

			// Report the size before the read back so a sizing call does not touch the GPU.
			auto const count = static_cast<std::uint32_t>(m_solver.Config().m_grid.CellCount());
			required = count;
			if (capacity < count || cells == nullptr)
				return ApiRejection{ .m_status = EStatus::BufferTooSmall, .m_message = "Cell buffer is too small" };

			// Read the staggered field and convert it to cell-centre samples.
			auto const state = m_solver.ReadBack(m_gpu.m_job);
			auto const states = m_solver.CellStates(state);
			for (auto i = std::uint32_t{}; i != count; ++i)
			{
				auto const& c = states[i];
				cells[i] = AtmosphereCellState{
					.m_velocity = { c.m_velocity.x, c.m_velocity.y, c.m_velocity.z, 0.0f },
					.m_temperature = c.m_temperature,
				};
			}
			if (stats != nullptr)
			{
				// Fill the optional diagnostics from the same read back.
				auto const st = m_solver.Stats(state);
				stats->m_max_speed = st.m_max_speed;
				stats->m_max_divergence = st.m_max_divergence;
				stats->m_rms_divergence = st.m_rms_divergence;
				stats->m_mean_top_temperature = st.m_mean_top_temperature;
				stats->m_peak_vertical_velocity = st.m_peak_vertical_velocity;
				stats->m_reserved = 0;
			}
			return {};
		});
	}

	// True while a submitted step has not been finished.
	bool AtmosphereRecord::Pending() const
	{
		// 'Complete' clears the handle once the GPU has finished the step.
		return static_cast<bool>(m_pending);
	}

	// Record the next part of the step in flight into the job.
	void AtmosphereRecord::RecordNextPart()
	{
		// The solver's parts come first; the tracers, probes, and wind read the field that its last part writes.
		auto& job = m_gpu.m_job;
		if (m_solver.StepRecording())
		{
			m_solver.ContinueStep(job);
			return;
		}

		// The last part. The finishing call collects the probe and surface wind copies.
		if (m_tracers)
			m_tracers->Advect(job, m_step_dt);

		m_probes.Record(job, m_step_probes);
		if (m_step_surface_wind_height > 0.0f)
			m_surface_wind.Record(job, m_step_surface_wind_height);

		// Pack into the other slot on the existing final submission.
		if (m_wind_field)
			m_pending_wind = m_wind_field->Record(job);

		// The next completed submission finishes the whole step.
		m_step_submitted = true;
	}

	// Wait for the last part of the submitted step, then publish the tracer slot, probe samples, and wind it wrote.
	void AtmosphereRecord::FinishStep()
	{
		// The step's outputs are published only after its GPU work has finished. A failure after 'Complete' can leave the outputs partly
		// published, which is why the caller marks the atmosphere failed rather than reporting the mix as a finished step.
		m_gpu.m_job.Complete(m_pending);
		if (m_tracers)
			m_published_slot = m_tracers->CurrentSlot();

		// Every step replaces its probes and surface wind, possibly with none, so stale samples never describe a later field.
		m_probe_samples = m_probes.Resolve();
		m_surface_wind_field = m_surface_wind.Resolve();
		m_published_wind = std::exchange(m_pending_wind, nullptr);
	}
}
