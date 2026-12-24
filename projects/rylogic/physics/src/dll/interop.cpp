//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#include "pr/physics/physics.h"
#include "pr/physics/physics-dll.h"
#include "pr/collision/shape_array.h"
#include "pr/collision/shape_polytope.h"
#include "pr/collision/shape_wireframe.h"
#include "pr/container/byte_data.h"
#include "pr/compute/shaders/shader_cache_fs.h"
#include "physics/src/compute/physics_types.h"
#include "physics/src/dll/context.h"
#include "physics/src/dll/interop.h"
#include "physics/src/dll/api_exception.h"
#include "physics/src/dll/failure_dump.h"
#include "physics/src/diagnostics/step_trace.h"
#include "physics/src/utility/gpu.h"
#include "physics/src/utility/shader_recipes.h"

// The ABI water element is reinterpreted as the shared element, so their layouts must match exactly.
static_assert(sizeof(pr::physics::WaterElement) == sizeof(pr::physics::terrain::water::WaterFieldElement));
static_assert(offsetof(pr::physics::WaterElement, position) == offsetof(pr::physics::terrain::water::WaterFieldElement, position));
static_assert(offsetof(pr::physics::WaterElement, wave) == offsetof(pr::physics::terrain::water::WaterFieldElement, wave));
static_assert(offsetof(pr::physics::WaterElement, timing) == offsetof(pr::physics::terrain::water::WaterFieldElement, timing));

namespace
{
	// Keep the implementation's wire-record vocabulary local while the public API uses concise names in pr::physics.
	using PhysicsEngineHandle = pr::physics::EngineHandle;
	using PhysicsShapeHandle = pr::physics::ShapeHandle;
	using PhysicsBodyHandle = pr::physics::BodyHandle;
	using PhysicsArticulationHandle = pr::physics::ArticulationHandle;
	using PhysicsConstraintHandle = pr::physics::PersistentConstraintHandle;
	using PhysicsStatus = pr::physics::EStatus;
	using PhysicsStructId = pr::physics::EStructId;
	using PhysicsMotionType = pr::physics::EMotionType;
	using PhysicsMassMode = pr::physics::EMassMode;
	using PhysicsBodyMassDistribution = pr::physics::EBodyMassDistribution;
	using PhysicsBodyCommandType = pr::physics::ECommand;
	using PhysicsEventType = pr::physics::EEvent;
	using PhysicsBodyFlags = pr::physics::EBodyFlags;
	using PhysicsArticulationRoot = pr::physics::EArticulationRoot;
	using PhysicsArticulationAxis = pr::physics::EArticulationAxis;
	using PhysicsArticulationFlags = pr::physics::EArticulationFlags;
	using PhysicsArticulationLinkFlags = pr::physics::EArticulationLinkFlags;
	using PhysicsConstraintEndpoint = pr::physics::EConstraintEndpoint;
	using PhysicsConstraintMode = pr::physics::EConstraintMode;
	using PhysicsConstraintFlags = pr::physics::EConstraintFlags;
	using PhysicsStructHeader = pr::physics::StructHeader;
	using PhysicsVector4 = pr::physics::Vector4;
	using PhysicsMatrix4 = pr::physics::Matrix4;
	using PhysicsSpatialVector = pr::physics::SpatialVector;
	using PhysicsInertia = pr::physics::InertiaProperties;
	using PhysicsEngineConfig = pr::physics::Config;
	using PhysicsMaterial = pr::physics::MaterialProperties;
	using PhysicsShapeCommon = pr::physics::ShapeCommon;
	using PhysicsSphereShape = pr::physics::SphereShape;
	using PhysicsBoxShape = pr::physics::BoxShape;
	using PhysicsLineShape = pr::physics::LineShape;
	using PhysicsTriangleShape = pr::physics::TriangleShape;
	using PhysicsCylinderShape = pr::physics::CylinderShape;
	using PhysicsBodyDesc = pr::physics::BodyDesc;
	using PhysicsBodyState = pr::physics::BodyState;
	using PhysicsBodyCommand = pr::physics::BodyCommand;
	using PhysicsBodySnapshot = pr::physics::BodySnapshot;
	using PhysicsBodyPair = pr::physics::BodyPair;
	using PhysicsArticulationDesc = pr::physics::ArticulationDesc;
	using PhysicsArticulationLink = pr::physics::ArticulationLinkProperties;
	using PhysicsArticulationJoint = pr::physics::ArticulationJointProperties;
	using PhysicsArticulationState = pr::physics::ArticulationState;
	using PhysicsArticulationLinkState = pr::physics::ArticulationLinkState;
	using PhysicsConstraintFrame = pr::physics::ConstraintFrameProperties;
	using PhysicsConstraintAxis = pr::physics::ConstraintAxisProperties;
	using PhysicsD6Constraint = pr::physics::D6ConstraintProperties;
	using PhysicsEvent = pr::physics::Event;
	using PhysicsStepProfile = pr::physics::StepProfile;
	using PhysicsFeatureResourceDiagnostics = pr::physics::FeatureResourceDiagnostics;
	using PhysicsConstraintFeatureDiagnostics = pr::physics::ConstraintFeatureDiagnostics;
	using PhysicsArticulationFeatureDiagnostics = pr::physics::ArticulationFeatureDiagnostics;
	using PhysicsCoupledFeatureDiagnostics = pr::physics::CoupledFeatureDiagnostics;
	using PhysicsFrameOutputFeatureDiagnostics = pr::physics::FrameOutputFeatureDiagnostics;
	using PhysicsStepFailureDiagnostics = pr::physics::StepFailureDiagnostics;
	using PhysicsDiagnostics = pr::physics::Diagnostics;

	// Convert the ABI wave spectrum layout to the library layout; the library validates the values.
	pr::physics::terrain::water::WaveSpectrumLayout ToWaveSpectrumLayout(pr::physics::WaveSpectrumDesc const& desc)
	{
		return pr::physics::terrain::water::WaveSpectrumLayout{
			.m_gravity = desc.gravity,
			.m_repeat_period = desc.repeat_period,
			.m_min_wavelength = desc.min_wavelength,
			.m_max_wavelength = desc.max_wavelength,
			.m_bands = desc.bands,
			.m_directions = desc.directions,
		};
	}
}

namespace pr::physics
{
	thread_local std::string g_last_error;
	thread_local bool g_error_storage_failed = false;

	void SetLastError(char const* message) noexcept
	{
		// Keep full diagnostics normally; memory pressure must not replace the original failure with process termination.
		try
		{
			// A successful assignment also clears any preceding emergency diagnostic.
			g_last_error = message;
			g_error_storage_failed = false;
		}
		catch (...)
		{
			// Report the original text directly and expose an explicit storage-failure message through LastError.
			g_error_storage_failed = true;
			OutputDebugStringA(message);
			fputs(message, stderr);
			fputs("\n", stderr);
		}
	}

		// A generation slot retains its generation after object destruction so stale handles remain detectable.
		template <typename T>
		struct ObjectSlot
		{
			std::uint32_t m_generation = 1;
			std::unique_ptr<T> m_object;
		};

		struct ShapeRecord
		{
			byte_data<16> m_data;

			// Child handles retained by a compound shape, in declaration order. A compound owns a private copy
			// of each child blob, but retaining the handles keeps the caller's child identities alive and
			// meaningful for as long as the compound that was built from them exists.
			std::vector<PhysicsShapeHandle> m_children;

			std::uint32_t m_body_refs = 0;
			std::uint32_t m_compound_refs = 0;
			std::uint32_t m_articulation_refs = 0;

			collision::Shape* Shape()
			{
				return m_data.begin<collision::Shape>();
			}
			collision::Shape const* Shape() const
			{
				return m_data.begin<collision::Shape>();
			}
		};

		struct BodyRecord
		{
			std::unique_ptr<RigidBody> m_body;
			PhysicsShapeHandle m_shape = {};
			std::uint64_t m_user_tag = {};
			bool m_enabled = true;
			bool m_sleep_before_step = false;
			std::uint32_t m_constraint_refs = 0;

			// The pose a kinematic body must reach at the end of the next step. Cleared when the step completes.
			std::optional<m4x4> m_kinematic_target;
		};

		// Owns one immutable articulation topology and the shape handles retained by its physical links.
		struct ArticulationRecord
		{
			std::unique_ptr<Articulation> m_articulation;
			std::vector<PhysicsShapeHandle> m_shapes;
			std::uint64_t m_user_tag = {};
			bool m_enabled = true;
			std::uint32_t m_constraint_refs = 0;
		};

		// Couples one ABI generation slot to the native persistent slot and its endpoint lifetime references.
		struct ConstraintRecord
		{
			ConstraintHandle m_constraint = {};
			PhysicsD6Constraint m_desc = {};
			std::array<PhysicsBodyHandle, 2> m_body_refs = {};
			std::array<PhysicsArticulationHandle, 2> m_articulation_refs = {};
		};

		// Owns one compute device and queue for all ABI engines created against the same caller-supplied device identity.
		// The queue has high priority because each engine step blocks its caller until the GPU completes, so rendering
		// work sharing the device should not delay it.
		struct InteropGpuBackend
		{
			void* m_external_device;
			ComGpu m_gpu;

			explicit InteropGpuBackend(void* external_device)
				: m_external_device(external_device)
				, m_gpu(static_cast<ID3D12Device4*>(external_device), nullptr, D3D12_COMMAND_QUEUE_PRIORITY_HIGH)
			{}
		};

		// Translate an engine-side contact child index into the ABI's child identity.
		// The engine indexes convex leaves from zero for every body, so a body with a primitive root would
		// otherwise be indistinguishable from the first child of a compound.
		std::uint32_t ContactChildId(RigidBody const* body, int child_id)
		{
			if (body == nullptr || body->Shape().m_type != collision::EShape::Array || child_id < 0)
				return PHYSICS_NO_CHILD;

			return static_cast<std::uint32_t>(child_id);
		}

		// Pack a native persistent handle into one collision-free lookup key.
		std::uint64_t NativeConstraintKey(ConstraintHandle handle)
		{
			return (std::uint64_t{handle.m_generation} << 32) | handle.m_index;
		}

		// Library exclusion volumes converted from caller records, with storage for the hull points that the volumes refer to.
		struct ExclusionVolumes
		{
			std::vector<geometry::ExclusionVolume> m_volumes;
			std::vector<terrain::v3d> m_points;
		};

		struct EngineRecord
		{
			// Guards this engine's state. It is separate from the process-wide registry lock so that a long
			// operation on one engine, notably the GPU wait inside CompleteStep, does not block calls made
			// against unrelated engines on their own simulation threads. Recursive because ABI helpers call
			// each other while already holding it.
			std::recursive_mutex m_lock;

			// Set under m_lock when the engine is destroyed or abandoned. A caller that pinned this record
			// just before destruction keeps the memory alive, so this flag is what makes its handle
			// observably stale rather than silently operating on a destroyed engine.
			bool m_retired;
			std::atomic_bool m_abandoned = false; // Finalizers relinquish ownership without waiting for an active engine operation.

			std::uint16_t m_cookie;
			DWORD m_owner_thread_id;
			std::vector<ObjectSlot<ShapeRecord>> m_shapes;
			std::vector<ObjectSlot<BodyRecord>> m_bodies;
			std::vector<ObjectSlot<ArticulationRecord>> m_articulations;
			std::vector<ObjectSlot<ConstraintRecord>> m_constraints;
			std::unordered_map<RigidBody const*, PhysicsBodyHandle> m_body_handles;
			std::unordered_map<std::uint64_t, PhysicsConstraintHandle> m_constraint_handles;
			ConstraintSet m_constraint_set;

			// Body pairs that never collide. Each pair is stored with 'first < second', and the list is kept sorted and unique, so the step input order is deterministic.
			std::vector<std::pair<PhysicsBodyHandle, PhysicsBodyHandle>> m_collision_ignore_pairs;

			std::vector<RigidBody*> m_step_bodies;
			std::vector<Articulation*> m_step_articulations;
			std::vector<Engine::CollisionIgnorePair> m_step_collision_ignore_pairs;
			std::vector<std::pair<PhysicsBodyHandle, ERigidBodyMotion>> m_pending_motion;
			std::vector<PhysicsEvent> m_events;
			ExclusionVolumes m_exclusion_scratch;
			std::uint64_t m_submitted_step;
			std::uint64_t m_completed_step;

			// Reusable storage for resolving a batch of constraint updates, so that updating every step does not allocate.
			struct ConstraintUpdateScratch
			{
				std::vector<ConstraintRecord*> m_records;
				std::vector<ConstraintHandle> m_handles;
				std::vector<D6ConstraintDesc> m_descs;
				std::vector<std::array<PhysicsBodyHandle, 2>> m_body_refs;
				std::vector<std::array<PhysicsArticulationHandle, 2>> m_articulation_refs;
			} m_constraint_update;

			// The kernel cache current when this engine was created.
			std::shared_ptr<IShaderCache> m_shader_cache;

			std::unique_ptr<Engine> m_engine;
			bool m_has_terrain = false;
			bool m_has_cylindrical_boundary = false;

			// Terrain heights applied to every water configuration, or null for deep water.
			std::shared_ptr<pr::physics::terrain::water::Bathymetry const> m_water_bathymetry;

			// The wind sea applied to every water configuration, or null for table-maximum wind-sea amplitudes.
			std::shared_ptr<pr::physics::terrain::water::WindSea const> m_water_wind_sea;

			EngineRecord(std::uint16_t cookie, EngineConfig const& config, std::shared_ptr<IShaderCache> shader_cache, ID3D12Device4* device, ID3D12CommandQueue* queue)
				: m_lock()
				, m_retired(false)
				, m_cookie(cookie)
				, m_owner_thread_id(GetCurrentThreadId())
				, m_shapes()
				, m_bodies()
				, m_articulations()
				, m_constraints()
				, m_body_handles()
				, m_constraint_handles()
				, m_constraint_set()
				, m_collision_ignore_pairs()
				, m_step_bodies()
				, m_step_articulations()
				, m_step_collision_ignore_pairs()
				, m_events()
				, m_submitted_step()
				, m_completed_step()
				, m_shader_cache(std::move(shader_cache))
				, m_engine(new Engine(config, m_shader_cache.get(), device, queue))
			{
				BindEvents(*m_engine);
			}

			// Bind native callbacks to ABI-owned maps and buffered events before publishing an engine instance.
			void BindEvents(Engine& engine)
			{
				// Contacts are buffered while CompleteStep unpacks native results; no managed callback occurs from stepping.
				engine.Collisions += [this](Engine& source, std::span<RbContact const> contacts)
				{
					for (auto const& contact : contacts)
					{
						auto iter_a = m_body_handles.find(contact.m_objA);
						auto iter_b = m_body_handles.find(contact.m_objB);
						auto world_a = source.IsWorldContactBody(contact.m_objA);
						auto world_b = source.IsWorldContactBody(contact.m_objB);
						if ((!world_a && iter_a == m_body_handles.end()) || (!world_b && iter_b == m_body_handles.end()))
							continue;

						// The owned world endpoint has no public body handle; distinguish it from two-body contact events.
						auto evt = PhysicsEvent{
							.header = {sizeof(PhysicsEvent), PHYSICS_STRUCT_VERSION},
							.type = world_a || world_b ? PhysicsEventType::WorldContact : PhysicsEventType::Contact,
							.point_count = static_cast<std::uint32_t>(contact.Count()),
							.body_a = world_a ? PhysicsBodyHandle{} : iter_a->second,
							.body_b = world_b ? PhysicsBodyHandle{} : iter_b->second,
							.normal = {},
							.points = {},
							.depth = contact.m_depth,
							.material_a = contact.m_mat_idA,
							.material_b = contact.m_mat_idB,
							.child_a = ContactChildId(contact.m_objA, contact.m_child_idA),
							.child_b = ContactChildId(contact.m_objB, contact.m_child_idB),
							.substep_index = contact.m_substep_index,
						};

						// World contacts use their static endpoint to recover the generating frame; caller-owned dynamic poses are still pre-step.
						auto a2w = world_b ? contact.m_objB->O2W() * InvertOrthonormal(contact.m_b2a) : contact.m_objA->O2W();
						auto normal = (a2w.rot * contact.m_axis).w0();
						memcpy(&evt.normal, &normal, sizeof(normal));
						for (auto i = 0; i != contact.Count(); ++i)
						{
							auto point = a2w * contact.m_manifold[i];
							memcpy(&evt.points[i], &point, sizeof(point));
						}

						// Split the solver impulse into its normal and friction parts, and sample the relative velocity at the manifold centre where the solver applies it
						auto normal_impulse = Dot(contact.m_impulse, contact.m_axis);
						auto tangent_impulse = (a2w.rot * (contact.m_impulse - normal_impulse * contact.m_axis)).w0();
						auto relative_velocity = (a2w.rot * contact.m_velocity.LinAt(contact.Point())).w0();
						evt.normal_impulse = normal_impulse;
						memcpy(&evt.tangent_impulse, &tangent_impulse, sizeof(tangent_impulse));
						memcpy(&evt.relative_velocity, &relative_velocity, sizeof(relative_velocity));
						m_events.push_back(evt);
					}
				};

				// Constraint overloads share the buffered event stream and expose only ABI-owned handles.
				engine.ConstraintsBroken += [this](Engine&, std::span<ConstraintBreakEvent const> events)
				{
					for (auto const& event : events)
					{
						auto iter = m_constraint_handles.find(NativeConstraintKey(event.m_constraint));
						if (iter == m_constraint_handles.end())
							continue;

						m_events.push_back(PhysicsEvent{
							.header = {sizeof(PhysicsEvent), PHYSICS_STRUCT_VERSION},
							.type = PhysicsEventType::ConstraintBreak,
							.point_count = 0,
							.body_a = {},
							.body_b = {},
							.normal = {},
							.points = {},
							.depth = 0.0f,
							.material_a = 0,
							.material_b = 0,
							.child_a = PHYSICS_NO_CHILD,
							.child_b = PHYSICS_NO_CHILD,
							.constraint = iter->second,
							.break_force = event.m_force,
							.break_torque = event.m_torque,
							.substep_index = event.m_substep_index,
							.reserved = 0,
						});
					}
				};

				// Bounded coupled-solver rejections are post-publication events and require no caller-owned object handles.
				engine.CoupledConstraintFailures += [this](Engine&, std::span<CoupledConstraintFailureEvent const> events)
				{
					for (auto const& event : events)
					{
						m_events.push_back(PhysicsEvent{
							.header = {sizeof(PhysicsEvent), PHYSICS_STRUCT_VERSION},
							.type = PhysicsEventType::CoupledConstraintFailure,
							.point_count = 0,
							.body_a = {},
							.body_b = {},
							.normal = {},
							.points = {},
							.depth = 0.0f,
							.material_a = 0,
							.material_b = 0,
							.child_a = PHYSICS_NO_CHILD,
							.child_b = PHYSICS_NO_CHILD,
							.constraint = {},
							.break_force = 0.0f,
							.break_torque = 0.0f,
							.substep_index = event.m_substep_index,
							.reserved = 0,
							.failure_flags = event.m_failure_flags,
							.failure_phase = event.m_phase,
							.failure_island_index = event.m_island_index,
							.failure_iteration_count = event.m_iteration_count,
							.failure_relaxation = event.m_relaxation,
							.failure_merit_change = event.m_merit_change,
						});
					}
				};
			}
		};

		struct EngineSlot
		{
			std::uint32_t m_generation = 1;

			// Shared rather than unique so a call in progress can pin the record and let the process-wide
			// registry lock go while it works.
			std::shared_ptr<EngineRecord> m_record;
		};

		// Engine slots use a process-level generation because engine handles are not scoped by another object.
		std::uint64_t MakeEngineHandle(std::size_t index, std::uint32_t generation)
		{
			return (std::uint64_t{generation} << 32) | (std::uint64_t{index} + 1);
		}
		std::size_t EngineIndex(PhysicsEngineHandle handle)
		{
			auto index = static_cast<std::uint32_t>(handle);
			if (index == 0)
				throw ApiException(PhysicsStatus::InvalidHandle, "Engine handle is null");

			return static_cast<std::size_t>(index - 1);
		}
		std::uint32_t EngineGeneration(PhysicsEngineHandle handle)
		{
			return static_cast<std::uint32_t>(handle >> 32);
		}

		// Child handles encode an engine cookie as well as slot generation to reject cross-engine use.
		std::uint64_t MakeChildHandle(std::uint16_t cookie, std::size_t index, std::uint32_t generation)
		{
			if (index >= 0xFFFFFFU)
				throw ApiException(PhysicsStatus::InternalError, "Physics handle capacity exhausted");

			return
				(std::uint64_t{cookie} << 48) |
				(std::uint64_t{generation & 0xFFFFFFU} << 24) |
				(std::uint64_t{index} + 1);
		}
		std::uint16_t ChildCookie(std::uint64_t handle)
		{
			return static_cast<std::uint16_t>(handle >> 48);
		}
		std::uint32_t ChildGeneration(std::uint64_t handle)
		{
			return static_cast<std::uint32_t>((handle >> 24) & 0xFFFFFFU);
		}
		std::size_t ChildIndex(std::uint64_t handle)
		{
			auto index = static_cast<std::uint32_t>(handle & 0xFFFFFFU);
			if (index == 0)
				throw ApiException(PhysicsStatus::InvalidHandle, "Physics object handle is null");

			return static_cast<std::size_t>(index - 1);
		}
		void AdvanceGeneration(std::uint32_t& generation)
		{
			generation = (generation + 1) & 0xFFFFFFU;
			if (generation == 0)
				generation = 1;
		}

		// Invoke an ABI implementation with complete C++ exception containment.
		template <typename Func>
		PhysicsStatus ApiCall(Func&& func) noexcept
		{
			try
			{
				SetLastError("");
				func();
				return PhysicsStatus::Success;
			}
			catch (ApiException const& ex)
			{
				SetLastError(ex.what());
				return ex.m_status;
			}
			catch (compute::DeviceRemovedException const& ex)
			{
				SetLastError(ex.what());
				return PhysicsStatus::DeviceRemoved;
			}
			catch (std::exception const& ex)
			{
				SetLastError(ex.what());
				return PhysicsStatus::InternalError;
			}
			catch (...)
			{
				SetLastError("Unknown native physics failure");
				return PhysicsStatus::InternalError;
			}
		}

		// Validate the common size/version prefix while allowing future callers to append fields.
		template <typename T>
		T const& RequireStruct(T const* value)
		{
			if (value == nullptr)
				throw ApiException(PhysicsStatus::InvalidArgument, "Required structure pointer is null");
			if (value->header.version != PHYSICS_STRUCT_VERSION || value->header.size < sizeof(T))
				throw ApiException(PhysicsStatus::InvalidStruct, "Structure size or version is incompatible");

			return *value;
		}
		template <typename T>
		T& RequireOutputStruct(T* value)
		{
			if (value == nullptr)
				throw ApiException(PhysicsStatus::InvalidArgument, "Required output structure pointer is null");
			if (value->header.version != PHYSICS_STRUCT_VERSION || value->header.size < sizeof(T))
				throw ApiException(PhysicsStatus::InvalidStruct, "Output structure size or version is incompatible");

			return *value;
		}

		// Take a strong reference to the engine identified by 'handle'.
		// The process-wide registry lock is held only for the handle validation itself, so no caller ever
		// waits on the registry while another engine performs GPU work.
		std::shared_ptr<EngineRecord> PinEngine(PhysicsEngineHandle handle)
		{
			auto dll = PinDll();
			LockGuard lock(dll->m_mutex);
			auto& state = *dll->m_interop;
			auto index = EngineIndex(handle);
			if (index >= state.m_engines.size() || !state.m_engines[index])
				throw ApiException(PhysicsStatus::InvalidHandle, "Engine handle is invalid");

			auto& slot = *state.m_engines[index];
			if (slot.m_generation != EngineGeneration(handle) || !slot.m_record)
				throw ApiException(PhysicsStatus::StaleHandle, "Engine handle is stale");

			return slot.m_record;
		}

		// Clear an engine's registry slot so its handles become stale.
		// Separated from record teardown so the caller can retire the slot while holding only the engine
		// lock, and let the record itself be released after both locks are dropped.
		void RetireEngineSlot(PhysicsEngineHandle handle)
		{
			auto dll = PinDll();
			{
				// Retire the identity while preserving pins held by calls already in progress.
				LockGuard lock(dll->m_mutex);
				auto& state = *dll->m_interop;
				auto index = EngineIndex(handle);
				auto& slot = *state.m_engines.at(index);
				slot.m_record.reset();
				++slot.m_generation;
				if (slot.m_generation == 0)
					slot.m_generation = 1;
			}

			// A finalizer may have released the last context token before the last engine finished closing.
			ReleaseUnusedContext();
		}

		// Claim a checkpoint's engine identity so restored object handles keep working.
		// Cookies must be unique across live engines, so the uniqueness test and the assignment are made
		// together under the registry lock rather than sampling other engines' state unsynchronised.
		void ClaimEngineCookie(EngineRecord& engine, std::uint16_t cookie)
		{
			if (cookie == 0)
				throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint engine identity is null");

			auto dll = PinDll();
			LockGuard lock(dll->m_mutex);
			for (auto const& slot : dll->m_interop->m_engines)
			{
				if (slot->m_record && slot->m_record.get() != &engine && slot->m_record->m_cookie == cookie)
					throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint engine identity is already active");
			}

			engine.m_cookie = cookie;
		}

		// Allocate one nonzero child-handle namespace that cannot alias any live or restored engine.
		std::uint16_t AllocateEngineCookie(InteropState& state)
		{
			auto used = std::bitset<std::numeric_limits<std::uint16_t>::max() + 1>{};
			used.set(0);
			for (auto const& slot : state.m_engines)
			{
				if (slot->m_record)
					used.set(slot->m_record->m_cookie);
			}

			for (auto attempt = std::uint32_t{}; attempt != used.size(); ++attempt)
			{
				auto const cookie = static_cast<std::uint16_t>(state.m_next_cookie++);
				if (!used.test(cookie))
					return cookie;
			}

			throw ApiException(PhysicsStatus::InternalError, "Physics engine identity capacity is exhausted");
		}

		// Scoped access to one engine's state for the duration of an ABI call.
		// Ownership is pinned first and the engine lock is taken only after the registry lock has been
		// released, so the two are never held in that order and destruction cannot pull the record out from
		// under a concurrent call.
		struct EngineScope
		{
			// Declaration order matters: the lock is released before the pin is dropped, so the mutex is
			// never destroyed while still held.
			std::shared_ptr<EngineRecord> m_record;
			std::unique_lock<std::recursive_mutex> m_lock;

			explicit EngineScope(PhysicsEngineHandle handle, bool allow_closing = false)
				: m_record(PinEngine(handle))
				, m_lock(m_record->m_lock)
			{
				if (m_record->m_retired)
					throw ApiException(PhysicsStatus::StaleHandle, "Engine handle is stale");

				if (!allow_closing && (m_record->m_abandoned || m_record->m_engine->Closing()))
					throw ApiException(PhysicsStatus::InternalError, "The engine is closing; retry destruction rather than using it");
			}
			EngineScope(EngineScope&&) = delete;
			EngineScope(EngineScope const&) = delete;
			EngineScope& operator=(EngineScope&&) = delete;
			EngineScope& operator=(EngineScope const&) = delete;

			EngineRecord& operator*() const
			{
				return *m_record;
			}
			EngineRecord* operator->() const
			{
				return m_record.get();
			}
		};

		void RequireOwner(EngineRecord const& engine)
		{
			if (engine.m_owner_thread_id != GetCurrentThreadId())
				throw ApiException(PhysicsStatus::WrongThread, "Mutable physics operation called from a non-owner OS thread");
		}
		void RequireIdle(EngineRecord const& engine)
		{
			if (engine.m_submitted_step != engine.m_completed_step)
				throw ApiException(PhysicsStatus::StepPending, "Physics operation is not valid while a step is pending");
		}

		// Share one caller-owned timeout across all jobs owned by an engine or cleanup pass.
		DWORD RemainingTimeout(DWORD timeout, ULONGLONG started)
		{
			// INFINITE is an explicit caller choice; finite waits cannot restart at each child.
			auto const elapsed = GetTickCount64() - started;
			return timeout == INFINITE ? INFINITE : elapsed >= timeout ? 0 : static_cast<DWORD>(timeout - elapsed);
		}

		// Close every independent job before any engine-owned object is released.
		HRESULT CloseEngine(EngineRecord& record, DWORD timeout)
		{
			// A partial close rejects all subsequent normal engine calls.
			return record.m_engine->TryClose(timeout);
		}

		// Translate close results without implying that a failed or timed-out operation released ownership.
		void RequireClosed(HRESULT result)
		{
			// Keep timeout distinct from a failed host wait so callers can choose their own retry policy.
			if (result == S_FALSE)
				throw ApiException(PhysicsStatus::Timeout, "GPU cleanup timed out; ownership is retained for retry");

			Check(result, "GPU cleanup failed; ownership is retained for retry");
		}

		template <typename T>
		std::pair<T&, std::size_t> RequireChild(EngineRecord& engine, std::uint64_t handle, std::vector<ObjectSlot<T>>& slots)
		{
			if (ChildCookie(handle) != engine.m_cookie)
				throw ApiException(PhysicsStatus::InvalidHandle, "Object belongs to a different physics engine");

			auto index = ChildIndex(handle);
			if (index >= slots.size())
				throw ApiException(PhysicsStatus::InvalidHandle, "Physics object handle is invalid");

			auto& slot = slots[index];
			if ((slot.m_generation & 0xFFFFFFU) != ChildGeneration(handle) || !slot.m_object)
				throw ApiException(PhysicsStatus::StaleHandle, "Physics object handle is stale");

			return {*slot.m_object, index};
		}
		ShapeRecord& RequireShape(EngineRecord& engine, PhysicsShapeHandle handle)
		{
			return RequireChild(engine, handle, engine.m_shapes).first;
		}
		BodyRecord& RequireBody(EngineRecord& engine, PhysicsBodyHandle handle)
		{
			return RequireChild(engine, handle, engine.m_bodies).first;
		}

		// Resolve one engine-owned articulation after validating its cookie, slot, and generation.
		ArticulationRecord& RequireArticulation(EngineRecord& engine, PhysicsArticulationHandle handle)
		{
			return RequireChild(engine, handle, engine.m_articulations).first;
		}

		// Resolve one ABI-owned persistent constraint after validating its cookie, slot, and generation.
		ConstraintRecord& RequireConstraint(EngineRecord& engine, PhysicsConstraintHandle handle)
		{
			return RequireChild(engine, handle, engine.m_constraints).first;
		}

		// Allocate from an inactive generation slot before growing the registry.
		template <typename T>
		std::pair<ObjectSlot<T>&, std::size_t> AllocateSlot(std::vector<ObjectSlot<T>>& slots)
		{
			for (auto i = std::size_t{}; i != slots.size(); ++i)
			{
				if (!slots[i].m_object)
					return {slots[i], i};
			}

			slots.emplace_back();
			return {slots.back(), slots.size() - 1};
		}

		m4x4 ToNative(PhysicsMatrix4 const& value)
		{
			static_assert(sizeof(value) == sizeof(m4x4));
			auto result = m4x4{};
			memcpy(&result, &value, sizeof(result));
			return result;
		}
		v4 ToNative(PhysicsVector4 const& value)
		{
			static_assert(sizeof(value) == sizeof(v4));
			auto result = v4{};
			memcpy(&result, &value, sizeof(result));
			return result;
		}
		v8force ToForce(PhysicsSpatialVector const& value)
		{
			return v8force{ToNative(value.angular), ToNative(value.linear)};
		}
		v8motion ToMotion(PhysicsSpatialVector const& value)
		{
			return v8motion{ToNative(value.angular), ToNative(value.linear)};
		}
		Inertia ToNative(PhysicsInertia const& value)
		{
			return Inertia{
				ToNative(value.diagonal),
				ToNative(value.products),
				value.centre_of_mass_and_mass.w,
				ToNative(value.centre_of_mass_and_mass).w0()};
		}

		// Copy between ABI and native records whose layouts are deliberately identical.
		template <typename TNative, typename TAbi>
		void CopyLayout(TAbi& dst, TNative const& src)
		{
			static_assert(sizeof(TNative) == sizeof(TAbi));
			memcpy(&dst, &src, sizeof(dst));
		}

		// Preserve the fixed wire/native vector layout without exposing the native SIMD type.
		PhysicsVector4 FromNative(v4 const& value)
		{
			auto result = PhysicsVector4{};
			CopyLayout(result, value);
			return result;
		}

		// Preserve the fixed wire/native matrix layout without exposing the native SIMD type.
		PhysicsMatrix4 FromNative(m4x4 const& value)
		{
			auto result = PhysicsMatrix4{};
			CopyLayout(result, value);
			return result;
		}

		// Return a wire spatial force in angular-then-linear order.
		PhysicsSpatialVector FromNative(v8force const& value)
		{
			return PhysicsSpatialVector{
				.angular = FromNative(value.ang),
				.linear = FromNative(value.lin),
			};
		}

		// Return a wire spatial motion in angular-then-linear order.
		PhysicsSpatialVector FromNative(v8motion const& value)
		{
			return PhysicsSpatialVector{
				.angular = FromNative(value.ang),
				.linear = FromNative(value.lin),
			};
		}

		// Return mass, inertia tensor, and centre of mass in the stable wire representation.
		PhysicsInertia FromNative(Inertia const& value)
		{
			return PhysicsInertia{
				.diagonal = FromNative(value.m_diagonal),
				.products = FromNative(value.m_products),
				.centre_of_mass_and_mass = FromNative(value.m_com_and_mass),
			};
		}

		EngineConfig ToNative(PhysicsEngineConfig const& value)
		{
			auto config = EngineConfig{};
			config.max_collision_pairs = value.max_collision_pairs;
			config.max_collision_events = value.max_collision_events;
			config.max_internal_substeps = value.max_internal_substeps;
			config.sleeping_enabled = value.sleeping_enabled != 0;
			config.sleep_velocity_threshold_lin = value.sleep_velocity_threshold_linear;
			config.sleep_velocity_threshold_ang = value.sleep_velocity_threshold_angular;
			config.sleep_delay_s = value.sleep_delay_seconds;
			config.solver_iterations = value.solver_iterations;
			config.push_out_iterations = value.push_out_iterations;
			config.broadphase_aabb_margin = value.broadphase_aabb_margin;
			config.contact_sort_propagation_scale = value.contact_sort_propagation_scale;
			config.contact_sort_shock_iterations = value.contact_sort_shock_iterations;
			config.contact_sort_shock_alignment = value.contact_sort_shock_alignment;
			config.contact_sort_shock_min_strength = value.contact_sort_shock_min_strength;
			config.contact_sort_shock_decay = value.contact_sort_shock_decay;
			config.penetration_slop = value.penetration_slop;
			config.velocity_baumgarte = value.velocity_baumgarte;
			config.position_slop = value.position_slop;
			config.position_baumgarte = value.position_baumgarte;
			config.contact_slop_scale = value.contact_slop_scale;
			config.support_contact_slop_scale = value.support_contact_slop_scale;
			config.warm_start_scale = value.warm_start_scale;
			config.constraint_relaxation = value.constraint_relaxation;
			config.constraint_coupled_relaxation = value.constraint_coupled_relaxation;
			config.constraint_coupled_backtrack_limit = value.constraint_coupled_backtrack_limit;
			config.constraint_position_relaxation = value.constraint_position_relaxation;
			config.constraint_position_beta = value.constraint_position_beta;
			config.constraint_max_position_speed = value.constraint_max_position_speed;
			config.constraint_regularization = value.constraint_regularization;
			config.constraint_warm_start_factor = value.constraint_warm_start_factor;
			config.deep_penetration_threshold = value.deep_penetration_threshold;
			config.deep_penetration_range = value.deep_penetration_range;
			config.deep_penetration_baumgarte_min = value.deep_penetration_baumgarte_min;
			config.deep_penetration_baumgarte_max = value.deep_penetration_baumgarte_max;
			config.selective_refresh_passes = value.selective_refresh_passes;
			config.selective_refresh_max_pairs = value.selective_refresh_max_pairs;
			config.selective_refresh_body_limit = value.selective_refresh_body_limit;
			config.selective_refresh_contact_limit = value.selective_refresh_contact_limit;
			config.selective_refresh_solver_iterations = value.selective_refresh_solver_iterations;
			config.selective_refresh_position_iterations = value.selective_refresh_position_iterations;
			config.selective_refresh_bias_scale = value.selective_refresh_bias_scale;
			config.selective_refresh_restitution_scale = value.selective_refresh_restitution_scale;
			config.selective_refresh_adaptive_body_limit = value.selective_refresh_adaptive_body_limit;
			config.selective_refresh_adaptive_solver_iterations = value.selective_refresh_adaptive_solver_iterations;
			config.selective_refresh_support_only = value.selective_refresh_support_only != 0;
			config.selective_refresh_resolve_support_only = value.selective_refresh_resolve_support_only != 0;
			config.selective_refresh_depth_slop = value.selective_refresh_depth_slop;
			config.selective_refresh_support_depth_slop = value.selective_refresh_support_depth_slop;
			config.selective_refresh_closing_speed_slop = value.selective_refresh_closing_speed_slop;
			config.selective_refresh_support_alignment = value.selective_refresh_support_alignment;
			config.selective_refresh_aabb_margin = value.selective_refresh_aabb_margin;
			config.world_collision_layer = value.world_collision_layer;
			config.world_collision_mask = value.world_collision_mask;
			return config;
		}

		void FromNative(PhysicsEngineConfig& value, EngineConfig const& config)
		{
			value = {};
			value.header = {sizeof(value), PHYSICS_STRUCT_VERSION};
			value.max_collision_pairs = config.max_collision_pairs;
			value.max_collision_events = config.max_collision_events;
			value.max_internal_substeps = config.max_internal_substeps;
			value.sleeping_enabled = config.sleeping_enabled;
			value.sleep_velocity_threshold_linear = config.sleep_velocity_threshold_lin;
			value.sleep_velocity_threshold_angular = config.sleep_velocity_threshold_ang;
			value.sleep_delay_seconds = config.sleep_delay_s;
			value.solver_iterations = config.solver_iterations;
			value.push_out_iterations = config.push_out_iterations;
			value.broadphase_aabb_margin = config.broadphase_aabb_margin;
			value.contact_sort_propagation_scale = config.contact_sort_propagation_scale;
			value.contact_sort_shock_iterations = config.contact_sort_shock_iterations;
			value.contact_sort_shock_alignment = config.contact_sort_shock_alignment;
			value.contact_sort_shock_min_strength = config.contact_sort_shock_min_strength;
			value.contact_sort_shock_decay = config.contact_sort_shock_decay;
			value.penetration_slop = config.penetration_slop;
			value.velocity_baumgarte = config.velocity_baumgarte;
			value.position_slop = config.position_slop;
			value.position_baumgarte = config.position_baumgarte;
			value.contact_slop_scale = config.contact_slop_scale;
			value.support_contact_slop_scale = config.support_contact_slop_scale;
			value.warm_start_scale = config.warm_start_scale;
			value.constraint_relaxation = config.constraint_relaxation;
			value.constraint_coupled_relaxation = config.constraint_coupled_relaxation;
			value.constraint_coupled_backtrack_limit = config.constraint_coupled_backtrack_limit;
			value.constraint_position_relaxation = config.constraint_position_relaxation;
			value.constraint_position_beta = config.constraint_position_beta;
			value.constraint_max_position_speed = config.constraint_max_position_speed;
			value.constraint_regularization = config.constraint_regularization;
			value.constraint_warm_start_factor = config.constraint_warm_start_factor;
			value.deep_penetration_threshold = config.deep_penetration_threshold;
			value.deep_penetration_range = config.deep_penetration_range;
			value.deep_penetration_baumgarte_min = config.deep_penetration_baumgarte_min;
			value.deep_penetration_baumgarte_max = config.deep_penetration_baumgarte_max;
			value.selective_refresh_passes = config.selective_refresh_passes;
			value.selective_refresh_max_pairs = config.selective_refresh_max_pairs;
			value.selective_refresh_body_limit = config.selective_refresh_body_limit;
			value.selective_refresh_contact_limit = config.selective_refresh_contact_limit;
			value.selective_refresh_solver_iterations = config.selective_refresh_solver_iterations;
			value.selective_refresh_position_iterations = config.selective_refresh_position_iterations;
			value.selective_refresh_bias_scale = config.selective_refresh_bias_scale;
			value.selective_refresh_restitution_scale = config.selective_refresh_restitution_scale;
			value.selective_refresh_adaptive_body_limit = config.selective_refresh_adaptive_body_limit;
			value.selective_refresh_adaptive_solver_iterations = config.selective_refresh_adaptive_solver_iterations;
			value.selective_refresh_support_only = config.selective_refresh_support_only;
			value.selective_refresh_resolve_support_only = config.selective_refresh_resolve_support_only;
			value.selective_refresh_depth_slop = config.selective_refresh_depth_slop;
			value.selective_refresh_support_depth_slop = config.selective_refresh_support_depth_slop;
			value.selective_refresh_closing_speed_slop = config.selective_refresh_closing_speed_slop;
			value.selective_refresh_support_alignment = config.selective_refresh_support_alignment;
			value.selective_refresh_aabb_margin = config.selective_refresh_aabb_margin;
			value.world_collision_layer = config.world_collision_layer;
			value.world_collision_mask = config.world_collision_mask;
		}

		// Translate shared optional-lane work and storage costs to fixed-width ABI fields.
		PhysicsFeatureResourceDiagnostics ToAbi(FeatureResourceStats const& value)
		{
			return PhysicsFeatureResourceDiagnostics{
				.dispatch_count = value.m_dispatch_count,
				.reserved = 0,
				.logical_bytes = value.m_logical_bytes,
				.allocated_bytes = value.m_allocated_bytes,
			};
		}

		// Translate persistent-constraint usage and retained capacities to the public diagnostics record.
		PhysicsConstraintFeatureDiagnostics ToAbi(ConstraintFeatureStats const& value)
		{
			return PhysicsConstraintFeatureDiagnostics{
				.declared_count = value.m_declared_count,
				.active_count = value.m_active_count,
				.breakable_count = value.m_breakable_count,
				.slot_capacity = value.m_slot_capacity,
				.body_capacity = value.m_body_capacity,
				.break_capacity = value.m_break_capacity,
				.resources = ToAbi(value.m_resources),
			};
		}

		// Translate reduced-coordinate topology dimensions and storage costs to fixed-width ABI fields.
		PhysicsArticulationFeatureDiagnostics ToAbi(ArticulationFeatureStats const& value)
		{
			return PhysicsArticulationFeatureDiagnostics{
				.articulation_count = value.m_articulation_count,
				.link_count = value.m_link_count,
				.dof_count = value.m_dof_count,
				.position_count = value.m_position_count,
				.velocity_count = value.m_velocity_count,
				.articulation_capacity = value.m_articulation_capacity,
				.link_capacity = value.m_link_capacity,
				.dof_capacity = value.m_dof_capacity,
				.position_capacity = value.m_position_capacity,
				.velocity_capacity = value.m_velocity_capacity,
				.resources = ToAbi(value.m_resources),
			};
		}

		// Translate coupled persistent/contact topology bounds and resource costs to the public record.
		PhysicsCoupledFeatureDiagnostics ToAbi(CoupledFeatureStats const& value)
		{
			return PhysicsCoupledFeatureDiagnostics{
				.constraint_count = value.m_constraint_count,
				.constraint_slot_capacity = value.m_constraint_slot_capacity,
				.target_capacity = value.m_target_capacity,
				.island_capacity = value.m_island_capacity,
				.island_block_capacity = value.m_island_block_capacity,
				.contact_capacity = value.m_contact_capacity,
				.contact_target_capacity = value.m_contact_target_capacity,
				.contact_participant_capacity = value.m_contact_participant_capacity,
				.contact_tree_capacity = value.m_contact_tree_capacity,
				.reserved = 0,
				.resources = ToAbi(value.m_resources),
			};
		}

		// Translate the packed output and sole-readback boundary accounting to the public record.
		PhysicsFrameOutputFeatureDiagnostics ToAbi(FrameOutputFeatureStats const& value)
		{
			return PhysicsFrameOutputFeatureDiagnostics{
				.body_count = value.m_body_count,
				.event_capacity = value.m_event_capacity,
				.articulation_count = value.m_articulation_count,
				.constraint_break_count = value.m_constraint_break_count,
				.coupled_failure_count = value.m_coupled_failure_count,
				.dispatch_count = value.m_dispatch_count,
				.readback_count = value.m_readback_count,
				.reserved1 = 0,
				.logical_bytes = value.m_logical_bytes,
				.allocated_bytes = value.m_allocated_bytes,
				.readback_bytes = value.m_readback_bytes,
			};
		}

		// Translate terminal bounded failure details without exposing native enum layout.
		PhysicsStepFailureDiagnostics ToAbi(StepFailureStats const& value)
		{
			return PhysicsStepFailureDiagnostics{
				.reason = static_cast<std::int32_t>(value.m_reason),
				.substep_index = value.m_substep_index,
				.item_index = value.m_item_index,
				.status = value.m_status,
				.iteration_count = value.m_iteration_count,
				.reserved = 0,
				.identity = value.m_identity,
				.residual = value.m_residual,
				.reserved1 = 0,
			};
		}

		// Require a material slot that can be indexed safely by both CPU and GPU material arrays.
		void RequireMaterialId(std::int32_t material_id)
		{
			if (material_id < 0 || material_id >= Material::MaxMaterialId)
				throw ApiException(PhysicsStatus::InvalidArgument, "Material ID is out of range");
		}

		// Convert an ABI surface sampling description to a sample policy, replacing zero fields with their defaults (see SurfaceSamplingDesc).
		// 'default_spacing' is the owner's default spacing. Invalid values are reported as InvalidArgument.
		surface::SamplePolicy ToSamplePolicy(SurfaceSamplingDesc const& desc, float default_spacing)
		{
			// Reject reserved fields so they remain available for future use.
			if (desc.reserved != 0)
				throw ApiException(PhysicsStatus::InvalidArgument, "Invalid surface sampling reserved field");

			// Apply the zero defaults, then let the policy check its own invariants.
			auto const min_spacing = desc.min_spacing == 0 ? default_spacing : desc.min_spacing;
			auto const policy = surface::SamplePolicy{
				.m_finest_detail = desc.finest_detail == 0 ? std::numeric_limits<float>::infinity() : desc.finest_detail,
				.m_min_spacing = min_spacing,
				.m_max_spacing = desc.max_spacing == 0 ? min_spacing : desc.max_spacing,
			};
			try
			{
				policy.Validate();
			}
			catch (std::invalid_argument const& ex)
			{
				throw ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
			return policy;
		}

		// Convert the ABI terrain description to the landscape configuration. Every field is transferred so library defaults cannot alter a caller's recipe.
		// Only the ABI-owned fields are checked here; the landscape validates the values when it is constructed.
		terrain::landscape::BaselineSurfaceConfig ToBaselineSurfaceConfig(TerrainDesc const& desc)
		{
			// The material must index the material arrays.
			RequireMaterialId(desc.material_id);

			auto band = [](TerrainBand const& b)
			{
				// Ordinary bands ignore the mountain-only roundness and weight gain.
				if (b.reserved != 0)
					throw ApiException(PhysicsStatus::InvalidArgument, "Invalid terrain band reserved field");

				return terrain::landscape::FractalConfig{b.amplitude, b.wavelength, b.octaves, b.lacunarity, b.persistence};
			};
			auto const warp = band(desc.domain_warp);
			auto const mountains = band(desc.mountains);
			return terrain::landscape::BaselineSurfaceConfig{
				.m_seed = desc.seed,
				.m_material_id = desc.material_id,
				.m_supported_coordinate_abs_m = desc.supported_coordinate,
				.m_sea_level_bias_m = desc.sea_level_bias,
				.m_uplift_height_m = desc.uplift_height,
				.m_mountain_base_height_m = desc.mountain_base,
				.m_basin_depth_m = desc.basin_depth,
				.m_basin_threshold = desc.basin_threshold,
				.m_regional_base = band(desc.regional_base),
				.m_region_selector = band(desc.region_selector),
				.m_region_uplift = band(desc.region_uplift),
				.m_domain_warp = {warp.m_amplitude, warp.m_wavelength_m, warp.m_octave_count, warp.m_lacunarity, warp.m_persistence},
				.m_plains = band(desc.plains),
				.m_hills = band(desc.hills),
				.m_mountains = {mountains.m_amplitude, mountains.m_wavelength_m, mountains.m_octave_count, mountains.m_lacunarity, mountains.m_persistence, desc.mountains.roundness, desc.mountains.weight_gain},
				.m_basin_selector = band(desc.basin_selector),
			};
		}

		// Construct a landscape surface, reporting configuration errors as invalid arguments.
		terrain::landscape::BaselineSurface MakeBaselineSurface(TerrainDesc const& desc)
		{
			// Conversion errors already carry their status; only library validation needs translating.
			auto config = ToBaselineSurfaceConfig(desc);
			try
			{
				return terrain::landscape::BaselineSurface(config);
			}
			catch (std::exception const& ex)
			{
				throw ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		}

		// Copy caller decal records into library decals. Validation happens where the decals are applied.
		std::vector<terrain::landscape::TerrainDecal> ToTerrainDecals(TerrainDecalDesc const* decals, std::uint32_t count)
		{
			if (count != 0 && decals == nullptr)
				throw ApiException(PhysicsStatus::InvalidArgument, "Terrain decals are required when the count is not zero");

			auto result = std::vector<terrain::landscape::TerrainDecal>(count);
			for (auto i = std::uint32_t{}; i != count; ++i)
			{
				auto const& d = decals[i];
				result[i] = {.m_centre = terrain::v2d{d.centre.x, d.centre.y}, .m_pad_radius = d.pad_radius, .m_blend_radius = d.blend_radius, .m_height = d.height, .m_user = d.user};
			}
			return result;
		}

		// Copy caller exclusion records into library volumes. Each record's header is checked here; shape validation happens where the volumes are applied.
		void ToExclusionVolumes(ExclusionVolumes& result, ExclusionVolumeDesc const* volumes, std::uint32_t count)
		{
			// Check the array and every header, and count the hull points so the point storage never reallocates while spans refer to it.
			if (count != 0 && volumes == nullptr)
				throw ApiException(PhysicsStatus::InvalidArgument, "Exclusion volumes are required when the count is not zero");

			auto point_count = std::size_t{};
			for (auto i = std::uint32_t{}; i != count; ++i)
			{
				auto const& d = volumes[i];
				if (d.header.version != PHYSICS_STRUCT_VERSION || d.header.size != sizeof(ExclusionVolumeDesc))
					throw ApiException(PhysicsStatus::InvalidStruct, "Exclusion volume size or version is incompatible");
				if (d.shape == EExclusionShape::ConvexHull && d.hull_point_count != 0 && d.hull_points == nullptr)
					throw ApiException(PhysicsStatus::InvalidArgument, "Exclusion hull points are required when the hull point count is not zero");
				if (d.shape == EExclusionShape::ConvexHull)
					point_count += d.hull_point_count;
			}

			// Convert each record. Enum values are passed through unchanged so the library reports unknown shapes and masks.
			result.m_volumes.clear();
			result.m_points.clear();
			result.m_volumes.reserve(count);
			result.m_points.reserve(point_count);
			for (auto i = std::uint32_t{}; i != count; ++i)
			{
				// Hull points are copied into the shared storage and referenced by span; other shapes have none.
				auto const& d = volumes[i];
				auto hull = std::span<terrain::v3d const>{};
				if (d.shape == EExclusionShape::ConvexHull)
				{
					auto const first = result.m_points.size();
					for (auto j = std::uint32_t{}; j != d.hull_point_count; ++j)
						result.m_points.push_back(terrain::v3d{d.hull_points[3 * j + 0], d.hull_points[3 * j + 1], d.hull_points[3 * j + 2]});

					hull = std::span<terrain::v3d const>{result.m_points.data() + first, d.hull_point_count};
				}
				result.m_volumes.push_back(geometry::ExclusionVolume{
					.m_shape = static_cast<geometry::EExclusionShape>(d.shape),
					.m_mask = static_cast<std::uint32_t>(d.mask),
					.m_position = terrain::v3d{d.position[0], d.position[1], d.position[2]},
					.m_rotation = math::Quat<double>{d.rotation[0], d.rotation[1], d.rotation[2], d.rotation[3]},
					.m_radius = d.radius,
					.m_half_extents = terrain::v3d{d.half_extents[0], d.half_extents[1], d.half_extents[2]},
					.m_half_length = d.half_length,
					.m_hull_points = hull,
				});
			}
		}

		// Copy a blob into a caller buffer, reporting its size first so callers can size their buffer from a failed query.
		void CopyBlob(std::span<std::byte const> blob, void* buffer, std::uint32_t capacity, std::uint32_t* required, char const* what)
		{
			// Sizes are reported in 32 bits, so larger blobs are an internal limit rather than a caller error.
			if (blob.size() > std::numeric_limits<std::uint32_t>::max())
				throw ApiException(PhysicsStatus::InternalError, std::format("{} blob exceeds 4 GB", what));

			*required = static_cast<std::uint32_t>(blob.size());
			if (buffer == nullptr || capacity < blob.size())
				throw ApiException(PhysicsStatus::BufferTooSmall, std::format("{} buffer is smaller than the blob", what));

			memcpy(buffer, blob.data(), blob.size());
		}

		PhysicsShapeCommon const& RequireShapeCommon(PhysicsShapeCommon const* common)
		{
			auto const& value = RequireStruct(common);
			RequireMaterialId(value.material_id);
			return value;
		}

		template <typename T>
		T const& RequireShapeDesc(T const* value)
		{
			if (value == nullptr)
				throw ApiException(PhysicsStatus::InvalidArgument, "Required shape description pointer is null");
			if (value->common.header.version != PHYSICS_STRUCT_VERSION || value->common.header.size < sizeof(T))
				throw ApiException(PhysicsStatus::InvalidStruct, "Shape description size or version is incompatible");

			RequireMaterialId(value->common.material_id);
			return *value;
		}

		// Store a complete location-independent shape blob in a generation slot.
		PhysicsShapeHandle StoreShape(EngineRecord& engine, byte_data<16> data)
		{
			auto [slot, index] = AllocateSlot(engine.m_shapes);
			slot.m_object = std::make_unique<ShapeRecord>();
			slot.m_object->m_data = std::move(data);
			return MakeChildHandle(engine.m_cookie, index, slot.m_generation);
		}

		template <collision::ShapeType TShape>
		PhysicsShapeHandle StoreShape(EngineRecord& engine, TShape const& shape)
		{
			auto data = byte_data<16>{};
			data.push_back({byte_ptr(&shape), static_cast<std::size_t>(shape.m_base.m_size)});
			return StoreShape(engine, std::move(data));
		}

		// Return the number of convex leaves that 'shape' contributes to a collision model.
		// Compounds contribute the leaves of their whole subtree because nested arrays are flattened.
		int CountShapeLeaves(collision::Shape const& shape)
		{
			if (shape.m_type != collision::EShape::Array)
				return 1;

			auto count = 0;
			auto const& arr = collision::shape_cast<collision::ShapeArray>(shape);
			for (auto const* child = arr.begin(), *end = arr.end(); child != end; child = collision::next(child))
				count += CountShapeLeaves(*child);

			return count;
		}

		// Compose 'p2r' through a copied shape subtree so it reads correctly under a new parent.
		// A shape-to-root transform is absolute within its owning root rather than relative to its immediate
		// parent, so every node in the subtree has to be rebased, not just the node being attached.
		void RebaseShapeTree(collision::Shape& shape, m4x4 const& p2r)
		{
			shape.m_s2r = p2r * shape.m_s2r;
			if (shape.m_type != collision::EShape::Array)
				return;

			auto& arr = collision::shape_cast<collision::ShapeArray>(shape);
			for (auto* child = arr.begin(), *end = arr.end(); child != end; child = collision::next(child))
				RebaseShapeTree(*child, p2r);
		}

		PhysicsBodyFlags BodyFlags(BodyRecord const& record)
		{
			auto flags = PhysicsBodyFlags::None;
			if (record.m_enabled) flags = static_cast<PhysicsBodyFlags>(static_cast<std::uint32_t>(flags) | static_cast<std::uint32_t>(PhysicsBodyFlags::Enabled));
			if (record.m_body->Sleeping()) flags = static_cast<PhysicsBodyFlags>(static_cast<std::uint32_t>(flags) | static_cast<std::uint32_t>(PhysicsBodyFlags::Sleeping));
			if (record.m_body->NeverSleep()) flags = static_cast<PhysicsBodyFlags>(static_cast<std::uint32_t>(flags) | static_cast<std::uint32_t>(PhysicsBodyFlags::NeverSleep));
			if (record.m_body->IgnoreWater()) flags = static_cast<PhysicsBodyFlags>(static_cast<std::uint32_t>(flags) | static_cast<std::uint32_t>(PhysicsBodyFlags::IgnoreWater));
			return flags;
		}

		// Every body flag that callers may set.
		constexpr std::uint32_t KnownBodyFlags =
			static_cast<std::uint32_t>(PhysicsBodyFlags::Enabled) |
			static_cast<std::uint32_t>(PhysicsBodyFlags::Sleeping) |
			static_cast<std::uint32_t>(PhysicsBodyFlags::NeverSleep) |
			static_cast<std::uint32_t>(PhysicsBodyFlags::IgnoreWater);
		// Test one strongly typed ABI flag without relying on enum arithmetic operators.
		template <typename TEnum>
		bool HasFlag(TEnum flags, TEnum bit)
		{
			return (static_cast<std::uint32_t>(flags) & static_cast<std::uint32_t>(bit)) != 0;
		}

		// Reject flag bits that this ABI version does not define.
		template <typename TEnum>
		void RequireKnownFlags(TEnum flags, std::uint32_t known, char const* name)
		{
			if ((static_cast<std::uint32_t>(flags) & ~known) != 0)
				throw ApiException(PhysicsStatus::InvalidArgument, std::format("{} contains unknown flag bits", name));
		}

		// Sleeping and NeverSleep describe mutually exclusive policies and must be rejected before native state changes.
		template <typename TEnum>
		void RequireConsistentSleepFlags(TEnum flags, TEnum sleeping, TEnum never_sleep, char const* name)
		{
			if (HasFlag(flags, sleeping) && HasFlag(flags, never_sleep))
				throw ApiException(PhysicsStatus::InvalidArgument, std::format("{} cannot request Sleeping and NeverSleep together", name));
		}

		// Reject unknown body participation modes before constructing or mutating native state.
		ERigidBodyMotion RequireMotionType(PhysicsMotionType motion_type)
		{
			switch (motion_type)
			{
				case PhysicsMotionType::Static:
				{
					return ERigidBodyMotion::Static;
				}
				case PhysicsMotionType::Dynamic:
				{
					return ERigidBodyMotion::Dynamic;
				}
				case PhysicsMotionType::Kinematic:
				{
					return ERigidBodyMotion::Kinematic;
				}
				default:
				{
					throw ApiException(PhysicsStatus::InvalidArgument, "Body motion type is invalid");
				}
			}
		}

		// Convert a native motion type to its ABI value.
		PhysicsMotionType ToAbi(ERigidBodyMotion motion)
		{
			switch (motion)
			{
				case ERigidBodyMotion::Static:
				{
					return PhysicsMotionType::Static;
				}
				case ERigidBodyMotion::Dynamic:
				{
					return PhysicsMotionType::Dynamic;
				}
				case ERigidBodyMotion::Kinematic:
				{
					return PhysicsMotionType::Kinematic;
				}
				default:
				{
					throw std::invalid_argument("Unknown rigid body motion type");
				}
			}
		}

		// Dynamic bodies must have a finite, positive mass; a static or kinematic body can store an immovable mass.
		void RequireBodyMass(ERigidBodyMotion motion, PhysicsInertia const& inertia)
		{
			// Only dynamic bodies are moved by their mass properties
			if (motion != ERigidBodyMotion::Dynamic)
				return;

			auto const mass = inertia.centre_of_mass_and_mass.w;
			if (!(mass > 0.0f && mass < InfiniteMass))
				throw ApiException(PhysicsStatus::InvalidArgument, "Dynamic body state needs a finite, positive mass");
		}

		// Return one stable native link handle from the ABI's immutable topological index.
		LinkHandle RequireLink(ArticulationRecord const& record, std::uint32_t link_index)
		{
			if (link_index >= static_cast<std::uint32_t>(record.m_articulation->LinkCount()))
				throw ApiException(PhysicsStatus::InvalidArgument, "Articulation link index is out of range");

			return record.m_articulation->LinkAt(static_cast<int>(link_index));
		}

		// Translate the wire root policy through an exhaustive switch.
		EArticulationRootType ToNative(PhysicsArticulationRoot value)
		{
			switch (value)
			{
				case PhysicsArticulationRoot::Fixed:
				{
					return EArticulationRootType::Fixed;
				}
				case PhysicsArticulationRoot::Floating:
				{
					return EArticulationRootType::Floating;
				}
				default:
				{
					throw ApiException(PhysicsStatus::InvalidArgument, "Articulation root type is invalid");
				}
			}
		}

		// Translate one wire joint-axis type through an exhaustive switch.
		EArticulationAxisType ToNative(PhysicsArticulationAxis value)
		{
			switch (value)
			{
				case PhysicsArticulationAxis::Revolute:
				{
					return EArticulationAxisType::Revolute;
				}
				case PhysicsArticulationAxis::Prismatic:
				{
					return EArticulationAxisType::Prismatic;
				}
				default:
				{
					throw ApiException(PhysicsStatus::InvalidArgument, "Articulation axis type is invalid");
				}
			}
		}

		// Translate one wire D6 mode through an exhaustive switch.
		EConstraintAxisMode ToNative(PhysicsConstraintMode value)
		{
			switch (value)
			{
				case PhysicsConstraintMode::Free:
				{
					return EConstraintAxisMode::Free;
				}
				case PhysicsConstraintMode::Locked:
				{
					return EConstraintAxisMode::Locked;
				}
				case PhysicsConstraintMode::Limited:
				{
					return EConstraintAxisMode::Limited;
				}
				case PhysicsConstraintMode::Driven:
				{
					return EConstraintAxisMode::Driven;
				}
				default:
				{
					throw ApiException(PhysicsStatus::InvalidArgument, "Constraint axis mode is invalid");
				}
			}
		}

		// Build one native immutable articulation link while retaining its ABI shape identity for ownership checks.
		ArticulationLinkDesc ToNative(EngineRecord& engine, PhysicsArticulationLink const& value, PhysicsShapeHandle& shape_handle)
		{
			RequireKnownFlags(value.flags, static_cast<std::uint32_t>(PhysicsArticulationLinkFlags::CollideParent) | static_cast<std::uint32_t>(PhysicsArticulationLinkFlags::CollideSelf), "Articulation link flags");
			auto shape = static_cast<collision::Shape const*>(nullptr);
			if (value.shape != 0)
			{
				shape = RequireShape(engine, value.shape).Shape();
				shape_handle = value.shape;
			}

			return ArticulationLinkDesc{
				.m_inertia = ToNative(value.inertia),
				.m_shape = shape,
				.m_shape_to_link = ToNative(value.shape_to_link),
				.m_collide_parent = HasFlag(value.flags, PhysicsArticulationLinkFlags::CollideParent),
				.m_collide_self = HasFlag(value.flags, PhysicsArticulationLinkFlags::CollideSelf),
			};
		}

		// Build one native reduced joint from its fixed-size wire representation.
		ArticulationJointDesc ToNative(PhysicsArticulationJoint const& value)
		{
			if (value.dof_count > 6)
				throw ApiException(PhysicsStatus::InvalidArgument, "Articulation joint degree count exceeds six");

			auto result = ArticulationJointDesc{
				.m_joint_to_parent = ToNative(value.joint_to_parent),
				.m_joint_to_child = ToNative(value.joint_to_child),
				.m_axes = {},
				.m_initial_position = {},
				.m_initial_velocity = {},
				.m_dof_count = static_cast<int>(value.dof_count),
			};
			for (auto axis_index = std::uint32_t{}; axis_index != value.dof_count; ++axis_index)
			{
				result.m_axes[axis_index] = ArticulationAxisDesc{
					.m_type = ToNative(value.axis_types[axis_index]),
					.m_axis = ToNative(value.axes[axis_index]),
				};
				result.m_initial_position[axis_index] = value.initial_positions[axis_index];
				result.m_initial_velocity[axis_index] = value.initial_velocities[axis_index];
			}
			return result;
		}

		// Return the flattened non-root joint dimension used by all articulation scalar transfers.
		std::uint32_t JointDofCount(Articulation const& articulation)
		{
			auto count = std::uint32_t{};
			for (auto link_index = 1; link_index != articulation.LinkCount(); ++link_index)
				count += static_cast<std::uint32_t>(articulation.JointDofCount(articulation.LinkAt(link_index)));

			return count;
		}

		// Return current whole-tree participation and sleeping policy in wire flags.
		PhysicsArticulationFlags ArticulationFlags(ArticulationRecord const& record)
		{
			auto flags = PhysicsArticulationFlags::None;
			if (record.m_enabled) flags = static_cast<PhysicsArticulationFlags>(static_cast<std::uint32_t>(flags) | static_cast<std::uint32_t>(PhysicsArticulationFlags::Enabled));
			if (record.m_articulation->Sleeping()) flags = static_cast<PhysicsArticulationFlags>(static_cast<std::uint32_t>(flags) | static_cast<std::uint32_t>(PhysicsArticulationFlags::Sleeping));
			if (record.m_articulation->NeverSleep()) flags = static_cast<PhysicsArticulationFlags>(static_cast<std::uint32_t>(flags) | static_cast<std::uint32_t>(PhysicsArticulationFlags::NeverSleep));
			return flags;
		}

		// Fill whole-tree state without exposing the native articulation identity or storage.
		void FillArticulationState(PhysicsArticulationState& state, PhysicsArticulationHandle handle, ArticulationRecord const& record)
		{
			state = PhysicsArticulationState{
				.header = {sizeof(PhysicsArticulationState), PHYSICS_STRUCT_VERSION},
				.articulation = handle,
				.root_to_world = FromNative(record.m_articulation->RootToWorld()),
				.root_velocity = FromNative(record.m_articulation->RootVelocity()),
				.root_force = FromNative(record.m_articulation->RootForce()),
				.user_tag = record.m_user_tag,
				.link_count = static_cast<std::uint32_t>(record.m_articulation->LinkCount()),
				.joint_dof_count = JointDofCount(*record.m_articulation),
				.flags = ArticulationFlags(record),
				.reserved = 0,
			};
		}

		// Validate all wire articulation state before any native field is changed.
		void ValidateArticulationState(PhysicsArticulationState const& state, PhysicsArticulationHandle handle, ArticulationRecord const& record, float const* positions, float const* velocities, float const* forces, std::uint32_t scalar_count)
		{
			auto const expected_count = JointDofCount(*record.m_articulation);
			if (state.articulation != handle || state.link_count != static_cast<std::uint32_t>(record.m_articulation->LinkCount()) || state.joint_dof_count != expected_count)
				throw ApiException(PhysicsStatus::InvalidArgument, "Articulation state identity or dimensions do not match the target");
			if (scalar_count != expected_count || (scalar_count != 0 && (positions == nullptr || velocities == nullptr || forces == nullptr)))
				throw ApiException(PhysicsStatus::InvalidArgument, "Articulation scalar arrays do not match the topology");
			RequireKnownFlags(state.flags, static_cast<std::uint32_t>(PhysicsArticulationFlags::Enabled) | static_cast<std::uint32_t>(PhysicsArticulationFlags::Sleeping) | static_cast<std::uint32_t>(PhysicsArticulationFlags::NeverSleep), "Articulation state flags");
			RequireConsistentSleepFlags(state.flags, PhysicsArticulationFlags::Sleeping, PhysicsArticulationFlags::NeverSleep, "Articulation state flags");

			auto finite = [](float value) { return IsFinite(value); };
			if ((scalar_count != 0 &&
				(!std::ranges::all_of(std::span{positions, scalar_count}, finite) ||
				 !std::ranges::all_of(std::span{velocities, scalar_count}, finite) ||
				 !std::ranges::all_of(std::span{forces, scalar_count}, finite))) ||
				!IsFinite(ToMotion(state.root_velocity).ang) ||
				!IsFinite(ToMotion(state.root_velocity).lin) ||
				!IsFinite(ToForce(state.root_force).ang) ||
				!IsFinite(ToForce(state.root_force).lin))
				throw ApiException(PhysicsStatus::InvalidArgument, "Articulation state contains a non-finite scalar");
		}

		// Apply one fully validated whole-tree state in stable topological order.
		void ApplyArticulationState(ArticulationRecord& record, PhysicsArticulationState const& state, float const* positions, float const* velocities, float const* forces)
		{
			auto& articulation = *record.m_articulation;
			articulation.RootToWorld(ToNative(state.root_to_world));
			if (articulation.RootType() == EArticulationRootType::Floating)
			{
				articulation.RootVelocity(ToMotion(state.root_velocity));
				articulation.RootForce(ToForce(state.root_force));
			}

			auto scalar_offset = std::uint32_t{};
			for (auto link_index = 1; link_index != articulation.LinkCount(); ++link_index)
			{
				auto link = articulation.LinkAt(link_index);
				auto count = static_cast<std::uint32_t>(articulation.JointDofCount(link));
				if (count == 0)
					continue;

				articulation.JointPosition(link, std::span{positions + scalar_offset, count});
				articulation.JointVelocity(link, std::span{velocities + scalar_offset, count});
				articulation.JointForce(link, std::span{forces + scalar_offset, count});
				scalar_offset += count;
			}

			articulation.NeverSleep(HasFlag(state.flags, PhysicsArticulationFlags::NeverSleep));
			articulation.Sleeping(HasFlag(state.flags, PhysicsArticulationFlags::Sleeping));
			record.m_enabled = HasFlag(state.flags, PhysicsArticulationFlags::Enabled);
			record.m_user_tag = state.user_tag;
		}

		// Translate one scalar wire coordinate into the native D6 representation.
		ConstraintAxisDesc ToNative(PhysicsConstraintAxis const& value)
		{
			return ConstraintAxisDesc{
				.m_mode = ToNative(value.mode),
				.m_limits = {value.lower_limit, value.upper_limit},
				.m_target_position = value.target_position,
				.m_target_velocity = value.target_velocity,
				.m_stiffness = value.stiffness,
				.m_damping = value.damping,
				.m_max_force = value.max_force,
			};
		}

		// Resolve one wire endpoint to a stable native identity and capture the referenced ABI handle.
		BodyFrame ToNative(EngineRecord& engine, PhysicsConstraintFrame const& value, PhysicsBodyHandle& body_ref, PhysicsArticulationHandle& articulation_ref)
		{
			auto body = BodyRef::World();
			switch (value.type)
			{
				case PhysicsConstraintEndpoint::World:
				{
					if (value.object_handle != 0)
						throw ApiException(PhysicsStatus::InvalidArgument, "World constraint endpoint must not name an object");

					break;
				}
				case PhysicsConstraintEndpoint::RigidBody:
				{
					auto handle = static_cast<PhysicsBodyHandle>(value.object_handle);
					auto& record = RequireBody(engine, handle);
					body = BodyRef::Rigid(*record.m_body);
					body_ref = handle;
					break;
				}
				case PhysicsConstraintEndpoint::ArticulationLink:
				{
					auto handle = static_cast<PhysicsArticulationHandle>(value.object_handle);
					auto& record = RequireArticulation(engine, handle);
					body = BodyRef::Link(*record.m_articulation, RequireLink(record, value.link_index));
					articulation_ref = handle;
					break;
				}
				default:
				{
					throw ApiException(PhysicsStatus::InvalidArgument, "Constraint endpoint type is invalid");
				}
			}

			return BodyFrame::FromMatrix(body, ToNative(value.constraint_to_body));
		}

		// Resolve and validate one complete D6 descriptor before mutating persistent storage or references.
		D6ConstraintDesc ToNative(EngineRecord& engine, PhysicsD6Constraint const& value, std::array<PhysicsBodyHandle, 2>& body_refs, std::array<PhysicsArticulationHandle, 2>& articulation_refs, ConstraintRecord const* previous = nullptr)
		{
			// The retained owners keep the accepted endpoints live. Compare both frames against the committed pair, never a pending duplicate.
			RequireKnownFlags(value.flags, static_cast<std::uint32_t>(PhysicsConstraintFlags::Enabled) | static_cast<std::uint32_t>(PhysicsConstraintFlags::CollideConnected), "Constraint flags");
			auto const* stored = previous ? &engine.m_constraint_set.Get(previous->m_constraint) : nullptr;
			auto resolve = [&](PhysicsConstraintFrame const& frame, int index)
			{
				// Only identical wire input can reuse a validated transform, including the full handle generation and articulation link.
				if (previous)
				{
					// A change to either identity or matrix takes the normal checked conversion path.
					auto const& accepted = index == 0 ? previous->m_desc.frame_a : previous->m_desc.frame_b;
					if (memcmp(&frame, &accepted, sizeof(frame)) == 0)
					{
						// Stage the original references too: an earlier entry for this handle may change them during commit.
						body_refs[index] = previous->m_body_refs[index];
						articulation_refs[index] = previous->m_articulation_refs[index];
						return index == 0 ? stored->m_frame_a : stored->m_frame_b;
					}
				}
				return ToNative(engine, frame, body_refs[index], articulation_refs[index]);
			};

			// Axes and limits can change independently of either frame.
			auto result = D6ConstraintDesc{
				.m_frame_a = resolve(value.frame_a, 0),
				.m_frame_b = resolve(value.frame_b, 1),
				.m_linear = {},
				.m_angular = {},
				.m_break_force = value.break_force,
				.m_break_torque = value.break_torque,
				.m_collide_connected = HasFlag(value.flags, PhysicsConstraintFlags::CollideConnected),
				.m_enabled = HasFlag(value.flags, PhysicsConstraintFlags::Enabled),
			};
			for (auto axis_index = 0; axis_index != 3; ++axis_index)
			{
				result.m_linear[axis_index] = ToNative(value.linear[axis_index]);
				result.m_angular[axis_index] = ToNative(value.angular[axis_index]);
			}
			return result;
		}

		// Retain all endpoint owners after the native constraint has accepted its descriptor.
		void RetainConstraintReferences(EngineRecord& engine, ConstraintRecord const& constraint)
		{
			for (auto handle : constraint.m_body_refs)
			{
				if (handle != 0)
					++RequireBody(engine, handle).m_constraint_refs;
			}
			for (auto handle : constraint.m_articulation_refs)
			{
				if (handle != 0)
					++RequireArticulation(engine, handle).m_constraint_refs;
			}
		}

		// Release exactly the references retained for one accepted persistent descriptor.
		void ReleaseConstraintReferences(EngineRecord& engine, ConstraintRecord const& constraint)
		{
			for (auto handle : constraint.m_body_refs)
			{
				if (handle != 0)
					--RequireBody(engine, handle).m_constraint_refs;
			}
			for (auto handle : constraint.m_articulation_refs)
			{
				if (handle != 0)
					--RequireArticulation(engine, handle).m_constraint_refs;
			}
		}

		// Replace the descriptors of several persistent constraints. Every entry is resolved and checked before any constraint changes, so a failure
		// changes nothing.
		void UpdateConstraints(EngineRecord& engine, PhysicsConstraintHandle const* constraints, PhysicsD6Constraint const* descs, std::uint32_t count)
		{
			// Resolve every entry into reusable scratch storage
			auto trace = StepTrace::Get(*engine.m_engine);
			auto start = trace ? StepTrace::Now() : 0;
			if (count != 0 && (constraints == nullptr || descs == nullptr))
				throw ApiException(PhysicsStatus::InvalidArgument, "Constraint update arrays are null");

			auto& scratch = engine.m_constraint_update;
			scratch.m_records.resize(count);
			scratch.m_handles.resize(count);
			scratch.m_descs.resize(count);
			scratch.m_body_refs.assign(count, {});
			scratch.m_articulation_refs.assign(count, {});
			for (std::uint32_t i = 0; i != count; ++i)
			{
				auto const& value = RequireStruct(&descs[i]);
				scratch.m_records[i] = &RequireConstraint(engine, constraints[i]);
				scratch.m_handles[i] = scratch.m_records[i]->m_constraint;
				scratch.m_descs[i] = ToNative(engine, value, scratch.m_body_refs[i], scratch.m_articulation_refs[i], scratch.m_records[i]);
			}

			// The native set checks the whole batch before replacing any descriptor
			if (trace)
				StepTrace::Split(start, trace->m_host.m_convert_ms);

			// Isolate validation and storage from both ABI conversion and endpoint bookkeeping.
			engine.m_constraint_set.Update(std::span{scratch.m_handles}, std::span{scratch.m_descs});
			if (trace)
				StepTrace::Split(start, trace->m_host.m_update_ms);

			// Move the endpoint references to the accepted descriptors. Entries are applied in order, so a repeated constraint keeps its last descriptor.
			for (std::uint32_t i = 0; i != count; ++i)
			{
				// Most updates keep their endpoints, so the reference counts only move when an endpoint changes
				auto& constraint_record = *scratch.m_records[i];
				constraint_record.m_desc = descs[i];
				constraint_record.m_desc.header = {sizeof(PhysicsD6Constraint), PHYSICS_STRUCT_VERSION};
				constraint_record.m_desc.reserved = 0;
				if (constraint_record.m_body_refs == scratch.m_body_refs[i] && constraint_record.m_articulation_refs == scratch.m_articulation_refs[i])
					continue;

				ReleaseConstraintReferences(engine, constraint_record);
				constraint_record.m_body_refs = scratch.m_body_refs[i];
				constraint_record.m_articulation_refs = scratch.m_articulation_refs[i];
				RetainConstraintReferences(engine, constraint_record);
			}
			if (trace)
			{
				// Charge the accepted batch to the next submitted step.
				StepTrace::Split(start, trace->m_host.m_references_ms);
				trace->m_host.m_updates += count;
			}
		}

		// Fill a complete body state without exposing the native body's address.
		void FillBodyState(PhysicsBodyState& state, PhysicsBodyHandle handle, BodyRecord const& record)
		{
			state = {};
			state.header = {sizeof(state), PHYSICS_STRUCT_VERSION};
			state.body = handle;
			state.shape = record.m_shape;
			CopyLayout(state.object_to_world, record.m_body->O2W());
			CopyLayout(state.inertia, Inertia(Invert(record.m_body->DynamicInertiaInvOS()), record.m_body->CentreOfMassOS()));
			CopyLayout(state.momentum, record.m_body->MomentumWS());
			CopyLayout(state.velocity, record.m_body->VelocityWS());
			CopyLayout(state.force, record.m_body->ForceWS());
			CopyLayout(state.gravity, record.m_body->GravityWS());
			state.user_tag = record.m_user_tag;
			state.motion_type = ToAbi(record.m_body->Motion());
			state.flags = BodyFlags(record);
			state.collision_layer = record.m_body->CollisionLayer();
			state.collision_mask = record.m_body->CollisionMask();
		}

		// Accept only a finite, positive uniform shape scale at the ABI or checkpoint boundary.
		float RequireShapeScale(float scale)
		{
			if (!(scale > 0) || !std::isfinite(scale))
				throw ApiException(PhysicsStatus::InvalidArgument, "Shape scale must be finite and positive");

			return scale;
		}

		// Translate the ABI mass distribution before calculating or scaling a prototype's inertia.
		EMassDistribution ToNative(PhysicsBodyMassDistribution distribution)
		{
			switch (distribution)
			{
				case PhysicsBodyMassDistribution::Solid: { return EMassDistribution::Solid; }
				case PhysicsBodyMassDistribution::Shell: { return EMassDistribution::Shell; }
				default: { throw ApiException(PhysicsStatus::InvalidArgument, "Unknown body mass distribution"); }
			}
		}

		// Compute prototype properties about the model origin, with one material density per leaf.
		MassProperties MaterialMassProperties(EngineRecord& record, ShapeRecord const& shape, EMassDistribution distribution)
		{
			// A compound may mix densities. A missing or invalid density cannot define its centre of mass.
			auto density_of = [&](collision::Shape const& leaf)
			{
				auto density = record.m_engine->Material(leaf.m_material_id).m_density;
				if (!(density > 0) || !std::isfinite(density))
					throw ApiException(PhysicsStatus::InvalidArgument, "Material density must be positive and finite");

				return density;
			};
			try
			{
				return CalcMassProperties(*shape.Shape(), density_of, distribution);
			}
			catch (std::invalid_argument const& ex)
			{
				throw ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		}

		// Set a body's mass properties from ABI inertia: the unit inertia at the centre of mass, the offset from the model origin to the centre of mass, and the mass.
		void SetBodyInertia(RigidBody& body, PhysicsInertia const& value, float scale = 1, EMassDistribution distribution = EMassDistribution::Solid)
		{
			// Scaling central unit inertia directly avoids adding and then subtracting the parallel-axis term for offset shapes.
			auto const area = scale * scale;
			auto const com = ToNative(value.centre_of_mass_and_mass).w0() * scale;
			auto const mass = value.centre_of_mass_and_mass.w;
			auto const scaled_mass = mass >= InfiniteMass ? InfiniteMass : mass * MassProperties::MassFactor(scale, distribution);
			body.SetCentralMassProperties(Inertia{ToNative(value.diagonal) * area, ToNative(value.products) * area, scaled_mass}, com);
		}

		// Apply a validated full body state (see RequireBodyMass). The inertia is always stored as the body's own mass properties. Dynamic bodies
		// take 'momentum'; kinematic bodies take 'velocity' as their twist; static bodies have no motion.
		void ApplyBodyState(BodyRecord& record, PhysicsBodyState const& state)
		{
			// Set the pose and mass properties before switching motion type, so the switch uses the new mass
			auto& body = *record.m_body;
			body.O2W(ToNative(state.object_to_world));
			SetBodyInertia(body, state.inertia);

			// Switch motion type and set the matching motion state. The switch clears forces, so forces are set afterwards.
			auto const motion = RequireMotionType(state.motion_type);
			switch (motion)
			{
				case ERigidBodyMotion::Static:
				{
					body.Motion(motion, v8motion{});
					break;
				}
				case ERigidBodyMotion::Dynamic:
				{
					body.Motion(motion, v8motion{});
					body.MomentumWS(ToForce(state.momentum));
					break;
				}
				case ERigidBodyMotion::Kinematic:
				{
					body.Motion(motion, ToMotion(state.velocity));
					break;
				}
				default:
				{
					throw ApiException(PhysicsStatus::InvalidArgument, "Body motion type is invalid");
				}
			}

			// Apply the remaining state. The collision filter wakes the body when it changes, so it is set before the sleep flags.
			body.ForceWS(ToForce(state.force));
			body.GravityWS(ToNative(state.gravity));
			body.CollisionFilter(state.collision_layer, state.collision_mask);
			body.NeverSleep(HasFlag(state.flags, PhysicsBodyFlags::NeverSleep));
			body.IgnoreWater(HasFlag(state.flags, PhysicsBodyFlags::IgnoreWater));
			body.Sleeping(HasFlag(state.flags, PhysicsBodyFlags::Sleeping));
			record.m_enabled = HasFlag(state.flags, PhysicsBodyFlags::Enabled);
			record.m_user_tag = state.user_tag;
		}

		// Only adjacent forces with the same complete handle share a body, motion type and pose.
		bool NextForceOnBody(PhysicsBodyCommand const* commands, std::uint32_t count, std::uint32_t i)
		{
			// Any intervening command ends the run, even if it refers to the same body.
			return i + 1 < count && commands[i + 1].type == PhysicsBodyCommandType::ApplyForce && commands[i + 1].body == commands[i].body;
		}

		// Validate every command before applying any command so a failed batch has no partial effect.
		void ValidateCommands(EngineRecord& engine, PhysicsBodyCommand const* commands, std::uint32_t count)
		{
			if (count != 0 && commands == nullptr)
				throw ApiException(PhysicsStatus::InvalidArgument, "Command buffer is null");

			// A SetMotionType command changes which later commands in the batch are valid. Retain capacity for distinct switches, not the whole batch.
			auto& pending_motion = engine.m_pending_motion;
			pending_motion.clear();
			auto const find_motion = [&](PhysicsBodyHandle handle) -> ERigidBodyMotion*
			{
				// Only switched bodies need an entry, even in a large batch of forces.
				for (auto i = std::size_t{}; i != pending_motion.size(); ++i)
				{
					// The result remains valid until the next insertion.
					if (pending_motion[i].first == handle)
						return &pending_motion[i].second;
				}
				return nullptr;
			};

			for (auto i = std::uint32_t{}; i != count; ++i)
			{
				// Use the latest pending motion, or the body's own motion when no switch precedes this command.
				RequireStruct(&commands[i]);
				auto const& body = *RequireBody(engine, commands[i].body).m_body;
				auto const pending = find_motion(commands[i].body);
				auto const kinematic = (pending ? *pending : body.Motion()) == ERigidBodyMotion::Kinematic;
				switch (commands[i].type)
				{
					case PhysicsBodyCommandType::SetTransform:
					case PhysicsBodyCommandType::SetVelocity:
					case PhysicsBodyCommandType::SetGravity:
					case PhysicsBodyCommandType::SetEnabled:
					case PhysicsBodyCommandType::Wake:
					case PhysicsBodyCommandType::Sleep:
						break;
					case PhysicsBodyCommandType::SetMomentum:
					case PhysicsBodyCommandType::SetForce:
					case PhysicsBodyCommandType::ApplyImpulse:
					{
						// Kinematic bodies are moved only by their twist
						if (kinematic)
							throw ApiException(PhysicsStatus::InvalidArgument, "Kinematic bodies cannot take momentum, forces or impulses");

						break;
					}
					case PhysicsBodyCommandType::SetKinematicTarget:
					{
						if (!kinematic)
							throw ApiException(PhysicsStatus::InvalidArgument, "Kinematic target command requires a kinematic body");

						break;
					}
					case PhysicsBodyCommandType::ApplyForce:
					{
						// Resolve the body and its pending motion once, but validate each load independently.
						if (kinematic)
							throw ApiException(PhysicsStatus::InvalidArgument, "Kinematic bodies cannot take momentum, forces or impulses");

						for (;;)
						{
							// All application points are world-space offsets from the model origin.
							if (commands[i].at.w != 0.0f)
								throw ApiException(PhysicsStatus::InvalidArgument, "Force application point must be an offset from the model origin");

							// Leave the first unrelated command to the outer loop.
							if (!NextForceOnBody(commands, count, i))
								break;

							// A matching handle does not guarantee a compatible record layout.
							RequireStruct(&commands[++i]);
						}
						break;
					}
					case PhysicsBodyCommandType::SetMotionType:
					{
						// Each motion type needs the state it moves with
						auto const motion = RequireMotionType(static_cast<PhysicsMotionType>(commands[i].flags));
						switch (motion)
						{
							case ERigidBodyMotion::Static:
							{
								if (ToMotion(commands[i].value) != v8motion{})
									throw ApiException(PhysicsStatus::InvalidArgument, "A switch to Static cannot take a velocity");

								break;
							}
							case ERigidBodyMotion::Dynamic:
							{
								if (!(body.DynamicInertiaInvOS().InvMass() > 0.0f))
									throw ApiException(PhysicsStatus::InvalidArgument, "A switch to Dynamic needs a body with finite mass");

								break;
							}
							case ERigidBodyMotion::Kinematic:
							{
								break;
							}
							default:
							{
								throw ApiException(PhysicsStatus::InvalidArgument, "Body motion type is invalid");
							}
						}

						// Later commands in the batch see the new motion type
						if (pending)
							*pending = motion;
						else
							pending_motion.emplace_back(commands[i].body, motion);

						break;
					}
					default:
						throw ApiException(PhysicsStatus::InvalidArgument, "Unknown body command type");
				}
			}
		}

		void ApplyCommands(EngineRecord& engine, PhysicsBodyCommand const* commands, std::uint32_t count)
		{
			// Separate the validity pass from mutations without timing individual commands.
			auto trace = StepTrace::Get(*engine.m_engine);
			auto start = trace ? StepTrace::Now() : 0;
			ValidateCommands(engine, commands, count);
			if (trace)
				StepTrace::Split(start, trace->m_host.m_validate_ms);

			// Apply the validated batch in the caller's order.
			for (auto i = std::uint32_t{}; i != count; ++i)
			{
				auto const& command = commands[i];
				auto& record = RequireBody(engine, command.body);
				auto& body = *record.m_body;
				switch (command.type)
				{
					case PhysicsBodyCommandType::SetTransform:
					{
						body.O2W(ToNative(command.transform));
						break;
					}
					case PhysicsBodyCommandType::SetVelocity:
					{
						body.VelocityWS(ToMotion(command.value));
						break;
					}
					case PhysicsBodyCommandType::SetMomentum:
					{
						body.MomentumWS(ToForce(command.value));
						break;
					}
					case PhysicsBodyCommandType::SetForce:
					{
						body.ZeroForces();
						body.ApplyForceWS(ToForce(command.value));
						break;
					}
					case PhysicsBodyCommandType::ApplyForce:
					{
						// A force cannot change the pose. Shift each load to the same centre of mass, preserving rounding and wake behaviour even for cancelling forces.
						auto const com = body.CentreOfMassOffsetWS();
						for (;;)
						{
							// Apply every load in submission order, including any torque supplied at its application point.
							auto const& load = commands[i];
							body.ApplyForceWS(Shift(ToForce(load.value), com - ToNative(load.at)));
							if (!NextForceOnBody(commands, count, i))
								break;

							// The outer loop advances past the last force.
							++i;
						}
						break;
					}
					case PhysicsBodyCommandType::ApplyImpulse:
					{
						auto impulse = ToForce(command.value);
						body.MomentumWS(body.MomentumWS() + impulse);
						break;
					}
					case PhysicsBodyCommandType::SetGravity:
					{
						body.GravityWS(ToNative(command.value.linear));
						break;
					}
					case PhysicsBodyCommandType::SetKinematicTarget:
					{
						// The twist that reaches the target is derived when the step duration is known (see SetKinematicTwists)
						record.m_kinematic_target = ToNative(command.transform);
						break;
					}
					case PhysicsBodyCommandType::SetEnabled:
					{
						// Disabled bodies have no packed pose to drive a local water mask.
						record.m_enabled = command.flags != 0;
						if (!record.m_enabled)
							engine.m_engine->BodyWaterExclusions(body, {});

						break;
					}
					case PhysicsBodyCommandType::Wake:
					{
						body.Wake();
						break;
					}
					case PhysicsBodyCommandType::Sleep:
					{
						body.Sleep();
						break;
					}
					case PhysicsBodyCommandType::SetMotionType:
					{
						// A target set for the old motion type no longer applies
						record.m_kinematic_target.reset();
						auto const motion = RequireMotionType(static_cast<PhysicsMotionType>(command.flags));
						body.Motion(motion, ToMotion(command.value));
						break;
					}
					default:
					{
						throw ApiException(PhysicsStatus::InvalidArgument, "Unknown body command type");
					}
				}
			}
			if (trace)
			{
				// Include separate command batches issued before BeginStep.
				StepTrace::Split(start, trace->m_host.m_apply_ms);
				trace->m_host.m_commands += count;
			}
		}

		// Return the constant twist that moves 'body' from its current pose to 'target' in 'elapsed_seconds'. The angular part takes the shortest rotation,
		// so a target more than half a turn from the current orientation is reached the short way round.
		v8motion KinematicTwistToTarget(RigidBody const& body, m4x4 const& target, float elapsed_seconds)
		{
			// The twist is about the centre of mass, the same point the integrator drifts
			auto const com_os = body.CentreOfMassOS();
			auto const com_now = body.CentreOfMassPositionWS();
			auto const com_target = target.pos + target.rot * com_os;
			auto const rot_delta = target.rot * Transpose(body.O2W().rot);
			auto const ang = LogMap3x3(rot_delta);
			return v8motion{v4{ang.x, ang.y, ang.z, 0} / elapsed_seconds, (com_target - com_now) / elapsed_seconds};
		}

		// Validate, gather every enabled object lane, and submit one frame with all internal substeps GPU-resident.
		void BeginStep(EngineRecord& engine, float elapsed_seconds, double absolute_time_seconds, std::uint32_t substep_count, PhysicsBodyCommand const* commands, std::uint32_t command_count)
		{
			RequireOwner(engine);
			RequireIdle(engine);
			if (!(elapsed_seconds > 0.0f) || !std::isfinite(elapsed_seconds))
				throw ApiException(PhysicsStatus::InvalidArgument, "Step duration must be finite and positive");
			if (substep_count == 0 || substep_count > static_cast<std::uint32_t>(engine.m_engine->Config().max_internal_substeps))
				throw ApiException(PhysicsStatus::InvalidArgument, "Internal substep count is outside the configured bound");

			ApplyCommands(engine, commands, command_count);

			// Stable slot ordering makes replay checksums, topology packing, and event ordering deterministic.
			auto trace = StepTrace::Get(*engine.m_engine);
			auto start = trace ? StepTrace::Now() : 0;
			engine.m_step_bodies.clear();
			engine.m_step_articulations.clear();
			engine.m_events.clear();
			for (auto& slot : engine.m_bodies)
			{
				if (!slot.m_object || !slot.m_object->m_enabled)
					continue;

				// Kinematic targets become the twist that reaches them by the end of this step
				auto& record = *slot.m_object;
				if (record.m_kinematic_target)
					record.m_body->KinematicTwistWS(KinematicTwistToTarget(*record.m_body, *record.m_kinematic_target, elapsed_seconds));

				slot.m_object->m_sleep_before_step = slot.m_object->m_body->Sleeping();
				engine.m_step_bodies.push_back(slot.m_object->m_body.get());
			}
			for (auto& slot : engine.m_articulations)
			{
				if (slot.m_object && slot.m_object->m_enabled)
					engine.m_step_articulations.push_back(slot.m_object->m_articulation.get());
			}

			// Ignore pairs always name live bodies because destroying a body removes its pairs. The engine skips pairs with a disabled body.
			engine.m_step_collision_ignore_pairs.clear();
			for (auto const& [handle_a, handle_b] : engine.m_collision_ignore_pairs)
			{
				engine.m_step_collision_ignore_pairs.push_back(Engine::CollisionIgnorePair{
					.m_body_a = RequireBody(engine, handle_a).m_body.get(),
					.m_body_b = RequireBody(engine, handle_b).m_body.get(),
				});
			}

			if (trace)
			{
				// The native engine interval starts after command application and slot gathering.
				StepTrace::Split(start, trace->m_host.m_gather_ms);
				trace->m_host.m_begin = start;
				trace->m_host.m_time_s = absolute_time_seconds;
			}

			// Publish the ordinal only after successful submission, including a no-work step.
			engine.m_engine->BeginStep(Engine::StepInput{
				.m_bodies = engine.m_step_bodies,
				.m_articulations = engine.m_step_articulations,
				.m_constraints = engine.m_constraint_set.Count() != 0 ? &engine.m_constraint_set : nullptr,
				.m_collision_ignore_pairs = engine.m_step_collision_ignore_pairs,
				.m_elapsed_seconds = elapsed_seconds,
				.m_substep_count = static_cast<int>(substep_count),
				.m_time_s = absolute_time_seconds,
			});
			++engine.m_submitted_step;
			if (trace)
				trace->m_host.m_submitted = StepTrace::Now();
		}

		// Write a completed ordinal and its nested host and device timings without extending PhysicsDiagnostics.
		void WriteStepTrace(EngineRecord& engine, StepTrace& trace) noexcept
		{
			// Detach the counters before formatting so a dropped record cannot contaminate the next step.
			auto end = StepTrace::Now();
			auto h = std::exchange(trace.m_host, StepTrace::Host{});
			try
			{
				// QPC boundaries distinguish the exposed wait from work that can overlap between begin and complete.
				auto const& p = engine.m_engine->LastStepProfile();
				auto const& f = engine.m_engine->LastFeatureStats();
				auto line = std::format("engine={} step={} time_s={:.9f} substeps={} submissions={} flushes={} qpc_hz={} qpc_begin={} qpc_submitted={} qpc_complete={} qpc_unpacked={} qpc_end={}",
					engine.m_cookie, engine.m_completed_step, h.m_time_s, p.m_substep_count, p.m_submission_count, p.m_flush_count, StepTrace::HostFrequency(), h.m_begin, h.m_submitted, h.m_complete, h.m_unpacked, end);
				line += std::format(" slots={} live={} enabled={} declared={} active={} ignored_pairs={} commands={} command_bytes={} updates={} update_bytes={} readback_bytes={}",
					engine.m_bodies.size(), engine.m_body_handles.size(), engine.m_step_bodies.size(), f.m_constraints.m_declared_count, f.m_constraints.m_active_count, engine.m_collision_ignore_pairs.size(),
					h.m_commands, h.m_commands * sizeof(PhysicsBodyCommand), h.m_updates, h.m_updates * (sizeof(PhysicsConstraintHandle) + sizeof(PhysicsD6Constraint)), f.m_frame_output.m_readback_bytes);
				line += std::format(" exclusions={} exclusion_table_bytes={}", h.m_exclusions, h.m_exclusion_bytes);

				// Host stages are elapsed milliseconds. Unpack is inclusive of the readback and event work that follows it in the report.
				line += std::format(" host_convert_ms={:.6f} host_update_ms={:.6f} host_references_ms={:.6f} host_validate_ms={:.6f} host_apply_ms={:.6f} host_gather_ms={:.6f}",
					h.m_convert_ms, h.m_update_ms, h.m_references_ms, h.m_validate_ms, h.m_apply_ms, h.m_gather_ms);
				line += std::format(" host_pack_ms={:.6f} host_constraint_pack_ms={:.6f} host_articulation_pack_ms={:.6f} host_upload_ms={:.6f} host_constraint_upload_ms={:.6f} host_articulation_upload_ms={:.6f}",
					p.m_pack_ms, p.m_constraint_pack_ms, p.m_articulation_pack_ms, p.m_upload_ms, p.m_constraint_upload_ms, p.m_articulation_upload_ms);
				line += std::format(" host_new_frame_ms={:.6f} host_forces_ms={:.6f} host_integrate_ms={:.6f} host_articulation_integrate_ms={:.6f} host_sleep_wake_ms={:.6f} host_selective_ms={:.6f} host_sleep_update_ms={:.6f}",
					p.m_new_frame_ms, p.m_external_forces_ms, p.m_integrate_ms, p.m_articulation_integrate_ms, p.m_sleepwake_ms, p.m_selective_ms, p.m_sleepupdate_ms);
				line += std::format(" host_broadphase_ms={:.6f} host_collide_ms={:.6f} host_solve_ms={:.6f} host_readback_ms={:.6f} host_prepare_ms={:.6f} host_execute_ms={:.6f} host_wait_ms={:.6f} host_reset_ms={:.6f}",
					p.m_broadphase_ms, p.m_collide_ms, p.m_resolve_ms, p.m_readback_ms, p.m_gpu_prepare_ms, p.m_gpu_execute_ms, p.m_gpu_wait_ms, p.m_gpu_reset_ms);
				line += std::format(" host_unpack_ms={:.6f} host_access_ms={:.6f} host_body_copy_ms={:.6f} host_events_ms={:.6f} host_islands_ms={:.6f} host_bodies_ms={:.6f} host_articulations_ms={:.6f} gpu_terrain_ms={:.6f} gpu_water_ms={:.6f}",
					p.m_unpack_ms, p.m_readback_access_ms, p.m_body_readback_copy_ms, p.m_collision_events_ms, p.m_sleep_island_unpack_ms, p.m_body_unpack_ms, p.m_articulation_unpack_ms, p.m_terrain_gpu_ms, p.m_water_gpu_ms);
				trace.AppendDevice(line, *engine.m_engine);
				// A host can unload the DLL without closing its CRT streams. Keep the final completed line readable.
				auto file = StepTrace::Output();
				if (fprintf(file, "%s\n", line.c_str()) < 0 || fflush(file) != 0)
					OutputDebugStringA("Failed to write PR_PHYSICS_TRACE record.\n");
			}
			catch (std::exception const& ex)
			{
				// Diagnostics must not turn a committed simulation step into a failed ABI call.
				OutputDebugStringA(ex.what());
				trace.m_count = 0;
				trace.m_readback = {};
			}
		}

		void CompleteStep(EngineRecord& engine)
		{
			RequireOwner(engine);
			if (engine.m_submitted_step == engine.m_completed_step)
				throw ApiException(PhysicsStatus::NoStepPending, "CompleteStep called without a pending step");

			// Do not charge the caller's intervening work to the exposed fence.
			auto trace = StepTrace::Get(*engine.m_engine);
			if (trace)
				trace->m_host.m_complete = StepTrace::Now();

			try
			{
				// Failures that escape step completion are often GPU-dependent and hard to reproduce, so they may be dumped while the throwing stack still exists.
				RunWithFailureDump([](void* ctx) { static_cast<Engine*>(ctx)->CompleteStep(); }, engine.m_engine.get(), engine.m_engine->Device());
				if (trace)
					trace->m_host.m_unpacked = StepTrace::Now();
			}
			catch (...)
			{
				// Output validation consumes the submitted native frame; synchronize the ABI transaction so cleanup and correction remain possible.
				if (!engine.m_engine->StepPending())
				{
					engine.m_completed_step = engine.m_submitted_step;
					engine.m_events.clear();
					if (trace)
					{
						// Discard diagnostics for a rejected result only after its work has retired.
						trace->m_host = {};
						trace->m_count = 0;
						trace->m_readback = {};
					}
				}
				throw;
			}

			// Kinematic bodies end the step exactly at their targets, removing integration round-off. Targets apply to one step only.
			for (auto& slot : engine.m_bodies)
			{
				if (!slot.m_object || !slot.m_object->m_kinematic_target)
					continue;

				auto& record = *slot.m_object;
				if (record.m_enabled)
					record.m_body->O2W(*record.m_kinematic_target);

				record.m_kinematic_target.reset();
			}

			// Lifecycle events are derived only after native readback has produced the completed state.
			for (auto i = std::size_t{}; i != engine.m_bodies.size(); ++i)
			{
				auto& slot = engine.m_bodies[i];
				if (!slot.m_object || !slot.m_object->m_enabled)
					continue;

				auto sleeping = slot.m_object->m_body->Sleeping();
				if (sleeping == slot.m_object->m_sleep_before_step)
					continue;

				engine.m_events.push_back(PhysicsEvent{
					.header = {sizeof(PhysicsEvent), PHYSICS_STRUCT_VERSION},
					.type = sleeping ? PhysicsEventType::Sleep : PhysicsEventType::Wake,
					.point_count = 0,
					.body_a = MakeChildHandle(engine.m_cookie, i, slot.m_generation),
					.child_a = PHYSICS_NO_CHILD,
					.child_b = PHYSICS_NO_CHILD,
				});
			}
			engine.m_completed_step = engine.m_submitted_step;
			if (trace)
				WriteStepTrace(engine, *trace);
		}

		// Bring the engine to an idle state so that complete, self-consistent results can be serialised.
		// A pending step is drained rather than refused, because the caller has no way to describe a
		// half-submitted step and would otherwise have to complete the step itself just to save state.
		void DrainPendingStep(EngineRecord& engine)
		{
			RequireOwner(engine);
			if (engine.m_submitted_step == engine.m_completed_step)
				return;

			CompleteStep(engine);
		}

		PhysicsBodySnapshot MakeSnapshot(PhysicsBodyHandle handle, BodyRecord const& record)
		{
			auto snapshot = PhysicsBodySnapshot{};
			snapshot.header = {sizeof(snapshot), PHYSICS_STRUCT_VERSION};
			snapshot.body = handle;
			snapshot.shape = record.m_shape;
			CopyLayout(snapshot.object_to_world, record.m_body->O2W());
			CopyLayout(snapshot.momentum, record.m_body->MomentumWS());
			CopyLayout(snapshot.velocity, record.m_body->VelocityWS());
			snapshot.user_tag = record.m_user_tag;
			snapshot.motion_type = ToAbi(record.m_body->Motion());
			snapshot.flags = BodyFlags(record);
			snapshot.collision_layer = record.m_body->CollisionLayer();
			snapshot.collision_mask = record.m_body->CollisionMask();
			return snapshot;
		}

		std::uint64_t HashBytes(std::uint64_t hash, void const* data, std::size_t size)
		{
			auto bytes = static_cast<std::uint8_t const*>(data);
			for (auto i = std::size_t{}; i != size; ++i)
			{
				hash ^= bytes[i];
				hash *= 1099511628211ULL;
			}
			return hash;
		}

		std::uint64_t StateChecksum(EngineRecord const& engine)
		{
			auto hash = 14695981039346656037ULL;
			for (auto i = std::size_t{}; i != engine.m_bodies.size(); ++i)
			{
				auto const& slot = engine.m_bodies[i];
				if (!slot.m_object || !slot.m_object->m_enabled)
					continue;

				auto snapshot = MakeSnapshot(MakeChildHandle(engine.m_cookie, i, slot.m_generation), *slot.m_object);
				hash = HashBytes(hash, &snapshot.body, sizeof(snapshot) - offsetof(PhysicsBodySnapshot, body));
				auto const scale = slot.m_object->m_body->ShapeScale();
				hash = HashBytes(hash, &scale, sizeof(scale));
			}

			// Hash articulation state in stable slot and topology order so deterministic replay covers every simulated degree of freedom.
			for (auto i = std::size_t{}; i != engine.m_articulations.size(); ++i)
			{
				auto const& slot = engine.m_articulations[i];
				if (!slot.m_object)
					continue;

				auto const& record = *slot.m_object;
				auto const& articulation = *record.m_articulation;
				auto const handle = MakeChildHandle(engine.m_cookie, i, slot.m_generation);
				auto const enabled = std::uint32_t{record.m_enabled ? 1U : 0U};
				auto const sleeping = std::uint32_t{articulation.Sleeping() ? 1U : 0U};
				auto const never_sleep = std::uint32_t{articulation.NeverSleep() ? 1U : 0U};
				auto const root_to_world = articulation.RootToWorld();
				auto const root_velocity = articulation.RootVelocity();
				auto const root_force = articulation.RootForce();
				hash = HashBytes(hash, &handle, sizeof(handle));
				hash = HashBytes(hash, &record.m_user_tag, sizeof(record.m_user_tag));
				hash = HashBytes(hash, &enabled, sizeof(enabled));
				hash = HashBytes(hash, &sleeping, sizeof(sleeping));
				hash = HashBytes(hash, &never_sleep, sizeof(never_sleep));
				hash = HashBytes(hash, &root_to_world, sizeof(root_to_world));
				hash = HashBytes(hash, &root_velocity, sizeof(root_velocity));
				hash = HashBytes(hash, &root_force, sizeof(root_force));

				for (auto link_index = 1; link_index != articulation.LinkCount(); ++link_index)
				{
					auto const link = articulation.LinkAt(link_index);
					auto const position = articulation.JointPosition(link);
					auto const velocity = articulation.JointVelocity(link);
					auto const force = articulation.JointForce(link);
					hash = HashBytes(hash, position.data(), position.size_bytes());
					hash = HashBytes(hash, velocity.data(), velocity.size_bytes());
					hash = HashBytes(hash, force.data(), force.size_bytes());
				}
			}
			return hash;
		}

		inline constexpr std::uint64_t CheckpointMagic = 0x3154504B43595052ULL; // "RYPCKPT1"

		struct CheckpointHeader
		{
			std::uint64_t m_magic;
			std::uint32_t m_version;
			std::uint32_t m_header_size;
			std::uint64_t m_total_size;
			std::uint64_t m_payload_checksum;
			std::uint16_t m_engine_cookie;
			std::uint16_t m_reserved0;
			std::uint32_t m_shape_count;
			std::uint32_t m_body_count;
			std::uint32_t m_ignore_pair_count;
			std::uint64_t m_submitted_step;
			std::uint64_t m_completed_step;
			PhysicsEngineConfig m_config;
		};

		struct CheckpointShape
		{
			PhysicsShapeHandle m_handle;
			std::uint32_t m_size;
			std::uint32_t m_child_count;
		};

		struct CheckpointBody
		{
			PhysicsBodyState m_state;
			float m_shape_scale;
		};

		// Determine serialized size, rejecting engine state that the checkpoint format cannot preserve.
		std::uint64_t CheckpointRequiredSize(EngineRecord const& engine)
		{
			// Terrain requires an application-owned recipe and body-state checkpoint until the native format includes it.
			if (engine.m_has_terrain || engine.m_has_cylindrical_boundary)
				throw ApiException(PhysicsStatus::InvalidArgument, "Native checkpoints do not support world surfaces; persist their configurations and body states explicitly");

			// Version three rejects optional topology explicitly rather than silently omitting unrecoverable state.
			if (std::ranges::any_of(engine.m_articulations, [](auto const& slot) { return slot.m_object != nullptr; }) ||
				std::ranges::any_of(engine.m_constraints, [](auto const& slot) { return slot.m_object != nullptr; }))
				throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint serialization does not yet support articulations or persistent constraints");

			auto size = std::uint64_t{sizeof(CheckpointHeader)} +
				std::uint64_t{Material::MaxMaterialId} * sizeof(PhysicsMaterial);
			for (auto const& slot : engine.m_shapes)
			{
				if (slot.m_object)
					size += sizeof(CheckpointShape) +
						slot.m_object->m_data.size() +
						std::uint64_t{slot.m_object->m_children.size()} * sizeof(PhysicsShapeHandle);
			}
			for (auto const& slot : engine.m_bodies)
			{
				if (slot.m_object)
					size += sizeof(CheckpointBody);
			}
			size += std::uint64_t{engine.m_collision_ignore_pairs.size()} * sizeof(PhysicsBodyPair);
			return size;
		}

		template <typename T>
		void WriteCheckpointValue(std::byte*& output, T const& value)
		{
			memcpy(output, &value, sizeof(value));
			output += sizeof(value);
		}

		template <typename T>
		T ReadCheckpointValue(std::byte const*& input, std::byte const* end)
		{
			if (static_cast<std::size_t>(end - input) < sizeof(T))
				throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint is truncated");

			auto value = T{};
			memcpy(&value, input, sizeof(value));
			input += sizeof(value);
			return value;
		}

		// Validate a location-independent shape blob before adopting it into the live registry.
		void ValidateCheckpointShape(std::span<std::byte const> data)
		{
			if (data.size() < sizeof(collision::Shape) || (data.size() & 0xFU) != 0)
				throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint contains an invalid shape size");

			// Validate every nested record before allowing collision code to walk the location-independent blob.
			auto validate = [&](auto const& self, std::span<std::byte const> bytes) -> std::size_t
			{
				if (bytes.size() < sizeof(collision::Shape))
					throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint shape is truncated");

				auto const& shape = *reinterpret_cast<collision::Shape const*>(bytes.data());
				if (shape.m_size < static_cast<int>(sizeof(collision::Shape)) ||
					(shape.m_size & 0xFU) != 0 ||
					static_cast<std::size_t>(shape.m_size) > bytes.size())
					throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint contains an invalid nested shape size");
				if (shape.m_type < collision::EShape::Sphere || shape.m_type >= collision::EShape::NumberOf)
					throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint contains an unknown shape type");
				RequireMaterialId(shape.m_material_id);

				auto minimum_size = std::size_t{};
				switch (shape.m_type)
				{
					case collision::EShape::Sphere: { minimum_size = sizeof(collision::ShapeSphere); break; }
					case collision::EShape::Box: { minimum_size = sizeof(collision::ShapeBox); break; }
					case collision::EShape::Line: { minimum_size = sizeof(collision::ShapeLine); break; }
					case collision::EShape::Triangle: { minimum_size = sizeof(collision::ShapeTriangle); break; }
					case collision::EShape::Polytope: { minimum_size = sizeof(collision::ShapePolytope); break; }
					case collision::EShape::Cylinder: { minimum_size = sizeof(collision::ShapeCylinder); break; }
					case collision::EShape::Array: { minimum_size = sizeof(collision::ShapeArray); break; }
					default: { throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint contains an unsupported shape type"); }
				}
				if (static_cast<std::size_t>(shape.m_size) < minimum_size)
					throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint shape record is smaller than its type");

				if (shape.m_type == collision::EShape::Array)
				{
					if (shape.m_size < static_cast<int>(sizeof(collision::ShapeArray)))
						throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint compound header is truncated");

					auto const& array = reinterpret_cast<collision::ShapeArray const&>(shape);
					if (array.m_num_shapes < 0)
						throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint compound child count is invalid");

					auto offset = sizeof(collision::ShapeArray);
					for (auto i = 0; i != array.m_num_shapes; ++i)
					{
						if (offset >= static_cast<std::size_t>(shape.m_size))
							throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint compound child data is truncated");

						offset += self(self, bytes.subspan(offset, static_cast<std::size_t>(shape.m_size) - offset));
					}
					if (offset != static_cast<std::size_t>(shape.m_size))
						throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint compound size does not match its children");
				}

				return static_cast<std::size_t>(shape.m_size);
			};

			if (validate(validate, data) != data.size())
				throw ApiException(PhysicsStatus::InvalidArgument, "Checkpoint shape size does not match its blob");
		}
	InteropState::InteropState()
		: m_gpu_backends()
		, m_engines()
		, m_next_cookie(1)
		, m_shader_cache()
	{}
	InteropState::~InteropState() = default;
	bool InteropState::HasLiveEngines() const
	{
		return std::ranges::any_of(m_engines, [](auto const& slot)
		{
			return slot->m_record != nullptr;
		});
	}

	// Retain one queue per device for the context lifetime so repeated engine construction cannot exhaust heavyweight D3D12 queue resources.
	InteropGpuBackend& InteropState::GpuBackend(void* external_device)
	{
		assert(external_device != nullptr);

		auto iter = std::ranges::find_if(m_gpu_backends, [=](auto const& backend)
		{
			return
				backend->m_external_device == external_device ||
				backend->m_gpu.device() == external_device;
		});
		if (iter != m_gpu_backends.end())
			return **iter;

		auto backend = std::make_unique<InteropGpuBackend>(external_device);
		auto& result = *backend;
		m_gpu_backends.push_back(std::move(backend));
		return result;
	}

	// Caller-owned vessel geometry with no dependency on the engine registry.
	struct VesselGeometry
	{
		geometry::VesselLoft m_shape;
	};

	// Map geometry diagnostics to the ABI without changing exception handling for the solver.
	template <typename Fn>
	EStatus VesselCall(Fn fn)
	{
		// Preserve thread-local error text for the managed wrapper.
		return ApiCall([&]
		{
			// Only contract errors are attributed to the caller.
			try
			{
				// Construction and read-only queries need no context lock.
				fn();
			}
			catch (std::invalid_argument const& ex)
			{
				// Include the station or cell identified by the geometry compiler.
				throw ApiException(EStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Count variable-sized convex regions and triangles before narrowing to the ABI count.
	template <typename... Groups>
	int VesselPointCount(Groups const&... groups)
	{
		// Every output point belongs to exactly one exported primitive.
		auto total = size_t{};
		auto count = [&](auto const& group)
		{
			// Include each primitive's actual number of vertices.
			for (auto const& primitive : group)
				total += primitive.size();
		};
		(count(groups), ...);
		if (total > INT_MAX)
			throw std::invalid_argument("Vessel exceeds the output vertex limit");

		return int(total);
	}

	// Copy complete primitives only after checking the total vertex count.
	template <typename... Groups>
	void CopyVesselPoints(Vector4* points, int capacity, int* required, int* sizes, Groups const&... groups)
	{
		// Allow a null buffer with zero capacity for sizing.
		if (!required || capacity < 0 || (!points && capacity))
			throw std::invalid_argument("Invalid vessel output buffer or count");

		// Do not partially fill either output.
		*required = VesselPointCount(groups...);
		if (capacity < *required)
			throw ApiException(EStatus::BufferTooSmall, "Vessel vertex buffer too small");

		// Narrow only the final rendering and collision vertices.
		auto copy = [&](auto const& group)
		{
			// Retain the native primitive and vertex ordering.
			for (auto const& primitive : group)
			{
				// Plane sections always contain triangles and need no size table.
				if (sizes)
					*sizes++ = int(primitive.size());

				for (auto p : primitive)
					*points++ = Vector4{float(p.x),float(p.y),float(p.z),1};
			}
		};
		(copy(groups), ...);
	}

	// Return the integrated moment even for empty regions, without manufacturing a centroid.
	VesselFill ToVesselFill(geometry::Reservoir::Fill const& fill)
	{
		// Wire records have no C++ optional or vector members.
		auto p = fill.m_moment;
		return {fill.m_height,fill.m_volume,p.x,p.y,p.z,fill.m_residual,int(fill.m_converged)};
	}

	// The object behind a LandscapeHandle. Immutable after construction, so concurrent sampling needs no lock.
	struct Landscape
	{
		terrain::landscape::BaselineSurface m_surface;
	};

	// The object behind a WindSeaHandle. Engines share the immutable wind sea, so it outlives the handle while any engine uses it.
	struct PreparedWindSea
	{
		std::shared_ptr<terrain::water::WindSea const> m_sea;
	};
}

using namespace pr::physics;

extern "C"
{
	// Compile independent geometry and publish ownership only on success.
	PhysicsStatus __stdcall Physics_VesselCreate(VesselPoint const* points, int count, int stride, double thickness, int include_water, VesselHandle* vessel, VesselInfo* info)
	{
		// No input storage survives this call.
		return VesselCall([&]
		{
			// Count is the total number of landmarks, not the number of sections.
			if (!points || !vessel || !info || stride < 2 || count / stride < 2 || count % stride != 0)
				throw std::invalid_argument("Expected at least two complete vessel sections and output pointers");

			// Keep the ABI independent of native member layout.
			auto stations = std::vector<pr::geometry::VesselLoft::Section>(count / stride);
			for (int i = 0; i != count; ++i)
				stations[i / stride].push_back({points[i].x,points[i].y,points[i].z});

			// Publish exact integrals before any single-precision conversion.
			auto owner = std::make_unique<VesselGeometry>(VesselGeometry{pr::geometry::VesselLoft(stations,thickness,include_water != 0)});
			auto const& shape = owner->m_shape;
			auto vertices = VesselPointCount(shape.Walls(),shape.Faces(),shape.Masks());
			*info = {shape.MaterialVolume(),include_water ? shape.Cavity().Full().m_volume : 0.0,int(shape.Walls().size()),int(shape.Faces().size()),int(shape.Masks().size()),vertices,MaxCompoundChildren};
			*vessel = owner.release();
		});
	}

	// Release caller-owned geometry after the last read.
	void __stdcall Physics_VesselDestroy(VesselHandle vessel)
	{
		// There is no engine ownership to detach.
		delete vessel;
	}

	// Copy the immutable geometry in the order specified by VesselInfo.
	PhysicsStatus __stdcall Physics_VesselCopy(VesselHandle vessel, Vector4* points, int capacity, int* sizes, int size_count, int* required)
	{
		// The three groups share one size check.
		return VesselCall([&]
		{
			// A live handle is required even for sizing.
			if (!vessel)
				throw std::invalid_argument("Vessel is required");

			// Never export pointers into the owner.
			auto const& shape = vessel->m_shape;
			if (!required || size_count < 0 || (!sizes && size_count))
				throw std::invalid_argument("Invalid vessel primitive buffer");

			if (size_t(size_count) < shape.Walls().size()+shape.Faces().size()+shape.Masks().size())
			{
				// A sizing call can omit both buffers.
				*required = VesselPointCount(shape.Walls(),shape.Faces(),shape.Masks());
				throw ApiException(EStatus::BufferTooSmall, "Vessel primitive buffer too small");
			}
			CopyVesselPoints(points,capacity,required,sizes,shape.Walls(),shape.Faces(),shape.Masks());
		});
	}

	// Integrate the cavity below a prescribed local plane.
	PhysicsStatus __stdcall Physics_VesselBelow(VesselHandle vessel, double nx, double ny, double nz, double height, VesselFill* result)
	{
		// No surface storage is needed for integrals.
		return VesselCall([&]
		{
			// Validate the wire pointers before querying the partition.
			if (!vessel || !result)
				throw std::invalid_argument("Vessel and fill output are required");

			// Return local integrals.
			*result = ToVesselFill(vessel->m_shape.Cavity().Below({nx,ny,nz},height));
		});
	}

	// Invert a prescribed volume at a local orientation.
	PhysicsStatus __stdcall Physics_VesselSolve(VesselHandle vessel, double nx, double ny, double nz, double volume, double volume_tol, double height_tol, VesselFill* result)
	{
		// Solver scratch is local to this call.
		return VesselCall([&]
		{
			// Validate the wire pointers before querying the partition.
			if (!vessel || !result)
				throw std::invalid_argument("Vessel and fill output are required");

			// Preserve achieved accuracy rather than claiming the requested volume.
			*result = ToVesselFill(vessel->m_shape.Cavity().Solve({nx,ny,nz},volume,volume_tol,height_tol));
		});
	}

	// Copy triangles for a final local plane.
	PhysicsStatus __stdcall Physics_VesselSection(VesselHandle vessel, double nx, double ny, double nz, double height, Vector4* points, int capacity, int* required)
	{
		// Surface generation is independent of the numerical solve.
		return VesselCall([&]
		{
			// A live handle is required even for sizing.
			if (!vessel)
				throw std::invalid_argument("Vessel is required");

			// Below clears the output. Retain the largest section on this thread until thread exit; no triangles escape the copy.
			thread_local std::vector<pr::geometry::Reservoir::Triangle> triangles;
			vessel->m_shape.Cavity().Below({nx,ny,nz},height,&triangles);
			CopyVesselPoints(points,capacity,required,nullptr,triangles);
		});
	}

	std::uint32_t __stdcall Physics_ApiVersion()
	{
		return PHYSICS_API_VERSION;
	}

	PhysicsStatus __stdcall Physics_StructSize(PhysicsStructId struct_id, std::uint32_t* size)
	{
		return pr::physics::ApiCall([&]
		{
			if (size == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Size output pointer is null");

			switch (struct_id)
			{
				case PhysicsStructId::EngineConfig: *size = sizeof(PhysicsEngineConfig); break;
				case PhysicsStructId::ShapeCommon: *size = sizeof(PhysicsShapeCommon); break;
				case PhysicsStructId::SphereShape: *size = sizeof(PhysicsSphereShape); break;
				case PhysicsStructId::BoxShape: *size = sizeof(PhysicsBoxShape); break;
				case PhysicsStructId::LineShape: *size = sizeof(PhysicsLineShape); break;
				case PhysicsStructId::TriangleShape: *size = sizeof(PhysicsTriangleShape); break;
				case PhysicsStructId::CylinderShape: *size = sizeof(PhysicsCylinderShape); break;
				case PhysicsStructId::TerrainDecal: *size = sizeof(pr::physics::TerrainDecalDesc); break;
				case PhysicsStructId::ExclusionVolume: *size = sizeof(pr::physics::ExclusionVolumeDesc); break;
				case PhysicsStructId::BodyDesc: *size = sizeof(PhysicsBodyDesc); break;
				case PhysicsStructId::BodyState: *size = sizeof(PhysicsBodyState); break;
				case PhysicsStructId::BodyCommand: *size = sizeof(PhysicsBodyCommand); break;
				case PhysicsStructId::BodySnapshot: *size = sizeof(PhysicsBodySnapshot); break;
				case PhysicsStructId::Event: *size = sizeof(PhysicsEvent); break;
				case PhysicsStructId::Diagnostics: *size = sizeof(PhysicsDiagnostics); break;
				case PhysicsStructId::Material: *size = sizeof(PhysicsMaterial); break;
				case PhysicsStructId::ArticulationDesc: *size = sizeof(PhysicsArticulationDesc); break;
				case PhysicsStructId::ArticulationLink: *size = sizeof(PhysicsArticulationLink); break;
				case PhysicsStructId::ArticulationJoint: *size = sizeof(PhysicsArticulationJoint); break;
				case PhysicsStructId::ArticulationState: *size = sizeof(PhysicsArticulationState); break;
				case PhysicsStructId::ArticulationLinkState: *size = sizeof(PhysicsArticulationLinkState); break;
				case PhysicsStructId::D6Constraint: *size = sizeof(PhysicsD6Constraint); break;
				case PhysicsStructId::Terrain: { *size = sizeof(pr::physics::TerrainDesc); break; }
				case PhysicsStructId::CylindricalBoundary: { *size = sizeof(pr::physics::CylindricalBoundaryDesc); break; }
				case PhysicsStructId::Water: { *size = sizeof(pr::physics::WaterDesc); break; }
				case PhysicsStructId::WaterBathymetry: { *size = sizeof(pr::physics::WaterBathymetryDesc); break; }
		case PhysicsStructId::WindSea: { *size = sizeof(pr::physics::WindSeaDesc); break; }
				default: throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Unknown physics structure identifier");
			}
		});
	}

	PhysicsStatus __stdcall Physics_LastError(char* buffer, std::uint32_t capacity, std::uint32_t* required)
	{
		try
		{
			if (required == nullptr)
				return PhysicsStatus::InvalidArgument;

			auto const message = pr::physics::g_error_storage_failed
				? std::string_view("Native error text could not be retained; the original error was written to the debugger and stderr")
				: std::string_view(pr::physics::g_last_error);
			auto size = static_cast<std::uint32_t>(message.size() + 1);
			*required = size;
			if (buffer == nullptr || capacity < size)
				return PhysicsStatus::BufferTooSmall;

			memcpy(buffer, message.data(), size - 1);
			buffer[size - 1] = '\0';
			return PhysicsStatus::Success;
		}
		catch (...)
		{
			return PhysicsStatus::InternalError;
		}
	}

	PhysicsStatus __stdcall Physics_ShaderCacheDirectorySet(pr::physics::DllHandle context, wchar_t const* directory)
	{
		return pr::physics::ApiCall([&]
		{
			// Engines copy the current cache under the registry lock, so replacing it never affects a live engine.
			auto dll = pr::physics::PinDll();
			pr::physics::LockGuard lock(dll->m_mutex);
			if (!dll->m_inits.contains(context))
				throw pr::physics::ApiException(PhysicsStatus::InvalidHandle, "DLL context handle is invalid");
			if (directory != nullptr && *directory == L'\0')
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Shader cache directory is empty");

			dll->m_interop->m_shader_cache = directory != nullptr
				? std::make_shared<pr::compute::shader_cache::ShaderCacheFS>(std::filesystem::path(directory), "physics")
				: nullptr;
		});
	}

	PhysicsStatus __stdcall Physics_FailureDumpDirectorySet(pr::physics::DllHandle context, wchar_t const* directory, std::uint32_t max_dumps, void* writing_event)
	{
		return pr::physics::ApiCall([&]
		{
			// Validate under the registry lock; the dump settings have their own lock because the dump filter cannot take the registry lock.
			auto dll = pr::physics::PinDll();
			pr::physics::LockGuard lock(dll->m_mutex);
			if (!dll->m_inits.contains(context))
				throw pr::physics::ApiException(PhysicsStatus::InvalidHandle, "DLL context handle is invalid");
			if (directory != nullptr && *directory == L'\0')
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Failure dump directory is empty");
			if (directory != nullptr && max_dumps == 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Failure dump limit must be at least one");
			if (directory == nullptr && writing_event != nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Failure dump writing event given while dumps are disabled");

			pr::physics::FailureDumpConfigure(directory != nullptr ? std::filesystem::path(directory) : std::filesystem::path{}, max_dumps, static_cast<HANDLE>(writing_event));
		});
	}

	PhysicsStatus __stdcall Physics_ShaderPrecompile(pr::physics::DllHandle context, int thread_count, int(__stdcall* progress)(void* ctx, int completed, int total), void* ctx)
	{
		return pr::physics::ApiCall([&]
		{
			// Copy the current cache under the registry lock, then compile without holding it so other contexts and engines are not blocked.
			auto dll = pr::physics::PinDll();
			auto cache = std::shared_ptr<pr::physics::IShaderCache>{};
			{
				pr::physics::LockGuard lock(dll->m_mutex);
				if (!dll->m_inits.contains(context))
					throw pr::physics::ApiException(PhysicsStatus::InvalidHandle, "DLL context handle is invalid");
				if (thread_count < 1)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Shader precompile thread count must be at least one");

				cache = dll->m_interop->m_shader_cache;
				if (cache == nullptr)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Shader precompile requires a shader cache directory");
			}

			// Forward progress to the caller; a zero return cancels the remaining kernels.
			auto recipes = pr::physics::ShaderRecipes();
			pr::compute::PrecompileShaders(recipes, *cache, thread_count, [&](int completed, int total)
			{
				return progress == nullptr || progress(ctx, completed, total) != 0;
			});
		});
	}

	PhysicsStatus __stdcall Physics_EngineCreate(pr::physics::DllHandle context, PhysicsEngineConfig const* config, void* external_d3d12_device, PhysicsEngineHandle* engine)
	{
		// A failed creation never publishes an identity, including failure before context validation.
		if (engine != nullptr)
			*engine = 0;

		return pr::physics::ApiCall([&]
		{
			auto dll = pr::physics::PinDll();
			pr::physics::LockGuard lock(dll->m_mutex);
			if (!dll->m_inits.contains(context))
				throw pr::physics::ApiException(PhysicsStatus::InvalidHandle, "DLL context handle is invalid");
			if (engine == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Engine output pointer is null");

			auto native_config = config != nullptr
				? pr::physics::ToNative(pr::physics::RequireStruct(config))
				: pr::physics::EngineConfig{};

			auto& state = *dll->m_interop;
			auto index = std::size_t{};
			for (; index != state.m_engines.size(); ++index)
			{
				if (!state.m_engines[index]->m_record)
					break;
			}
			if (index == state.m_engines.size())
				state.m_engines.push_back(std::make_unique<pr::physics::EngineSlot>());

			auto const cookie = pr::physics::AllocateEngineCookie(state);

			auto& slot = *state.m_engines[index];
			if (external_d3d12_device != nullptr)
			{
				// Engines using an explicit device share its context-owned queue while retaining independent jobs, allocators, fences, and buffers.
				auto& backend = state.GpuBackend(external_d3d12_device);
				slot.m_record = std::make_unique<pr::physics::EngineRecord>(cookie, native_config, state.m_shader_cache, backend.m_gpu.device(), backend.m_gpu.queue());
			}
			else
			{
				// A null device preserves the public contract that each engine owns an independent D3D12 device and queue.
				slot.m_record = std::make_unique<pr::physics::EngineRecord>(cookie, native_config, state.m_shader_cache, nullptr, nullptr);
			}
			*engine = pr::physics::MakeEngineHandle(index, slot.m_generation);
		});
	}

	PhysicsStatus __stdcall Physics_EngineDestroy(PhysicsEngineHandle engine, std::uint32_t timeout_ms)
	{
		return pr::physics::ApiCall([&]
		{
			// A failed close retains its identity and may be retried only by its owner thread.
			auto scope = pr::physics::EngineScope(engine, true);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireClosed(pr::physics::CloseEngine(record, timeout_ms));

			// Retire under the engine lock so a caller that pinned this record concurrently observes a stale
			// handle. The record itself is released when the scope unwinds, after the engine lock is dropped.
			record.m_retired = true;
			pr::physics::RetireEngineSlot(engine);
		});
	}

	void __stdcall Physics_EngineAbandon(PhysicsEngineHandle engine)
	{
		// Finalizers may poll but never impose an unbounded wait or discard ownership after failure.
		auto const status = pr::physics::ApiCall([&]
		{
			// Mark the existing registry entry for collection before performing any fallible work.
			auto record = pr::physics::PinEngine(engine);
			record->m_abandoned = true;
			auto lock = std::unique_lock{record->m_lock, std::try_to_lock};
			if (!lock.owns_lock())
				throw pr::physics::ApiException(PhysicsStatus::Timeout, "An active engine operation retains finalizer cleanup");

			if (record->m_retired)
				return;

			pr::physics::RequireClosed(pr::physics::CloseEngine(*record, 0));
			record->m_retired = true;
			pr::physics::RetireEngineSlot(engine);
		});
		switch (status)
		{
			case PhysicsStatus::Success: { break; }
			default:
			{
				// The message does not allocate and cannot call into a finalized managed runtime.
				OutputDebugStringA("Physics engine cleanup is retained; call Physics_CollectAbandoned to retry.\n");
				fputs("Physics engine cleanup is retained; call Physics_CollectAbandoned to retry.\n", stderr);
				break;
			}
		}
	}

	PhysicsStatus __stdcall Physics_CollectAbandoned(pr::physics::DllHandle context, std::uint32_t timeout_ms, std::uint32_t* remaining)
	{
		return pr::physics::ApiCall([&]
		{
			// Snapshot only the extent of the registry; pin each record separately without allocating a second ownership list.
			auto dll = pr::physics::PinDll();
			auto count = std::size_t{};
			{
				// Validate the host token before attempting cleanup.
				pr::physics::LockGuard lock(dll->m_mutex);
				if (!dll->m_inits.contains(context))
					throw pr::physics::ApiException(PhysicsStatus::InvalidHandle, "DLL context handle is invalid");

				if (remaining == nullptr)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Remaining-cleanup output pointer is null");

				count = dll->m_interop->m_engines.size();
			}
			*remaining = 0;
			auto const started = GetTickCount64();
			auto failure = HRESULT{S_OK};
			for (auto index = std::size_t{}; index != count; ++index)
			{
				// Do not hold the registry lock across GPU waits or another engine's lifetime lock.
				auto record = std::shared_ptr<pr::physics::EngineRecord>{};
				auto handle = PhysicsEngineHandle{};
				{
					// Slot generations keep a concurrent retire/recreate distinct from the pinned record.
					pr::physics::LockGuard lock(dll->m_mutex);
					auto const& slot = *dll->m_interop->m_engines[index];
					record = slot.m_record;
					handle = pr::physics::MakeEngineHandle(index, slot.m_generation);
				}
				if (!record)
					continue;

				auto lock = std::unique_lock{record->m_lock, std::try_to_lock};
				if (!lock.owns_lock())
				{
					// An active operation may be waiting on the GPU. Count its uninspected owner as requiring retry,
					// rather than blocking beyond the caller's budget or falsely reporting that collection finished.
					++*remaining;
					if (!FAILED(failure))
						failure = S_FALSE;

					continue;
				}
				if (record->m_retired)
					continue;

				if (record->m_abandoned)
				{
					// A relinquished engine owns all its children until every independent job is closed.
					auto const result = pr::physics::CloseEngine(*record, pr::physics::RemainingTimeout(timeout_ms, started));
					if (result == S_OK)
					{
						// No caller can use this relinquished identity again.
						record->m_retired = true;
						pr::physics::RetireEngineSlot(handle);
					}
					else
					{
						// Report all remaining owners, while preferring a concrete error over a timeout.
						++*remaining;
						if (!FAILED(failure))
							failure = result;
					}
					continue;
				}
			}
			pr::physics::RequireClosed(failure);
		});
	}

	PhysicsStatus __stdcall Physics_EngineDeviceLeaseAcquire(PhysicsEngineHandle engine, void** d3d12_device)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			if (d3d12_device == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Device output pointer is null");

			auto device = record.m_engine->Device();
			device->AddRef();
			*d3d12_device = device;
		});
	}

	PhysicsStatus __stdcall Physics_EngineConfigGet(PhysicsEngineHandle engine, PhysicsEngineConfig* config)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			if (config == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Configuration output pointer is null");

			pr::physics::FromNative(*config, record.m_engine->Config());
		});
	}

	PhysicsStatus __stdcall Physics_EngineConfigSet(PhysicsEngineHandle engine, PhysicsEngineConfig const* config)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			record.m_engine->Config(pr::physics::ToNative(pr::physics::RequireStruct(config)));
		});
	}

	// Copy a complete terrain recipe into the engine without borrowing caller memory or permitting mutation during a frame.
	PhysicsStatus __stdcall Physics_EngineTerrainSet(PhysicsEngineHandle engine, pr::physics::TerrainDesc const* terrain)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (terrain == nullptr)
			{
				record.m_engine->Terrain(std::nullopt);
				record.m_has_terrain = false;
				return;
			}

			// Preserve explicit saved settings; the native evaluator validates the resulting configuration.
			auto const& c = pr::physics::RequireStruct(terrain);
			auto const policy = pr::physics::ToSamplePolicy(c.surface, pr::physics::surface::DefaultSpacing);

			// Commit the presence flag only after source creation succeeds.
			record.m_engine->Terrain(pr::physics::MakeBaselineSurface(c), policy);
			record.m_has_terrain = true;
		});
	}

	// Replace the decals on the engine's terrain between completed frames.
	PhysicsStatus __stdcall Physics_EngineTerrainDecalsSet(PhysicsEngineHandle engine, pr::physics::TerrainDecalDesc const* decals, std::uint32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (!record.m_has_terrain)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Terrain decals require an engine terrain");

			// The library reports invalid decals as invalid_argument; the engine keeps its current terrain when they are rejected.
			auto const native = pr::physics::ToTerrainDecals(decals, count);
			try
			{
				record.m_engine->TerrainDecals(native);
			}
			catch (std::invalid_argument const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Replace the exclusion volumes on the engine's terrain between completed frames.
	PhysicsStatus __stdcall Physics_EngineTerrainExclusionsSet(PhysicsEngineHandle engine, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (!record.m_has_terrain)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Terrain exclusions require an engine terrain");

			// The library reports invalid volumes as invalid_argument; the engine keeps its current terrain when they are rejected.
			auto& native = record.m_exclusion_scratch;
			pr::physics::ToExclusionVolumes(native, volumes, count);
			try
			{
				record.m_engine->TerrainExclusions(native.m_volumes);
			}
			catch (std::invalid_argument const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Copy boundary configuration only between completed frames; null disables it without changing terrain.
	PhysicsStatus __stdcall Physics_EngineCylindricalBoundarySet(PhysicsEngineHandle engine, pr::physics::CylindricalBoundaryDesc const* boundary)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto config = std::optional<pr::physics::CylindricalBoundaryConfig>{};
			if (boundary != nullptr)
			{
				auto const& c = pr::physics::RequireStruct(boundary);
				pr::physics::RequireMaterialId(c.material_id);
				if (c.surface.finest_detail != 0)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "A cylindrical boundary's finest detail is its radius");

				auto const policy = pr::physics::ToSamplePolicy(c.surface, pr::physics::CylindricalBoundaryConfig{}.m_min_spacing);
				config = pr::physics::CylindricalBoundaryConfig{
					.m_centre_x = c.centre.x, .m_centre_y = c.centre.y, .m_radius = c.radius, .m_material_id = c.material_id,
					.m_min_spacing = policy.m_min_spacing, .m_max_spacing = policy.m_max_spacing,
				};
				try
				{
					config->Validate();
				}
				catch (std::exception const& ex)
				{
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
				}
			}

			// Keep presence and checkpoint guards in sync only after replacement succeeds.
			record.m_engine->CylindricalBoundary(config);
			record.m_has_cylindrical_boundary = config.has_value();
		});
	}

	// Copy water configuration only between completed frames; null disables it.
	PhysicsStatus __stdcall Physics_EngineWaterSet(PhysicsEngineHandle engine, pr::physics::WaterDesc const* water)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto config = std::optional<pr::physics::WaterConfig>{};
			if (water != nullptr)
			{
				// Invalid values are caller errors, reported without changing the current water.
				auto const& c = pr::physics::RequireStruct(water);
				if (c.element_count < 0 || c.element_count > pr::physics::terrain::water::MaxElementCount || (c.element_count != 0 && c.elements == nullptr))
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid water element array");

				auto const policy = pr::physics::ToSamplePolicy(c.surface, pr::physics::buoyancy::DefaultSurfaceSpacing);
				try
				{
					// The ABI element has the same layout but weaker alignment than the shared element, so copy rather than reinterpret.
					auto storage = std::array<pr::physics::terrain::water::WaterFieldElement, pr::physics::terrain::water::MaxElementCount>{};
					auto elements = std::span{storage}.first(c.element_count);
					if (c.element_count != 0)
						std::memcpy(elements.data(), c.elements, elements.size() * sizeof(pr::physics::WaterElement));

					auto field = pr::physics::terrain::water::WaterField{ c.level, elements };
					field.BreakingRatio(c.breaking_ratio);
					field.ShoreSharpness(c.shore_sharpness);
					field.RepeatPeriod(c.repeat_period);
					field.TerrainHeights(record.m_water_bathymetry);
					field.WindSea(record.m_water_wind_sea);
					config = pr::physics::WaterConfig{
						.m_field = std::move(field),
						.m_density = c.density,
						.m_gravity = c.gravity,
						.m_linear_drag_time_constant_s = c.linear_drag_time_constant,
						.m_angular_drag_time_constant_s = c.angular_drag_time_constant,
						.m_quadratic_drag_coefficient = c.quadratic_drag_coefficient,
						.m_tangential_drag_coefficient = c.tangential_drag_coefficient,
						.m_added_mass_coefficient = c.added_mass_coefficient,
						.m_radiation_damping = c.radiation_damping,
						.m_wave_resistance = c.wave_resistance,
						.m_surface = policy,
						.m_air = pr::physics::Air{ .m_density = c.air_density },
					};
					config->Validate();
				}
				catch (std::exception const& ex)
				{
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
				}
			}
			record.m_engine->Water(std::move(config));
		});
	}

	// Replace the terrain heights used for water depth correction; null means deep water everywhere.
	PhysicsStatus __stdcall Physics_EngineWaterBathymetrySet(PhysicsEngineHandle engine, pr::physics::WaterBathymetryDesc const* bathymetry)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);

			// Build and validate the replacement before changing any state.
			auto replacement = std::shared_ptr<pr::physics::terrain::water::Bathymetry const>{};
			if (bathymetry != nullptr)
			{
				auto const& c = pr::physics::RequireStruct(bathymetry);
				if (c.width < 0 || c.height < 0 || c.heights == nullptr)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid water bathymetry grid");

				try
				{
					auto const count = static_cast<size_t>(c.width) * static_cast<size_t>(c.height);
					replacement = std::make_shared<pr::physics::terrain::water::Bathymetry const>(pr::physics::terrain::v2d{ c.origin.x, c.origin.y }, c.cell_size, c.width, c.height, std::span{ c.heights, count });
				}
				catch (std::exception const& ex)
				{
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
				}
			}

			// Apply the heights to the current water immediately; later water replacements pick them up from the record.
			if (auto current = record.m_engine->Water(); current != nullptr)
			{
				auto config = *current;
				config.m_field.TerrainHeights(replacement);
				record.m_engine->Water(std::move(config));
			}
			record.m_water_bathymetry = std::move(replacement);
		});
	}

	// Sample the current water surface height at each position.
	PhysicsStatus __stdcall Physics_EngineWaterHeights(PhysicsEngineHandle engine, double time_s, pr::physics::Vector2d const* xy, double* heights, std::int32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			// Water is replaced only between frames on the owner thread, so the owner can read it at any time.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			if (count < 0 || (count != 0 && (xy == nullptr || heights == nullptr)))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid water height arrays");

			auto const* water = record.m_engine->Water();
			if (water == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "The engine has no water");

			// Evaluate each position on the same field that the buoyancy step reads.
			for (std::int32_t i = 0; i != count; ++i)
				heights[i] = water->m_field.Height(pr::physics::terrain::v2d{ xy[i].x, xy[i].y }, time_s);
		});
	}

	// Replace the static water exclusion volumes between completed frames.
	PhysicsStatus __stdcall Physics_EngineWaterExclusionsSet(PhysicsEngineHandle engine, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);

			// The engine keeps its current volumes when the replacement is rejected.
			auto& native = record.m_exclusion_scratch;
			pr::physics::ToExclusionVolumes(native, volumes, count);
			try
			{
				record.m_engine->WaterExclusions(native.m_volumes);
			}
			catch (std::invalid_argument const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Replace the dynamic water exclusion volumes between completed frames.
	PhysicsStatus __stdcall Physics_EngineDynamicWaterExclusionsSet(PhysicsEngineHandle engine, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);

			// The engine keeps its current volumes when the replacement is rejected.
			auto& native = record.m_exclusion_scratch;
			pr::physics::ToExclusionVolumes(native, volumes, count);
			try
			{
				record.m_engine->DynamicWaterExclusions(native.m_volumes);
			}
			catch (std::invalid_argument const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Replace one body's local water geometry between frames.
	PhysicsStatus __stdcall Physics_BodyWaterExclusionsSet(PhysicsEngineHandle engine, PhysicsBodyHandle body, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count)
	{
		// The engine borrows the body until its slot is released.
		return pr::physics::ApiCall([&]
		{
			// Only enabled bodies have a pose in the GPU frame.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto& owner = pr::physics::RequireBody(record, body);
			if (!owner.m_enabled && count != 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Water exclusions require an enabled body");

			// Compile before releasing the caller's borrowed point arrays.
			auto& native = record.m_exclusion_scratch;
			pr::physics::ToExclusionVolumes(native, volumes, count);
			try
			{
				// Replace only this owner's contribution.
				record.m_engine->BodyWaterExclusions(*owner.m_body, native.m_volumes);
			}
			catch (std::invalid_argument const& ex)
			{
				// Match world exclusion validation errors.
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Report which points are inside a water exclusion volume.
	PhysicsStatus __stdcall Physics_EngineWaterExcluded(PhysicsEngineHandle engine, double const* points_xyz, std::uint8_t* excluded, std::int32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			// Volumes change only between frames on the owner thread, so the owner can read them at any time.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			if (count < 0 || (count != 0 && (points_xyz == nullptr || excluded == nullptr)))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid water exclusion query arrays");

			for (std::int32_t i = 0; i != count; ++i)
				excluded[i] = record.m_engine->WaterExcludes(pr::physics::terrain::v3d{points_xyz[3 * i + 0], points_xyz[3 * i + 1], points_xyz[3 * i + 2]}) ? 1 : 0;
		});
	}

	// Report which points are below the water surface and outside every water exclusion volume.
	PhysicsStatus __stdcall Physics_EngineWaterWet(PhysicsEngineHandle engine, double time_s, double const* points_xyz, std::uint8_t* wet, std::int32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			// Water is replaced only between frames on the owner thread, so the owner can read it at any time.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			if (count < 0 || (count != 0 && (points_xyz == nullptr || wet == nullptr)))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid water wet query arrays");
			if (record.m_engine->Water() == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "The engine has no water");

			for (std::int32_t i = 0; i != count; ++i)
				wet[i] = record.m_engine->WaterWet(pr::physics::terrain::v3d{points_xyz[3 * i + 0], points_xyz[3 * i + 1], points_xyz[3 * i + 2]}, time_s) ? 1 : 0;
		});
	}

	// Replace the wind sea applied to water; null leaves wind-sea elements at their table-maximum amplitude.
	PhysicsStatus __stdcall Physics_EngineWaterWindSeaSet(PhysicsEngineHandle engine, pr::physics::WindSeaHandle wind_sea)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);

			// Apply the wind sea to the current water immediately; later water replacements pick it up from the record.
			auto replacement = wind_sea != nullptr ? wind_sea->m_sea : nullptr;
			if (auto current = record.m_engine->Water(); current != nullptr)
			{
				auto config = *current;
				try
				{
					config.m_field.WindSea(replacement);
				}
				catch (std::exception const& ex)
				{
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
				}
				record.m_engine->Water(std::move(config));
			}
			record.m_water_wind_sea = std::move(replacement);
		});
	}

	// Bind a same-device wind grid for air drag, or clear it with a null resource.
	PhysicsStatus __stdcall Physics_EngineWindFieldSet(PhysicsEngineHandle engine, void* resource, std::int32_t nx, std::int32_t ny, std::int32_t nz, float origin_x, float origin_y, float cell_size)
	{
		// Translate failures without changing the previous binding.
		return pr::physics::ApiCall([&]
		{
			// A pending step may still read the current buffer.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (resource == nullptr)
			{
				// Clearing ignores all grid metadata.
				record.m_engine->SetWindField({});
				return;
			}

			// Each XY column has positive spacing and at least one vertical sample.
			if (nx <= 0 || ny <= 0 || nz <= 0 || !std::isfinite(origin_x) || !std::isfinite(origin_y) || !std::isfinite(cell_size) || cell_size <= 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid wind field dimensions, origin or spacing");

			// Divide capacity by depth so the three-dimensional cell count cannot overflow.
			auto buffer = static_cast<ID3D12Resource*>(resource);
			auto desc = buffer->GetDesc();
			auto columns = static_cast<std::uint64_t>(nx) * ny;
			if (desc.Dimension != D3D12_RESOURCE_DIMENSION_BUFFER || (desc.Flags & D3D12_RESOURCE_FLAG_DENY_SHADER_RESOURCE) != 0 || columns > desc.Width / (4 * sizeof(float)) / nz)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Wind field requires a shader-readable buffer large enough for the grid");

			// Only IUnknown identifies the same COM object across different device interfaces.
			auto buffer_device = D3DPtr<IUnknown>();
			auto engine_device = D3DPtr<IUnknown>();
			if (FAILED(buffer->GetDevice(IID_PPV_ARGS(buffer_device.address_of()))) || FAILED(record.m_engine->Device()->QueryInterface(IID_PPV_ARGS(engine_device.address_of()))) || buffer_device != engine_device)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Wind field must use the engine's D3D12 device");

			// Retain the validated resource without copying the grid.
			record.m_engine->SetWindField({
				.m_resource = buffer,
				.m_nx = nx,
				.m_ny = ny,
				.m_nz = nz,
				.m_origin_x = origin_x,
				.m_origin_y = origin_y,
				.m_cell_size = cell_size,
			});
		});
	}

	// Create a validated, engine-independent wind sea owned by the caller.
	PhysicsStatus __stdcall Physics_WindSeaCreate(pr::physics::WindSeaDesc const* desc, pr::physics::WindSeaHandle* wind_sea)
	{
		// Clear the output first so a failed call never leaves a stale handle for the caller to destroy.
		if (wind_sea != nullptr)
			*wind_sea = nullptr;

		return pr::physics::ApiCall([&]
		{
			// Check the array sizes before sizing the copies from them.
			if (wind_sea == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Wind sea output pointer is null");

			auto const& c = pr::physics::RequireStruct(desc);
			if (c.width < 0 || c.height < 0 || c.band_count < 0 || c.speed_count < 0 || c.level_count < 0 || c.table == nullptr || c.winds == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid wind sea grid");

			try
			{
				// The ABI vectors have the same layout but weaker alignment than the shared types, so copy rather than reinterpret.
				using namespace pr::physics::terrain::water;
				auto const grid = WindSeaGrid{
					.origin = { c.origin.x, c.origin.y },
					.cell_size = c.cell_size,
					.speed_step = c.speed_step,
					.dims = { c.width, c.height },
					.band_count = c.band_count,
					.speed_count = c.speed_count,
					.level_count = c.level_count,
				};
				auto table = std::vector<WindSeaTableRow>(static_cast<size_t>(c.band_count) * static_cast<size_t>(c.speed_count));
				std::memcpy(table.data(), c.table, table.size() * sizeof(pr::physics::Vector4));
				auto winds = std::vector<pr::v2>(static_cast<size_t>(c.width) * static_cast<size_t>(c.height) * static_cast<size_t>(c.level_count));
				std::memcpy(winds.data(), c.winds, winds.size() * sizeof(pr::physics::Vector2));
				*wind_sea = new pr::physics::PreparedWindSea{ std::make_shared<pr::physics::terrain::water::WindSea const>(grid, std::move(table), std::move(winds)) };
			}
			catch (std::exception const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Release a wind sea created by Physics_WindSeaCreate; null is ignored. Engines using the wind sea keep their share.
	void __stdcall Physics_WindSeaDestroy(pr::physics::WindSeaHandle wind_sea)
	{
		delete wind_sea;
	}

	// Write the wind-sea table of the spectrum for a wind blowing over 'fetch' metres.
	PhysicsStatus __stdcall Physics_WaveSpectrumSeaTable(pr::physics::WaveSpectrumDesc const* desc, float fetch, float speed_step, pr::physics::Vector4* rows, std::int32_t row_count)
	{
		return pr::physics::ApiCall([&]
		{
			using namespace pr::physics::terrain::water;
			if (desc == nullptr || rows == nullptr || row_count < 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid wave spectrum or table array");

			try
			{
				// The ABI vector has the same layout but weaker alignment than the shared row, so build locally and copy out.
				auto const spectrum = WaveSpectrum{ ToWaveSpectrumLayout(*desc) };
				auto table = std::vector<WindSeaTableRow>(static_cast<size_t>(row_count));
				spectrum.SeaTable(fetch, speed_step, table);
				std::memcpy(rows, table.data(), table.size() * sizeof(pr::physics::Vector4));
			}
			catch (std::exception const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Move each value towards its target over 'dt' seconds with time constant 'time_constant' seconds.
	PhysicsStatus __stdcall Physics_WaveSpectrumRelax(float* values, float const* targets, std::int32_t count, float dt, float time_constant)
	{
		return pr::physics::ApiCall([&]
		{
			using namespace pr::physics::terrain::water;
			if (values == nullptr || targets == nullptr || count < 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid relax arrays");

			try
			{
				WaveSpectrum::Relax(std::span{ values, static_cast<size_t>(count) }, std::span{ targets, static_cast<size_t>(count) }, dt, time_constant);
			}
			catch (std::exception const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Build wind-sea water elements for the spectrum components with a wavelength of at least 'min_wavelength' that the table can excite.
	PhysicsStatus __stdcall Physics_WaveSpectrumElements(pr::physics::WaveSpectrumDesc const* desc, pr::physics::Vector4 const* rows, std::int32_t row_count, float min_wavelength, pr::physics::WaterElement* elements, std::int32_t capacity, std::int32_t* element_count)
	{
		return pr::physics::ApiCall([&]
		{
			using namespace pr::physics::terrain::water;
			if (desc == nullptr || rows == nullptr || row_count < 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid wave spectrum or table array");
			if (elements == nullptr || capacity < 0 || element_count == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid wave spectrum element output");

			try
			{
				// Read unaligned rows one at a time. Keep output local until the whole table and caller capacity are validated.
				auto const spectrum = WaveSpectrum{ ToWaveSpectrumLayout(*desc) };
				static_assert(sizeof(pr::physics::Vector4) == sizeof(WindSeaTableRow));
				auto const table = std::as_bytes(std::span{rows, static_cast<size_t>(row_count)});
				auto built = std::array<WaterFieldElement, MaxElementCount>{};
				auto const n = spectrum.ElementsFromBytes(table, min_wavelength, built);
				if (n > capacity)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Wave spectrum element output is too small");

				std::memcpy(elements, built.data(), static_cast<size_t>(n) * sizeof(pr::physics::WaterElement));
				*element_count = n;
			}
			catch (std::exception const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Create a context-free immutable landscape owned by the caller.
	PhysicsStatus __stdcall Physics_LandscapeCreate(pr::physics::TerrainDesc const* desc, pr::physics::LandscapeHandle* landscape)
	{
		// Clear the output first so a failed call never leaves a stale handle for the caller to destroy.
		if (landscape != nullptr)
			*landscape = nullptr;

		return pr::physics::ApiCall([&]
		{
			// The engine-independent landscape ignores surface spacing, which only affects engine contact sampling.
			if (landscape == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Landscape output pointer is null");

			auto const& c = pr::physics::RequireStruct(desc);
			*landscape = new pr::physics::Landscape{pr::physics::MakeBaselineSurface(c)};
		});
	}

	// Release a landscape created by Physics_LandscapeCreate; null is ignored.
	void __stdcall Physics_LandscapeDestroy(pr::physics::LandscapeHandle landscape)
	{
		delete landscape;
	}

	// Copy the landscape's shader-ready recipe.
	PhysicsStatus __stdcall Physics_LandscapeRecipe(pr::physics::LandscapeHandle landscape, pr::physics::terrain::landscape::shared::BaselineRecipe* recipe)
	{
		return pr::physics::ApiCall([&]
		{
			if (landscape == nullptr || recipe == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Landscape and recipe output are required");

			*recipe = landscape->m_surface.Recipe();
		});
	}

	// Prepare a single-precision recipe centred on a caller-chosen origin.
	PhysicsStatus __stdcall Physics_LandscapeLocalRecipe(pr::physics::LandscapeHandle landscape, double const* origin_xy, double radius_m, pr::physics::terrain::landscape::shared::BaselineLocalRecipe* recipe)
	{
		return pr::physics::ApiCall([&]
		{
			// The library reports bad origins, radii, and unsupported squares as distinct exceptions; the ABI reports them all as invalid input.
			if (landscape == nullptr || origin_xy == nullptr || recipe == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Landscape, origin, and recipe output are required");

			try
			{
				*recipe = landscape->m_surface.LocalRecipe(pr::physics::terrain::v2d{origin_xy[0], origin_xy[1]}, radius_m);
			}
			catch (std::exception const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Create a new landscape that shares 'source''s recipe with a replaced decal set.
	PhysicsStatus __stdcall Physics_LandscapeWithDecals(pr::physics::LandscapeHandle source, pr::physics::TerrainDecalDesc const* decals, std::uint32_t count, pr::physics::LandscapeHandle* landscape)
	{
		// Clear the output first so a failed call never leaves a stale handle for the caller to destroy.
		if (landscape != nullptr)
			*landscape = nullptr;

		return pr::physics::ApiCall([&]
		{
			if (source == nullptr || landscape == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Source landscape and landscape output are required");

			// Landscapes are immutable, so decorated surfaces are new landscapes rather than edits.
			auto const native = pr::physics::ToTerrainDecals(decals, count);
			try
			{
				*landscape = new pr::physics::Landscape{source->m_surface.WithDecals(native)};
			}
			catch (std::invalid_argument const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Prepare the single-precision decal blob around a caller-chosen origin.
	PhysicsStatus __stdcall Physics_LandscapeLocalDecals(pr::physics::LandscapeHandle landscape, double const* origin_xy, void* buffer, std::uint32_t capacity, std::uint32_t* required)
	{
		return pr::physics::ApiCall([&]
		{
			if (landscape == nullptr || origin_xy == nullptr || required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Landscape, origin, and required-size output are required");

			auto blob = std::vector<std::byte>{};
			try
			{
				blob = landscape->m_surface.LocalDecals(pr::physics::terrain::v2d{origin_xy[0], origin_xy[1]});
			}
			catch (std::invalid_argument const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}

			pr::physics::CopyBlob(blob, buffer, capacity, required, "Terrain decal");
		});
	}

	// Create a new landscape that shares 'source''s recipe and decals with a replaced terrain exclusion set.
	PhysicsStatus __stdcall Physics_LandscapeWithExclusions(pr::physics::LandscapeHandle source, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count, pr::physics::LandscapeHandle* landscape)
	{
		// Clear the output first so a failed call never leaves a stale handle for the caller to destroy.
		if (landscape != nullptr)
			*landscape = nullptr;

		return pr::physics::ApiCall([&]
		{
			if (source == nullptr || landscape == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Source landscape and landscape output are required");

			// Landscapes are immutable, so a landscape with other exclusions is a new landscape.
			auto native = pr::physics::ExclusionVolumes{};
			pr::physics::ToExclusionVolumes(native, volumes, count);
			try
			{
				*landscape = new pr::physics::Landscape{source->m_surface.WithExclusions(native.m_volumes)};
			}
			catch (std::invalid_argument const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Prepare the single-precision exclusion blob around a caller-chosen origin.
	PhysicsStatus __stdcall Physics_LandscapeLocalExclusions(pr::physics::LandscapeHandle landscape, double const* origin_xy, void* buffer, std::uint32_t capacity, std::uint32_t* required)
	{
		return pr::physics::ApiCall([&]
		{
			if (landscape == nullptr || origin_xy == nullptr || required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Landscape, origin, and required-size output are required");

			auto blob = std::vector<std::byte>{};
			try
			{
				blob = landscape->m_surface.LocalExclusions(pr::physics::terrain::v2d{origin_xy[0], origin_xy[1]});
			}
			catch (std::invalid_argument const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
			pr::physics::CopyBlob(blob, buffer, capacity, required, "Terrain exclusion");
		});
	}

	// Report which points are inside a terrain exclusion volume.
	PhysicsStatus __stdcall Physics_LandscapeExcludes(pr::physics::LandscapeHandle landscape, double const* points_xyz, std::uint8_t* excluded, std::uint32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			if (landscape == nullptr || (count != 0 && (points_xyz == nullptr || excluded == nullptr)))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Landscape, points, and excluded output are required");

			for (auto i = std::uint32_t{}; i != count; ++i)
				excluded[i] = landscape->m_surface.Excludes(pr::physics::terrain::v3d{points_xyz[3 * i + 0], points_xyz[3 * i + 1], points_xyz[3 * i + 2]}) ? 1 : 0;
		});
	}

	// Report which surface points are removed by a terrain exclusion volume.
	PhysicsStatus __stdcall Physics_LandscapeSurfaceExcluded(pr::physics::LandscapeHandle landscape, double const* positions_xy, std::uint8_t* excluded, std::uint32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			if (landscape == nullptr || (count != 0 && (positions_xy == nullptr || excluded == nullptr)))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Landscape, positions, and excluded output are required");

			try
			{
				for (auto i = std::uint32_t{}; i != count; ++i)
					excluded[i] = landscape->m_surface.SurfaceExcluded(pr::physics::terrain::v2d{positions_xy[2 * i + 0], positions_xy[2 * i + 1]}) ? 1 : 0;
			}
			catch (std::exception const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	// Sample the landscape surface at caller XY positions.
	PhysicsStatus __stdcall Physics_LandscapeSample(pr::physics::LandscapeHandle landscape, double const* positions_xy, pr::physics::SurfaceSampleDesc* samples, std::uint32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			if (landscape == nullptr || (count != 0 && (positions_xy == nullptr || samples == nullptr)))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Landscape, positions, and sample output are required");

			try
			{
				// Copy field by field because the library sample may use stronger vector alignment than the ABI record.
				for (auto i = std::uint32_t{}; i != count; ++i)
				{
					auto const s = landscape->m_surface.Sample(pr::physics::terrain::v2d{positions_xy[2 * i + 0], positions_xy[2 * i + 1]});
					samples[i] = pr::physics::SurfaceSampleDesc{
						.height = s.m_height,
						.gradient = {s.m_gradient_xy.x, s.m_gradient_xy.y},
						.material_id = s.m_material_id,
						.reserved = 0,
					};
				}
			}
			catch (std::exception const& ex)
			{
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
			}
		});
	}

	PhysicsStatus __stdcall Physics_MaterialGet(PhysicsEngineHandle engine, std::int32_t material_id, PhysicsMaterial* material)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			if (material == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Material output pointer is null");

			pr::physics::RequireMaterialId(material_id);
			auto native = record.m_engine->Material(material_id);
			*material = PhysicsMaterial{
				.header = {sizeof(PhysicsMaterial), PHYSICS_STRUCT_VERSION},
				.id = native.m_id,
				.static_friction = native.m_friction_static,
				.normal_elasticity = native.m_elasticity_norm,
				.tangential_elasticity = native.m_elasticity_tang,
				.torsional_elasticity = native.m_elasticity_tors,
				.density = native.m_density,
				.rolling_resistance = native.m_rolling_resistance,
				.spin_resistance = native.m_spin_resistance,
			};
		});
	}

	PhysicsStatus __stdcall Physics_MaterialSet(PhysicsEngineHandle engine, PhysicsMaterial const* material)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireStruct(material);
			pr::physics::RequireMaterialId(value.id);
			if (!(value.rolling_resistance >= 0.0f) || !std::isfinite(value.rolling_resistance) || !(value.spin_resistance >= 0.0f) || !std::isfinite(value.spin_resistance))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Material rolling and spin resistance must be finite and non-negative");

			record.m_engine->Material(pr::physics::Material{
				.m_id = value.id,
				.m_friction_static = value.static_friction,
				.m_elasticity_norm = value.normal_elasticity,
				.m_elasticity_tang = value.tangential_elasticity,
				.m_elasticity_tors = value.torsional_elasticity,
				.m_density = value.density,
				.m_rolling_resistance = value.rolling_resistance,
				.m_spin_resistance = value.spin_resistance,
			});
		});
	}

	PhysicsStatus __stdcall Physics_ShapeCreateSphere(PhysicsEngineHandle engine, PhysicsSphereShape const* desc, PhysicsShapeHandle* shape)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireShapeDesc(desc);
			if (shape == nullptr || !(value.radius > 0.0f))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Sphere output pointer or radius is invalid");

			auto native = pr::collision::ShapeSphere{
				value.radius,
				pr::physics::ToNative(value.common.shape_to_root),
				value.common.material_id,
				static_cast<pr::collision::Shape::EFlags>(value.common.flags)};
			*shape = pr::physics::StoreShape(record, native);
		});
	}

	PhysicsStatus __stdcall Physics_ShapeCreateBox(PhysicsEngineHandle engine, PhysicsBoxShape const* desc, PhysicsShapeHandle* shape)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireShapeDesc(desc);
			if (shape == nullptr || value.dimensions.x <= 0 || value.dimensions.y <= 0 || value.dimensions.z <= 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Box output pointer or dimensions are invalid");

			auto dimensions = pr::physics::ToNative(value.dimensions).w0();
			auto native = pr::collision::ShapeBox{
				dimensions,
				pr::physics::ToNative(value.common.shape_to_root),
				value.common.material_id,
				static_cast<pr::collision::Shape::EFlags>(value.common.flags)};
			*shape = pr::physics::StoreShape(record, native);
		});
	}

	PhysicsStatus __stdcall Physics_ShapeCreateLine(PhysicsEngineHandle engine, PhysicsLineShape const* desc, PhysicsShapeHandle* shape)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireShapeDesc(desc);
			if (shape == nullptr || !(value.length > 0.0f) || value.radius < 0.0f)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Line output pointer, length, or radius is invalid");

			auto native = pr::collision::ShapeLine{
				value.length,
				value.radius,
				pr::physics::ToNative(value.common.shape_to_root),
				value.common.material_id,
				static_cast<pr::collision::Shape::EFlags>(value.common.flags)};
			*shape = pr::physics::StoreShape(record, native);
		});
	}

	PhysicsStatus __stdcall Physics_ShapeCreateCylinder(PhysicsEngineHandle engine, PhysicsCylinderShape const* desc, PhysicsShapeHandle* shape)
	{
		return pr::physics::ApiCall([&]
		{
			// Validate the caller's description at the API boundary; the collision shape asserts the same contract.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireShapeDesc(desc);
			if (shape == nullptr || !(value.length >= 0.0f) || !(value.radius > 0.0f))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Cylinder output pointer, length, or radius is invalid");

			auto native = pr::collision::ShapeCylinder{
				value.length,
				value.radius,
				pr::physics::ToNative(value.common.shape_to_root),
				value.common.material_id,
				static_cast<pr::collision::Shape::EFlags>(value.common.flags)};
			*shape = pr::physics::StoreShape(record, native);
		});
	}

	PhysicsStatus __stdcall Physics_ShapeCreateTriangle(PhysicsEngineHandle engine, PhysicsTriangleShape const* desc, PhysicsShapeHandle* shape)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireShapeDesc(desc);
			if (shape == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Triangle output pointer is null");

			auto native = pr::collision::ShapeTriangle{
				pr::physics::ToNative(value.a).w1(),
				pr::physics::ToNative(value.b).w1(),
				pr::physics::ToNative(value.c).w1(),
				pr::physics::ToNative(value.common.shape_to_root),
				value.common.material_id,
				static_cast<pr::collision::Shape::EFlags>(value.common.flags)};
			*shape = pr::physics::StoreShape(record, native);
		});
	}

	PhysicsStatus __stdcall Physics_ShapeCreatePolytope(PhysicsEngineHandle engine, PhysicsShapeCommon const* common, PhysicsVector4 const* points, std::uint32_t point_count, PhysicsShapeHandle* shape)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireShapeCommon(common);
			if (shape == nullptr || points == nullptr || point_count < 4)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "A polytope requires an output pointer and at least four points");

			auto vertices = std::vector<pr::v4>{};
			vertices.reserve(point_count);
			for (auto i = std::uint32_t{}; i != point_count; ++i)
				vertices.push_back(pr::physics::ToNative(points[i]).w1());

			auto data = pr::collision::BuildPolytopeFromPoints(
				vertices,
				pr::physics::ToNative(value.shape_to_root),
				value.material_id,
				static_cast<pr::collision::Shape::EFlags>(value.flags));
			*shape = pr::physics::StoreShape(record, std::move(data));
		});
	}

	PhysicsStatus __stdcall Physics_ShapeCreateCompound(PhysicsEngineHandle engine, PhysicsShapeCommon const* common, PhysicsShapeHandle const* children, std::uint32_t child_count, PhysicsShapeHandle* shape)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireShapeCommon(common);
			if (shape == nullptr || children == nullptr || child_count == 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "A compound requires an output pointer and at least one child shape");

			// Resolve and measure every child before touching the registry so that a rejected handle leaves
			// no partially built shape behind. Cross-engine and stale handles are rejected by the shared
			// child-handle validation, and a repeated handle is a legitimate request for a repeated child.
			auto child_records = std::vector<pr::physics::ShapeRecord*>{};
			child_records.reserve(child_count);
			auto leaf_count = 0;
			for (auto i = std::uint32_t{}; i != child_count; ++i)
			{
				auto* child = &pr::physics::RequireChild(record, children[i], record.m_shapes).first;
				leaf_count += pr::physics::CountShapeLeaves(*child->Shape());
				child_records.push_back(child);
			}

			// The GPU packer identifies a child proxy by a bounded index, so refuse an oversized compound at
			// creation rather than letting it fail later when a body first adopts it.
			if (leaf_count > pr::physics::MaxCompoundChildren)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, std::format("A compound shape may contain at most {} convex children, but this one contains {}", pr::physics::MaxCompoundChildren, leaf_count));

			// Copy each child into one location-independent blob. Declaration order is preserved because it is
			// the child identity reported back through contacts, and each child keeps its own transform,
			// material, and flags; only the frame it is expressed in changes.
			auto p2r = pr::physics::ToNative(value.shape_to_root);
			auto data = pr::byte_data<16>{};
			data.push_back<pr::collision::ShapeArray>();
			for (auto* child : child_records)
			{
				auto offset = data.size();
				data.append(child->m_data);
				pr::physics::RebaseShapeTree(data.at_byte_ofs<pr::collision::Shape>(offset), p2r);
			}

			// 'Complete' derives the blob size and bounding box, so the root transform has to be in place first.
			auto& arr = data.at_byte_ofs<pr::collision::ShapeArray>(0);
			arr.m_base.m_s2r = p2r;
			arr.m_base.m_material_id = value.material_id;
			arr.m_base.m_flags = static_cast<pr::collision::Shape::EFlags>(value.flags);
			arr.Complete(child_count);

			auto handle = pr::physics::StoreShape(record, std::move(data));
			auto& compound = pr::physics::RequireShape(record, handle);
			compound.m_children.assign(children, children + child_count);
			for (auto* child : child_records)
				++child->m_compound_refs;

			*shape = handle;
		});
	}

	PhysicsStatus __stdcall Physics_ShapeDestroy(PhysicsEngineHandle engine, PhysicsShapeHandle shape)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto [shape_record, index] = pr::physics::RequireChild(record, shape, record.m_shapes);
			if (shape_record.m_body_refs != 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Shape is still referenced by one or more rigid bodies");
			if (shape_record.m_compound_refs != 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Shape is still referenced by one or more compound shapes");
			if (shape_record.m_articulation_refs != 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Shape is still referenced by one or more articulation links");

			// Releasing a compound releases the children it retained. The retention is only a lifetime link;
			// the compound already owns a private copy of each child's collision data.
			for (auto child : shape_record.m_children)
				--pr::physics::RequireShape(record, child).m_compound_refs;

			// Engine caches are keyed by shape address, so they must forget this shape before a new shape can reuse its address.
			record.m_engine->ForgetShape(*shape_record.Shape());
			auto& slot = record.m_shapes[index];
			slot.m_object.reset();
			pr::physics::AdvanceGeneration(slot.m_generation);
		});
	}

	PhysicsStatus __stdcall Physics_ShapeSetTransform(PhysicsEngineHandle engine, PhysicsShapeHandle shape, PhysicsMatrix4 const* shape_to_root)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (shape_to_root == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Shape transform pointer is null");

			// Compound children hold absolute transforms within the compound, so moving a compound root is not a single-field update.
			auto& shape_record = pr::physics::RequireShape(record, shape);
			auto& native = *shape_record.Shape();
			if (native.m_type == pr::collision::EShape::Array)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Compound shapes cannot be moved with Physics_ShapeSetTransform");

			// The shape blob is shared by every body that uses it, so updating it in place moves them all. The engine
			// caches packed copies by shape address, which must be refreshed to match.
			native.m_s2r = pr::physics::ToNative(*shape_to_root);
			record.m_engine->RefreshShapeTransform(native);
		});
	}

	PhysicsStatus __stdcall Physics_ShapeMaterialInertia(PhysicsEngineHandle engine, PhysicsShapeHandle shape, PhysicsBodyMassDistribution distribution, PhysicsInertia* inertia)
	{
		return pr::physics::ApiCall([&]
		{
			// Measure the current prototype without registering a transient body.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (inertia == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Inertia output pointer is null");

			// The ABI stores unit inertia about the centre, not about the model origin.
			auto mp = pr::physics::MaterialMassProperties(record, pr::physics::RequireShape(record, shape), pr::physics::ToNative(distribution));
			auto at_com = Translate(pr::physics::Inertia{mp}, mp.m_centre_of_mass, pr::physics::ETranslateInertia::TowardCoM);
			pr::physics::CopyLayout(*inertia, pr::physics::Inertia(at_com, mp.m_centre_of_mass));
		});
	}

	PhysicsStatus __stdcall Physics_BodyCreate(PhysicsEngineHandle engine, PhysicsBodyDesc const* desc, PhysicsBodyHandle* body)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireStruct(desc);
			if (body == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body output pointer is null");
			pr::physics::RequireKnownFlags(value.flags, pr::physics::KnownBodyFlags, "Body flags");
			pr::physics::RequireConsistentSleepFlags(value.flags, PhysicsBodyFlags::Sleeping, PhysicsBodyFlags::NeverSleep, "Body flags");
			auto const motion = pr::physics::RequireMotionType(value.motion_type);
			if (motion != pr::physics::ERigidBodyMotion::Dynamic && !(value.momentum.angular.x == 0 && value.momentum.angular.y == 0 && value.momentum.angular.z == 0 && value.momentum.linear.x == 0 && value.momentum.linear.y == 0 && value.momentum.linear.z == 0))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Static and kinematic bodies are created at rest; set a kinematic velocity with a command");

			// Static bodies have mass properties only when the caller gives valid mass settings, so they can later switch to Dynamic.
			// Other bodies always need them.
			auto has_mass = motion != pr::physics::ERigidBodyMotion::Static;
			if (!has_mass)
			{
				switch (value.mass_mode)
				{
					case PhysicsMassMode::ExplicitInertia:
					{
						auto const mass = value.inertia.centre_of_mass_and_mass.w;
						has_mass = mass > 0.0f && mass < pr::physics::InfiniteMass;
						break;
					}
					case PhysicsMassMode::Mass:
					case PhysicsMassMode::Density:
					{
						has_mass = value.mass_or_density > 0.0f;
						break;
					}
					case PhysicsMassMode::MaterialDensity:
					{
						// The shape's materials supply the densities, and they are validated when the mass properties are derived
						has_mass = true;
						break;
					}
					default:
					{
						throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Unknown body mass mode");
					}
				}
			}

			auto& shape_record = pr::physics::RequireShape(record, value.shape);
			auto body_record = std::make_unique<pr::physics::BodyRecord>();
			auto const scale = pr::physics::RequireShapeScale(value.shape_scale);
			body_record->m_body = std::make_unique<pr::physics::RigidBody>(shape_record.Shape(), pr::physics::ToNative(value.object_to_world), pr::physics::Inertia::Infinite(), scale);
			if (has_mass)
			{
				auto distribution = pr::physics::ToNative(value.mass_distribution);

				// Derive mass properties from the shape using the requested mass distribution. Static and kinematic bodies keep them for a later switch
				// to Dynamic. Shapes that cannot hold a shell are caller errors.
				auto DeriveMassProperties = [&](bool is_density)
				{
					// Report unsupported shape and distribution combinations as invalid arguments
					try
					{
						body_record->m_body->Shape(shape_record.Shape(), value.mass_or_density, is_density, distribution);
					}
					catch (std::invalid_argument const& ex)
					{
						throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, ex.what());
					}
				};

				switch (value.mass_mode)
				{
					case PhysicsMassMode::ExplicitInertia:
					{
						// Supplied inertia describes the prototype about its centre. No collision leaf is visited.
						pr::physics::SetBodyInertia(*body_record->m_body, value.inertia, scale, distribution);
						break;
					}
					case PhysicsMassMode::Mass:
					{
						if (!(value.mass_or_density > 0.0f))
							throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body mass must be positive");

						DeriveMassProperties(false);
						break;
					}
					case PhysicsMassMode::Density:
					{
						if (!(value.mass_or_density > 0.0f))
							throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body density must be positive");

						DeriveMassProperties(true);
						break;
					}
					case PhysicsMassMode::MaterialDensity:
					{
						// Each leaf takes the density of its own material, so compounds can mix materials.
						auto mp = pr::physics::MaterialMassProperties(record, shape_record, distribution).Scaled(scale, distribution);
						body_record->m_body->SetMassProperties(pr::physics::Inertia{mp}, mp.m_centre_of_mass);
						break;
					}
					default:
					{
						throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Unknown body mass mode");
					}
				}
			}
			// Set the motion type. Static and kinematic bodies start at rest; dynamic bodies take the initial momentum.
			switch (motion)
			{
				case pr::physics::ERigidBodyMotion::Static:
				case pr::physics::ERigidBodyMotion::Kinematic:
				{
					body_record->m_body->Motion(motion, pr::v8motion{});
					break;
				}
				case pr::physics::ERigidBodyMotion::Dynamic:
				{
					body_record->m_body->MomentumWS(pr::physics::ToForce(value.momentum));
					break;
				}
				default:
				{
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body motion type is invalid");
				}
			}

			body_record->m_body->GravityWS(pr::physics::ToNative(value.gravity));
			body_record->m_body->CollisionFilter(value.collision_layer, value.collision_mask);
			body_record->m_body->NeverSleep(pr::physics::HasFlag(value.flags, PhysicsBodyFlags::NeverSleep));
			body_record->m_body->IgnoreWater(pr::physics::HasFlag(value.flags, PhysicsBodyFlags::IgnoreWater));
			body_record->m_body->Sleeping(pr::physics::HasFlag(value.flags, PhysicsBodyFlags::Sleeping));
			body_record->m_shape = value.shape;
			body_record->m_user_tag = value.user_tag;
			body_record->m_enabled = pr::physics::HasFlag(value.flags, PhysicsBodyFlags::Enabled);

			auto [slot, index] = pr::physics::AllocateSlot(record.m_bodies);
			slot.m_object = std::move(body_record);
			*body = pr::physics::MakeChildHandle(record.m_cookie, index, slot.m_generation);
			record.m_body_handles.emplace(slot.m_object->m_body.get(), *body);
			++shape_record.m_body_refs;
		});
	}

	PhysicsStatus __stdcall Physics_BodyDestroy(PhysicsEngineHandle engine, PhysicsBodyHandle body)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto [body_record, index] = pr::physics::RequireChild(record, body, record.m_bodies);
			if (body_record.m_constraint_refs != 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body is still referenced by one or more persistent constraints");

			// Drop the borrowed mask owner before its address can be reused.
			record.m_engine->BodyWaterExclusions(*body_record.m_body, {});
			record.m_body_handles.erase(body_record.m_body.get());
			--pr::physics::RequireShape(record, body_record.m_shape).m_body_refs;

			// Remove the body's ignore pairs so a later body that reuses the slot does not inherit them
			std::erase_if(record.m_collision_ignore_pairs, [body](auto const& pair) { return pair.first == body || pair.second == body; });

			auto& slot = record.m_bodies[index];
			slot.m_object.reset();
			pr::physics::AdvanceGeneration(slot.m_generation);
		});
	}

	PhysicsStatus __stdcall Physics_BodyCollisionIgnoreSet(PhysicsEngineHandle engine, PhysicsBodyHandle body_a, PhysicsBodyHandle body_b, std::int32_t ignore)
	{
		return pr::physics::ApiCall([&]
		{
			// Validate the request before changing the pair list
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (ignore != 0 && ignore != 1)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Collision ignore flag must be 0 or 1");
			if (body_a == body_b)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "A collision ignore pair needs two different bodies");

			pr::physics::RequireBody(record, body_a);
			pr::physics::RequireBody(record, body_b);

			// Store the pair in canonical order in the sorted list. Setting the current state again does nothing.
			auto pair = std::pair{std::min(body_a, body_b), std::max(body_a, body_b)};
			auto& pairs = record.m_collision_ignore_pairs;
			auto iter = std::ranges::lower_bound(pairs, pair);
			auto exists = iter != pairs.end() && *iter == pair;
			if (ignore != 0 && !exists)
				pairs.insert(iter, pair);
			else if (ignore == 0 && exists)
				pairs.erase(iter);
		});
	}

	PhysicsStatus __stdcall Physics_BodyCollisionIgnoreCopy(PhysicsEngineHandle engine, PhysicsBodyPair* pairs, std::uint32_t capacity, std::uint32_t* required)
	{
		return pr::physics::ApiCall([&]
		{
			// Report the count first so a caller can size its buffer after a BufferTooSmall failure
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Collision ignore pair required-count pointer is null");

			*required = static_cast<std::uint32_t>(record.m_collision_ignore_pairs.size());
			if (capacity < *required || (*required != 0 && pairs == nullptr))
				throw pr::physics::ApiException(PhysicsStatus::BufferTooSmall, "Collision ignore pair buffer is too small");

			// Copy in the stored sorted order
			for (auto i = std::uint32_t{}; i != *required; ++i)
			{
				auto const& [body_a, body_b] = record.m_collision_ignore_pairs[i];
				pairs[i] = PhysicsBodyPair{
					.body_a = body_a,
					.body_b = body_b,
				};
			}
		});
	}

	PhysicsStatus __stdcall Physics_BodyStateGet(PhysicsEngineHandle engine, PhysicsBodyHandle body, PhysicsBodyState* state)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (state == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body state output pointer is null");

			pr::physics::FillBodyState(*state, body, pr::physics::RequireBody(record, body));
		});
	}

	PhysicsStatus __stdcall Physics_BodyStateSet(PhysicsEngineHandle engine, PhysicsBodyHandle body, PhysicsBodyState const* state)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireStruct(state);
			auto& body_record = pr::physics::RequireBody(record, body);
			if (value.body != 0 && value.body != body)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body state identifies a different body");
			if (value.shape != body_record.m_shape)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body shape cannot be changed through BodyStateSet");
			pr::physics::RequireKnownFlags(value.flags, pr::physics::KnownBodyFlags, "Body state flags");
			pr::physics::RequireConsistentSleepFlags(value.flags, PhysicsBodyFlags::Sleeping, PhysicsBodyFlags::NeverSleep, "Body state flags");
			pr::physics::RequireBodyMass(pr::physics::RequireMotionType(value.motion_type), value.inertia);

			pr::physics::ApplyBodyState(body_record, value);
			if (!body_record.m_enabled)
				record.m_engine->BodyWaterExclusions(*body_record.m_body, {});
		});
	}

	// Replace mass properties without rewriting the body's independent motion, contact filter or accumulated forces.
	PhysicsStatus __stdcall Physics_BodySetInertiaAndWake(PhysicsEngineHandle engine, PhysicsBodyHandle body, PhysicsInertia const* inertia)
	{
		return pr::physics::ApiCall([&]
		{
			// Body state may only change between steps on the owner thread.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto& rb = *pr::physics::RequireBody(record, body).m_body;
			if (inertia == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Body inertia is required");

			// Wake even for an equal inertia: the caller may have moved the collision shape independently.
			pr::physics::RequireBodyMass(rb.Motion(), *inertia);
			rb.InvalidateContactsAndWake();
			pr::physics::SetBodyInertia(rb, *inertia);
		});
	}

	PhysicsStatus __stdcall Physics_CommandsApply(PhysicsEngineHandle engine, PhysicsBodyCommand const* commands, std::uint32_t command_count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			pr::physics::ApplyCommands(record, commands, command_count);
		});
	}

	PhysicsStatus __stdcall Physics_ArticulationCreate(PhysicsEngineHandle engine, PhysicsArticulationDesc const* desc, PhysicsArticulationLink const* links, PhysicsArticulationJoint const* joints, PhysicsArticulationHandle* articulation)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireStruct(desc);
			if (articulation == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation output pointer is null");
			if (value.link_count == 0 || links == nullptr || (value.link_count > 1 && joints == nullptr))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation topology arrays are incomplete");
			pr::physics::RequireKnownFlags(value.flags, static_cast<std::uint32_t>(PhysicsArticulationFlags::Enabled) | static_cast<std::uint32_t>(PhysicsArticulationFlags::Sleeping) | static_cast<std::uint32_t>(PhysicsArticulationFlags::NeverSleep), "Articulation flags");
			pr::physics::RequireConsistentSleepFlags(value.flags, PhysicsArticulationFlags::Sleeping, PhysicsArticulationFlags::NeverSleep, "Articulation flags");
			pr::physics::ToNative(value.root_type);

			// Validate and translate the complete topology before the builder consumes any link.
			auto native_links = std::vector<pr::physics::ArticulationLinkDesc>{};
			auto native_joints = std::vector<pr::physics::ArticulationJointDesc>{};
			auto retained_shapes = std::vector<PhysicsShapeHandle>(value.link_count);
			native_links.reserve(value.link_count);
			native_joints.reserve(value.link_count - 1);
			for (auto link_index = std::uint32_t{}; link_index != value.link_count; ++link_index)
			{
				auto const& link = pr::physics::RequireStruct(&links[link_index]);
				if ((link_index == 0 && link.parent_index != -1) ||
					(link_index != 0 && (link.parent_index < 0 || static_cast<std::uint32_t>(link.parent_index) >= link_index)))
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation links must be in parent-before-child order with root parent -1");

				native_links.push_back(pr::physics::ToNative(record, link, retained_shapes[link_index]));
				if (link_index != 0)
					native_joints.push_back(pr::physics::ToNative(pr::physics::RequireStruct(&joints[link_index - 1])));
			}

			// Consume the validated topology into one immutable native tree.
			auto builder = pr::physics::ArticulationBuilder{};
			auto native_handles = std::vector<pr::physics::LinkHandle>{};
			native_handles.reserve(value.link_count);
			switch (value.root_type)
			{
				case PhysicsArticulationRoot::Fixed:
				{
					native_handles.push_back(builder.AddFixedRoot(native_links[0], pr::physics::ToNative(value.root_to_world)));
					break;
				}
				case PhysicsArticulationRoot::Floating:
				{
					native_handles.push_back(builder.AddFloatingRoot(native_links[0], pr::physics::ToNative(value.root_to_world), pr::physics::ToMotion(value.root_velocity)));
					break;
				}
				default:
				{
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation root type is invalid");
				}
			}
			for (auto link_index = std::uint32_t{1}; link_index != value.link_count; ++link_index)
			{
				auto parent_index = static_cast<std::uint32_t>(links[link_index].parent_index);
				native_handles.push_back(builder.AddLink(native_handles[parent_index], native_joints[link_index - 1], native_links[link_index]));
			}

			auto articulation_record = std::make_unique<pr::physics::ArticulationRecord>();
			articulation_record->m_articulation = std::make_unique<pr::physics::Articulation>(builder.Build());
			articulation_record->m_shapes = retained_shapes;
			articulation_record->m_user_tag = value.user_tag;
			articulation_record->m_enabled = pr::physics::HasFlag(value.flags, PhysicsArticulationFlags::Enabled);
			articulation_record->m_articulation->NeverSleep(pr::physics::HasFlag(value.flags, PhysicsArticulationFlags::NeverSleep));
			articulation_record->m_articulation->Sleeping(pr::physics::HasFlag(value.flags, PhysicsArticulationFlags::Sleeping));

			// Publish the ABI handle only after all topology construction and allocation has succeeded.
			auto [slot, index] = pr::physics::AllocateSlot(record.m_articulations);
			auto handle = pr::physics::MakeChildHandle(record.m_cookie, index, slot.m_generation);
			slot.m_object = std::move(articulation_record);
			for (auto shape : retained_shapes)
			{
				if (shape != 0)
					++pr::physics::RequireShape(record, shape).m_articulation_refs;
			}
			*articulation = handle;
		});
	}

	PhysicsStatus __stdcall Physics_ArticulationDestroy(PhysicsEngineHandle engine, PhysicsArticulationHandle articulation)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto [articulation_record, index] = pr::physics::RequireChild(record, articulation, record.m_articulations);
			if (articulation_record.m_constraint_refs != 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation is still referenced by one or more persistent constraints");

			for (auto shape : articulation_record.m_shapes)
			{
				if (shape != 0)
					--pr::physics::RequireShape(record, shape).m_articulation_refs;
			}
			auto& slot = record.m_articulations[index];
			slot.m_object.reset();
			pr::physics::AdvanceGeneration(slot.m_generation);
		});
	}

	PhysicsStatus __stdcall Physics_ArticulationStateGet(PhysicsEngineHandle engine, PhysicsArticulationHandle articulation, PhysicsArticulationState* state, float* positions, float* velocities, float* accelerations, float* forces, std::uint32_t scalar_capacity, std::uint32_t* scalar_required)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (state == nullptr || scalar_required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation state output pointers are incomplete");

			auto& articulation_record = pr::physics::RequireArticulation(record, articulation);
			pr::physics::FillArticulationState(*state, articulation, articulation_record);
			*scalar_required = state->joint_dof_count;
			if (scalar_capacity < *scalar_required || (*scalar_required != 0 && (positions == nullptr || velocities == nullptr || accelerations == nullptr || forces == nullptr)))
				throw pr::physics::ApiException(PhysicsStatus::BufferTooSmall, "Articulation scalar buffers are too small");

			// Flatten only non-root reduced coordinates; floating-root spatial state remains in ArticulationState.
			auto scalar_offset = std::uint32_t{};
			auto& native = *articulation_record.m_articulation;
			for (auto link_index = 1; link_index != native.LinkCount(); ++link_index)
			{
				auto link = native.LinkAt(link_index);
				auto position = native.JointPosition(link);
				auto velocity = native.JointVelocity(link);
				auto acceleration = native.JointAcceleration(link);
				auto force = native.JointForce(link);
				if (position.empty())
					continue;

				std::ranges::copy(position, positions + scalar_offset);
				std::ranges::copy(velocity, velocities + scalar_offset);
				std::ranges::copy(acceleration, accelerations + scalar_offset);
				std::ranges::copy(force, forces + scalar_offset);
				scalar_offset += static_cast<std::uint32_t>(position.size());
			}
		});
	}

	PhysicsStatus __stdcall Physics_ArticulationStateSet(PhysicsEngineHandle engine, PhysicsArticulationHandle articulation, PhysicsArticulationState const* state, float const* positions, float const* velocities, float const* forces, std::uint32_t scalar_count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireStruct(state);
			auto& articulation_record = pr::physics::RequireArticulation(record, articulation);
			pr::physics::ValidateArticulationState(value, articulation, articulation_record, positions, velocities, forces, scalar_count);
			pr::physics::ApplyArticulationState(articulation_record, value, positions, velocities, forces);
		});
	}

	PhysicsStatus __stdcall Physics_ArticulationLinksCopy(PhysicsEngineHandle engine, PhysicsArticulationHandle articulation, PhysicsArticulationLinkState* links, std::uint32_t capacity, std::uint32_t* required)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation link required-count pointer is null");

			auto& articulation_record = pr::physics::RequireArticulation(record, articulation);
			auto& native = *articulation_record.m_articulation;
			*required = static_cast<std::uint32_t>(native.LinkCount());
			if (capacity < *required || (*required != 0 && links == nullptr))
				throw pr::physics::ApiException(PhysicsStatus::BufferTooSmall, "Articulation link buffer is too small");

			// Refresh derived kinematics once, then copy every link in stable topological order.
			native.UpdateKinematics();
			for (auto link_index = std::uint32_t{}; link_index != *required; ++link_index)
			{
				auto link = native.LinkAt(static_cast<int>(link_index));
				auto parent = native.Parent(link);
				links[link_index] = PhysicsArticulationLinkState{
					.header = {sizeof(PhysicsArticulationLinkState), PHYSICS_STRUCT_VERSION},
					.articulation = articulation,
					.link_index = link_index,
					.parent_index = parent ? static_cast<std::int32_t>(parent.m_index) : -1,
					.shape = articulation_record.m_shapes[link_index],
					.link_to_world = pr::physics::FromNative(native.LinkToWorld(link)),
					.velocity = pr::physics::FromNative(native.LinkVelocity(link)),
					.acceleration = pr::physics::FromNative(native.LinkAcceleration(link)),
					.external_force = pr::physics::FromNative(native.ExternalForce(link)),
					.gravity = pr::physics::FromNative(native.GravityWS(link)),
				};
			}
		});
	}

	PhysicsStatus __stdcall Physics_ArticulationLinkForceSet(PhysicsEngineHandle engine, PhysicsArticulationHandle articulation, std::uint32_t link_index, PhysicsSpatialVector const* force)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (force == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation link force pointer is null");

			auto& articulation_record = pr::physics::RequireArticulation(record, articulation);
			articulation_record.m_articulation->ExternalForce(pr::physics::RequireLink(articulation_record, link_index), pr::physics::ToForce(*force));
		});
	}

	PhysicsStatus __stdcall Physics_ArticulationLinkForceApply(PhysicsEngineHandle engine, PhysicsArticulationHandle articulation, std::uint32_t link_index, PhysicsSpatialVector const* force)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (force == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation link force pointer is null");

			auto& articulation_record = pr::physics::RequireArticulation(record, articulation);
			articulation_record.m_articulation->ApplyExternalForce(pr::physics::RequireLink(articulation_record, link_index), pr::physics::ToForce(*force));
		});
	}

	PhysicsStatus __stdcall Physics_ArticulationLinkGravitySet(PhysicsEngineHandle engine, PhysicsArticulationHandle articulation, std::uint32_t link_index, PhysicsVector4 const* gravity)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (gravity == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Articulation link gravity pointer is null");

			auto& articulation_record = pr::physics::RequireArticulation(record, articulation);
			articulation_record.m_articulation->GravityWS(pr::physics::RequireLink(articulation_record, link_index), pr::physics::ToNative(*gravity));
		});
	}

	PhysicsStatus __stdcall Physics_ConstraintCreateD6(PhysicsEngineHandle engine, PhysicsD6Constraint const* desc, PhysicsConstraintHandle* constraint)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto const& value = pr::physics::RequireStruct(desc);
			if (constraint == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Constraint output pointer is null");

			auto constraint_record = std::make_unique<pr::physics::ConstraintRecord>();
			constraint_record->m_desc = value;
			constraint_record->m_desc.header = {sizeof(PhysicsD6Constraint), PHYSICS_STRUCT_VERSION};
			constraint_record->m_desc.reserved = 0;
			auto native_desc = pr::physics::ToNative(record, value, constraint_record->m_body_refs, constraint_record->m_articulation_refs);
			auto [slot, index] = pr::physics::AllocateSlot(record.m_constraints);
			auto handle = pr::physics::MakeChildHandle(record.m_cookie, index, slot.m_generation);
			constraint_record->m_constraint = record.m_constraint_set.Add(native_desc);
			try
			{
				record.m_constraint_handles.emplace(pr::physics::NativeConstraintKey(constraint_record->m_constraint), handle);
			}
			catch (...)
			{
				record.m_constraint_set.Remove(constraint_record->m_constraint);
				throw;
			}

			slot.m_object = std::move(constraint_record);
			pr::physics::RetainConstraintReferences(record, *slot.m_object);
			*constraint = handle;
		});
	}

	PhysicsStatus __stdcall Physics_ConstraintGetD6(PhysicsEngineHandle engine, PhysicsConstraintHandle constraint, PhysicsD6Constraint* desc, std::int32_t* broken)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (desc == nullptr || broken == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Constraint output pointers are incomplete");

			auto& constraint_record = pr::physics::RequireConstraint(record, constraint);
			*desc = constraint_record.m_desc;
			*broken = record.m_constraint_set.IsBroken(constraint_record.m_constraint);
		});
	}

	PhysicsStatus __stdcall Physics_ConstraintUpdateD6(PhysicsEngineHandle engine, PhysicsConstraintHandle constraint, PhysicsD6Constraint const* desc)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			pr::physics::RequireStruct(desc);
			pr::physics::UpdateConstraints(record, &constraint, desc, 1);
		});
	}

	PhysicsStatus __stdcall Physics_ConstraintUpdateD6Batch(PhysicsEngineHandle engine, PhysicsConstraintHandle const* constraints, PhysicsD6Constraint const* descs, std::uint32_t count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			pr::physics::UpdateConstraints(record, constraints, descs, count);
		});
	}

	PhysicsStatus __stdcall Physics_ConstraintSetEnabled(PhysicsEngineHandle engine, PhysicsConstraintHandle constraint, std::int32_t enabled)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto& constraint_record = pr::physics::RequireConstraint(record, constraint);
			record.m_constraint_set.SetEnabled(constraint_record.m_constraint, enabled != 0);
			auto flags = static_cast<std::uint32_t>(constraint_record.m_desc.flags);
			auto enabled_bit = static_cast<std::uint32_t>(PhysicsConstraintFlags::Enabled);
			constraint_record.m_desc.flags = static_cast<PhysicsConstraintFlags>(enabled != 0 ? flags | enabled_bit : flags & ~enabled_bit);
		});
	}

	PhysicsStatus __stdcall Physics_ConstraintRepair(PhysicsEngineHandle engine, PhysicsConstraintHandle constraint)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto& constraint_record = pr::physics::RequireConstraint(record, constraint);
			record.m_constraint_set.Repair(constraint_record.m_constraint);
		});
	}

	PhysicsStatus __stdcall Physics_ConstraintDestroy(PhysicsEngineHandle engine, PhysicsConstraintHandle constraint)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			auto [constraint_record, index] = pr::physics::RequireChild(record, constraint, record.m_constraints);
			record.m_constraint_set.Remove(constraint_record.m_constraint);
			record.m_constraint_handles.erase(pr::physics::NativeConstraintKey(constraint_record.m_constraint));
			pr::physics::ReleaseConstraintReferences(record, constraint_record);
			auto& slot = record.m_constraints[index];
			slot.m_object.reset();
			pr::physics::AdvanceGeneration(slot.m_generation);
		});
	}

	PhysicsStatus __stdcall Physics_BeginStep(PhysicsEngineHandle engine, float elapsed_seconds, double absolute_time_seconds, PhysicsBodyCommand const* commands, std::uint32_t command_count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			pr::physics::BeginStep(*scope, elapsed_seconds, absolute_time_seconds, 1, commands, command_count);
		});
	}

	PhysicsStatus __stdcall Physics_BeginStepEx(PhysicsEngineHandle engine, float elapsed_seconds, double absolute_time_seconds, std::uint32_t substep_count, PhysicsBodyCommand const* commands, std::uint32_t command_count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			pr::physics::BeginStep(*scope, elapsed_seconds, absolute_time_seconds, substep_count, commands, command_count);
		});
	}

	PhysicsStatus __stdcall Physics_CompleteStep(PhysicsEngineHandle engine)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			pr::physics::CompleteStep(*scope);
		});
	}

	PhysicsStatus __stdcall Physics_Step(PhysicsEngineHandle engine, float elapsed_seconds, double absolute_time_seconds, PhysicsBodyCommand const* commands, std::uint32_t command_count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::BeginStep(record, elapsed_seconds, absolute_time_seconds, 1, commands, command_count);
			pr::physics::CompleteStep(record);
		});
	}

	PhysicsStatus __stdcall Physics_StepEx(PhysicsEngineHandle engine, float elapsed_seconds, double absolute_time_seconds, std::uint32_t substep_count, PhysicsBodyCommand const* commands, std::uint32_t command_count)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::BeginStep(record, elapsed_seconds, absolute_time_seconds, substep_count, commands, command_count);
			pr::physics::CompleteStep(record);
		});
	}

	PhysicsStatus __stdcall Physics_SnapshotCopy(PhysicsEngineHandle engine, PhysicsBodySnapshot* snapshots, std::uint32_t capacity, std::uint32_t* required)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Snapshot required-count pointer is null");

			auto count = std::uint32_t{};
			for (auto const& slot : record.m_bodies)
				count += slot.m_object && slot.m_object->m_enabled ? 1U : 0U;

			*required = count;
			if (capacity < count || (count != 0 && snapshots == nullptr))
				throw pr::physics::ApiException(PhysicsStatus::BufferTooSmall, "Snapshot buffer is too small");

			auto output = std::uint32_t{};
			for (auto i = std::size_t{}; i != record.m_bodies.size(); ++i)
			{
				auto const& slot = record.m_bodies[i];
				if (!slot.m_object || !slot.m_object->m_enabled)
					continue;

				snapshots[output++] = pr::physics::MakeSnapshot(
					pr::physics::MakeChildHandle(record.m_cookie, i, slot.m_generation),
					*slot.m_object);
			}
		});
	}

	// Return selected snapshots and the size of the complete enabled set from the same idle state.
	PhysicsStatus __stdcall Physics_SnapshotCopyFiltered(PhysicsEngineHandle engine, pr::physics::EMotionMask motion_mask, PhysicsBodySnapshot* snapshots, std::uint32_t capacity, std::uint32_t* required, std::uint32_t* enabled)
	{
		// Keep body slots stable while counting and copying.
		return pr::physics::ApiCall([&]
		{
			// A zero-capacity query needs no destination.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (!required || !enabled || (!snapshots && capacity != 0))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Invalid filtered snapshot output");

			// Keep counting after overflow so the caller can resize without a separate count pass.
			auto total = std::uint32_t{};
			auto count = std::uint32_t{};
			for (auto i = std::size_t{}; i != record.m_bodies.size(); ++i)
			{
				// Exclude disabled slots from both counts, but apply the mask only to the output.
				auto const& slot = record.m_bodies[i];
				if (!slot.m_object || !slot.m_object->m_enabled)
					continue;

				++total;
				auto motion = pr::physics::ToAbi(slot.m_object->m_body->Motion());
				if ((static_cast<std::uint32_t>(motion_mask) & (1U << static_cast<std::uint32_t>(motion))) == 0)
					continue;

				// Use the same generation and completed state as an unfiltered copy.
				if (count < capacity)
					snapshots[count] = pr::physics::MakeSnapshot(pr::physics::MakeChildHandle(record.m_cookie, i, slot.m_generation), *slot.m_object);

				++count;
			}
			*enabled = total;
			*required = count;
			if (count > capacity)
				throw pr::physics::ApiException(PhysicsStatus::BufferTooSmall, "Filtered snapshot buffer is too small");
		});
	}

	PhysicsStatus __stdcall Physics_DebugLinesCopy(PhysicsEngineHandle engine, pr::physics::EMotionMask motion_mask, pr::physics::DebugLine* lines, std::uint32_t capacity, std::uint32_t* required)
	{
		return pr::physics::ApiCall([&]
		{
			// Shapes and transforms are only stable between steps.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Debug line required-count pointer is null");
			if (lines == nullptr && capacity != 0)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Debug line buffer is null");

			// Outline each selected body in one walk. Segments are written while they fit and always counted, so a buffer that is large enough
			// is filled by a single call, and a small one still learns the full size.
			auto count = std::uint32_t{};
			for (auto i = std::size_t{}; i != record.m_bodies.size(); ++i)
			{
				// Skip empty slots, disabled bodies, shapeless bodies and motion types outside the mask.
				auto const& slot = record.m_bodies[i];
				if (!slot.m_object || !slot.m_object->m_enabled || !slot.m_object->m_body->HasShape())
					continue;

				auto const& body = *slot.m_object->m_body;
				auto motion_type = pr::physics::ToAbi(body.Motion());
				auto motion_bit = std::uint32_t{1} << static_cast<std::uint32_t>(motion_type);
				if ((static_cast<std::uint32_t>(motion_mask) & motion_bit) == 0)
					continue;

				// Tag each segment with its body's motion state for colouring.
				auto handle = pr::physics::MakeChildHandle(record.m_cookie, i, slot.m_generation);
				auto flags = pr::physics::BodyFlags(*slot.m_object);
				pr::collision::ShapeWireframe(body.Shape(), body.ShapeRootToWorld(), [&](pr::v4 const& a, pr::v4 const& b)
				{
					// Write the segment if it fits, and count it either way.
					if (count < capacity)
					{
						auto& line = lines[count];
						line.a = {a.x, a.y, a.z, 1.0f};
						line.b = {b.x, b.y, b.z, 1.0f};
						line.body = handle;
						line.motion_type = motion_type;
						line.flags = flags;
					}
					++count;
				});
			}

			// Report the full size, and fail when the buffer could not hold it.
			*required = count;
			if (capacity < count)
				throw pr::physics::ApiException(PhysicsStatus::BufferTooSmall, "Debug line buffer is too small");
		});
	}

	PhysicsStatus __stdcall Physics_EventsCopy(PhysicsEngineHandle engine, PhysicsEvent* events, std::uint32_t capacity, std::uint32_t* required)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireIdle(record);
			if (required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Event required-count pointer is null");

			*required = static_cast<std::uint32_t>(record.m_events.size());
			if (capacity < record.m_events.size() || (!record.m_events.empty() && events == nullptr))
				throw pr::physics::ApiException(PhysicsStatus::BufferTooSmall, "Event buffer is too small");

			std::ranges::copy(record.m_events, events);
		});
	}

	PhysicsStatus __stdcall Physics_DiagnosticsGet(PhysicsEngineHandle engine, PhysicsDiagnostics* diagnostics)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			if (diagnostics == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Diagnostics output pointer is null");

			auto const& profile = record.m_engine->LastStepProfile();
			auto const& collisions = record.m_engine->LastCollisionStats();
			auto const& features = record.m_engine->LastFeatureStats();
			auto device_removed_reason = record.m_engine->Device()->GetDeviceRemovedReason();
			auto body_count = std::ranges::count_if(record.m_bodies, [](auto const& slot) { return slot.m_object != nullptr; });
			auto shape_count = std::ranges::count_if(record.m_shapes, [](auto const& slot) { return slot.m_object != nullptr; });
			auto articulation_count = std::ranges::count_if(record.m_articulations, [](auto const& slot) { return slot.m_object != nullptr; });
			auto constraint_count = std::ranges::count_if(record.m_constraints, [](auto const& slot) { return slot.m_object != nullptr; });

			*diagnostics = PhysicsDiagnostics{
				.header = {sizeof(PhysicsDiagnostics), PHYSICS_STRUCT_VERSION},
				.profile = {
					profile.m_new_frame_ms,
					profile.m_pack_ms,
					profile.m_upload_ms,
					profile.m_external_forces_ms,
					profile.m_integrate_ms,
					profile.m_sleepwake_ms,
					profile.m_broadphase_ms,
					profile.m_collide_ms,
					profile.m_resolve_ms,
					profile.m_selective_ms,
					profile.m_sleepupdate_ms,
					profile.m_readback_ms,
					profile.m_gpu_run_ms,
					profile.m_gpu_prepare_ms,
					profile.m_gpu_execute_ms,
					profile.m_gpu_wait_ms,
					profile.m_gpu_reset_ms,
					profile.m_unpack_ms,
				},
				.submitted_step = record.m_submitted_step,
				.completed_step = record.m_completed_step,
				.body_count = static_cast<std::int32_t>(body_count),
				.shape_count = static_cast<std::int32_t>(shape_count),
				.pair_count = collisions.m_pair_count,
				.contact_count = collisions.m_contact_count,
				.max_pairs = collisions.m_max_pairs,
				.max_contacts = collisions.m_max_contacts,
				.collision_event_count = std::min(collisions.m_event_count, collisions.m_event_capacity),
				.collision_event_capacity = collisions.m_event_capacity,
				.collision_event_overflow_substep = collisions.m_event_overflow_substep,
				.step_pending = record.m_submitted_step != record.m_completed_step,
				.device_removed_reason = device_removed_reason == S_OK ? 0 : device_removed_reason,
				.articulation_count = static_cast<std::int32_t>(articulation_count),
				.constraint_count = static_cast<std::int32_t>(constraint_count),
				.constraints = pr::physics::ToAbi(features.m_constraints),
				.articulations = pr::physics::ToAbi(features.m_articulations),
				.coupled = pr::physics::ToAbi(features.m_coupled),
				.frame_output = pr::physics::ToAbi(features.m_frame_output),
				.failure = pr::physics::ToAbi(features.m_failure),
			};
		});
	}

	PhysicsStatus __stdcall Physics_StateChecksumGet(PhysicsEngineHandle engine, std::uint64_t* checksum)
	{
		return pr::physics::ApiCall([&]
		{
			// Hash the completed state on request only, because the walk covers every body and articulation.
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			if (checksum == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checksum output pointer is null");

			*checksum = pr::physics::StateChecksum(record);
		});
	}

	PhysicsStatus __stdcall Physics_CheckpointSize(PhysicsEngineHandle engine, std::uint64_t* required)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::DrainPendingStep(record);
			if (required == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint size output pointer is null");

			*required = pr::physics::CheckpointRequiredSize(record);
		});
	}

	PhysicsStatus __stdcall Physics_CheckpointWrite(PhysicsEngineHandle engine, void* buffer, std::uint64_t capacity, std::uint64_t* written)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::DrainPendingStep(record);
			if (written == nullptr)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint written-size output pointer is null");

			auto required = pr::physics::CheckpointRequiredSize(record);
			*written = required;
			if (buffer == nullptr || capacity < required)
				throw pr::physics::ApiException(PhysicsStatus::BufferTooSmall, "Checkpoint buffer is too small");

			auto shape_count = std::ranges::count_if(record.m_shapes, [](auto const& slot) { return slot.m_object != nullptr; });
			auto body_count = std::ranges::count_if(record.m_bodies, [](auto const& slot) { return slot.m_object != nullptr; });
			auto header = pr::physics::CheckpointHeader{
				.m_magic = pr::physics::CheckpointMagic,
				.m_version = PHYSICS_CHECKPOINT_VERSION,
				.m_header_size = sizeof(pr::physics::CheckpointHeader),
				.m_total_size = required,
				.m_payload_checksum = 0,
				.m_engine_cookie = record.m_cookie,
				.m_reserved0 = 0,
				.m_shape_count = static_cast<std::uint32_t>(shape_count),
				.m_body_count = static_cast<std::uint32_t>(body_count),
				.m_ignore_pair_count = static_cast<std::uint32_t>(record.m_collision_ignore_pairs.size()),
				.m_submitted_step = record.m_submitted_step,
				.m_completed_step = record.m_completed_step,
				.m_config = {},
			};
			pr::physics::FromNative(header.m_config, record.m_engine->Config());

			auto output = static_cast<std::byte*>(buffer);
			pr::physics::WriteCheckpointValue(output, header);

			// Materials and active objects are written in stable numeric order for reproducible checkpoints.
			for (auto id = 0; id != pr::physics::Material::MaxMaterialId; ++id)
			{
				auto native = record.m_engine->Material(id);
				auto material = PhysicsMaterial{
					.header = {sizeof(PhysicsMaterial), PHYSICS_STRUCT_VERSION},
					.id = native.m_id,
					.static_friction = native.m_friction_static,
					.normal_elasticity = native.m_elasticity_norm,
					.tangential_elasticity = native.m_elasticity_tang,
					.torsional_elasticity = native.m_elasticity_tors,
					.density = native.m_density,
					.rolling_resistance = native.m_rolling_resistance,
					.spin_resistance = native.m_spin_resistance,
				};
				pr::physics::WriteCheckpointValue(output, material);
			}
			for (auto i = std::size_t{}; i != record.m_shapes.size(); ++i)
			{
				auto const& slot = record.m_shapes[i];
				if (!slot.m_object)
					continue;

				auto shape_header = pr::physics::CheckpointShape{
					.m_handle = pr::physics::MakeChildHandle(record.m_cookie, i, slot.m_generation),
					.m_size = static_cast<std::uint32_t>(slot.m_object->m_data.size()),
					.m_child_count = static_cast<std::uint32_t>(slot.m_object->m_children.size()),
				};
				pr::physics::WriteCheckpointValue(output, shape_header);
				memcpy(output, slot.m_object->m_data.data(), slot.m_object->m_data.size());
				output += slot.m_object->m_data.size();
				for (auto child : slot.m_object->m_children)
					pr::physics::WriteCheckpointValue(output, child);
			}
			for (auto i = std::size_t{}; i != record.m_bodies.size(); ++i)
			{
				auto const& slot = record.m_bodies[i];
				if (!slot.m_object)
					continue;

				auto body_entry = pr::physics::CheckpointBody{};
				body_entry.m_shape_scale = slot.m_object->m_body->ShapeScale();
				pr::physics::FillBodyState(
					body_entry.m_state,
					pr::physics::MakeChildHandle(record.m_cookie, i, slot.m_generation),
					*slot.m_object);
				pr::physics::WriteCheckpointValue(output, body_entry);
			}

			// Ignore pairs are already sorted and canonical
			for (auto const& [body_a, body_b] : record.m_collision_ignore_pairs)
				pr::physics::WriteCheckpointValue(output, PhysicsBodyPair{.body_a = body_a, .body_b = body_b});

			auto payload = static_cast<std::byte const*>(buffer) + sizeof(pr::physics::CheckpointHeader);
			header.m_payload_checksum = pr::physics::HashBytes(
				14695981039346656037ULL,
				payload,
				static_cast<std::size_t>(required - sizeof(pr::physics::CheckpointHeader)));
			memcpy(buffer, &header, sizeof(header));
		});
	}

	PhysicsStatus __stdcall Physics_CheckpointRead(PhysicsEngineHandle engine, void const* buffer, std::uint64_t size)
	{
		return pr::physics::ApiCall([&]
		{
			auto scope = pr::physics::EngineScope(engine);
			auto& record = *scope;
			pr::physics::RequireOwner(record);
			pr::physics::RequireIdle(record);
			if (buffer == nullptr || size < sizeof(pr::physics::CheckpointHeader))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint buffer is null or truncated");

			if (record.m_has_terrain || record.m_has_cylindrical_boundary)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint import would discard configured world surfaces; restore body states explicitly");

			if (std::ranges::any_of(record.m_shapes, [](auto const& slot) { return slot.m_object != nullptr; }) ||
				std::ranges::any_of(record.m_bodies, [](auto const& slot) { return slot.m_object != nullptr; }) ||
				std::ranges::any_of(record.m_articulations, [](auto const& slot) { return slot.m_object != nullptr; }) ||
				std::ranges::any_of(record.m_constraints, [](auto const& slot) { return slot.m_object != nullptr; }))
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint import requires an empty engine");

			auto input = static_cast<std::byte const*>(buffer);
			auto end = input + size;
			auto header = pr::physics::ReadCheckpointValue<pr::physics::CheckpointHeader>(input, end);
			if (header.m_magic != pr::physics::CheckpointMagic ||
				header.m_version != PHYSICS_CHECKPOINT_VERSION ||
				header.m_header_size != sizeof(pr::physics::CheckpointHeader))
				throw pr::physics::ApiException(PhysicsStatus::IncompatibleVersion, "Checkpoint format or version is incompatible");
			if (header.m_total_size != size)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint size does not match its header");

			auto checksum = pr::physics::HashBytes(
				14695981039346656037ULL,
				input,
				static_cast<std::size_t>(end - input));
			if (checksum != header.m_payload_checksum)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint checksum is invalid");
			if (header.m_submitted_step != header.m_completed_step)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint cannot contain an in-flight GPU step");

			// Parse and validate the complete checkpoint into temporary storage before changing live state.
			auto materials = std::array<PhysicsMaterial, pr::physics::Material::MaxMaterialId>{};
			for (auto id = std::size_t{}; id != materials.size(); ++id)
			{
				auto& material = materials[id];
				material = pr::physics::ReadCheckpointValue<PhysicsMaterial>(input, end);
				pr::physics::RequireStruct(&material);
				pr::physics::RequireMaterialId(material.id);
				if (material.id != static_cast<std::int32_t>(id))
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint material slot identity is invalid");
			}

			struct PendingShape
			{
				PhysicsShapeHandle m_handle;
				pr::byte_data<16> m_data;
				std::vector<PhysicsShapeHandle> m_children;
			};
			auto shapes = std::vector<PendingShape>{};
			shapes.reserve(header.m_shape_count);
			auto max_shape_index = std::size_t{};
			for (auto count = std::uint32_t{}; count != header.m_shape_count; ++count)
			{
				auto entry = pr::physics::ReadCheckpointValue<pr::physics::CheckpointShape>(input, end);
				if (pr::physics::ChildCookie(entry.m_handle) != header.m_engine_cookie)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint shape cookie is invalid");
				if (static_cast<std::uint64_t>(end - input) < entry.m_size)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint shape is truncated");

				auto data = std::span<std::byte const>{input, entry.m_size};
				pr::physics::ValidateCheckpointShape(data);
				input += entry.m_size;

				auto children = std::vector<PhysicsShapeHandle>{};
				children.reserve(entry.m_child_count);
				for (auto child_index = std::uint32_t{}; child_index != entry.m_child_count; ++child_index)
					children.push_back(pr::physics::ReadCheckpointValue<PhysicsShapeHandle>(input, end));

				shapes.push_back(PendingShape{entry.m_handle, pr::byte_data<16>{data}, std::move(children)});
				max_shape_index = std::max(max_shape_index, pr::physics::ChildIndex(entry.m_handle));
			}

			// Compound dependencies must resolve to exact shape identities in the same checkpoint.
			for (auto const& shape : shapes)
			{
				for (auto child : shape.m_children)
				{
					if (child == shape.m_handle ||
						pr::physics::ChildCookie(child) != header.m_engine_cookie ||
						std::ranges::none_of(shapes, [=](auto const& candidate) { return candidate.m_handle == child; }))
						throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint compound child identity is invalid");
				}
			}

			auto bodies = std::vector<pr::physics::CheckpointBody>{};
			bodies.reserve(header.m_body_count);
			auto max_body_index = std::size_t{};
			for (auto count = std::uint32_t{}; count != header.m_body_count; ++count)
			{
				auto entry = pr::physics::ReadCheckpointValue<pr::physics::CheckpointBody>(input, end);
				pr::physics::RequireStruct(&entry.m_state);
				pr::physics::RequireShapeScale(entry.m_shape_scale);
				if (pr::physics::ChildCookie(entry.m_state.body) != header.m_engine_cookie)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint body cookie is invalid");
				pr::physics::RequireKnownFlags(entry.m_state.flags, pr::physics::KnownBodyFlags, "Checkpoint body flags");
				pr::physics::RequireConsistentSleepFlags(entry.m_state.flags, PhysicsBodyFlags::Sleeping, PhysicsBodyFlags::NeverSleep, "Checkpoint body flags");
				pr::physics::RequireBodyMass(pr::physics::RequireMotionType(entry.m_state.motion_type), entry.m_state.inertia);

				bodies.push_back(entry);
				max_body_index = std::max(max_body_index, pr::physics::ChildIndex(entry.m_state.body));
			}

			// Ignore pairs must be canonical, strictly sorted, and name bodies in this checkpoint
			auto ignore_pairs = std::vector<std::pair<PhysicsBodyHandle, PhysicsBodyHandle>>{};
			ignore_pairs.reserve(header.m_ignore_pair_count);
			for (auto count = std::uint32_t{}; count != header.m_ignore_pair_count; ++count)
			{
				auto entry = pr::physics::ReadCheckpointValue<PhysicsBodyPair>(input, end);
				auto pair = std::pair{entry.body_a, entry.body_b};
				auto const known = [&](PhysicsBodyHandle handle)
				{
					return std::ranges::any_of(bodies, [=](auto const& body) { return body.m_state.body == handle; });
				};
				if (!(entry.body_a < entry.body_b) || !known(entry.body_a) || !known(entry.body_b) || (!ignore_pairs.empty() && !(ignore_pairs.back() < pair)))
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint collision ignore pair is invalid");

				ignore_pairs.push_back(pair);
			}
			if (input != end)
				throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint contains trailing data");

			// Every body and dependency must resolve before any live engine state is changed.
			for (auto i = std::size_t{}; i != shapes.size(); ++i)
			{
				if (std::ranges::any_of(std::span{shapes}.first(i), [&](auto const& candidate)
					{
						return pr::physics::ChildIndex(candidate.m_handle) == pr::physics::ChildIndex(shapes[i].m_handle);
					}))
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint contains duplicate shape slots");
			}
			for (auto i = std::size_t{}; i != bodies.size(); ++i)
			{
				if (std::ranges::none_of(shapes, [&](auto const& shape) { return shape.m_handle == bodies[i].m_state.shape; }))
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint body references an unknown shape");
				if (std::ranges::any_of(std::span{bodies}.first(i), [&](auto const& candidate)
					{
						return pr::physics::ChildIndex(candidate.m_state.body) == pr::physics::ChildIndex(bodies[i].m_state.body);
					}))
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint contains duplicate body slots");
			}

			// Materialise every owning object and lookup table off to the side so any allocation or state-validation failure leaves the live engine untouched.
			auto imported_shapes = std::vector<pr::physics::ObjectSlot<pr::physics::ShapeRecord>>(shapes.empty() ? 0 : max_shape_index + 1);
			for (auto& value : shapes)
			{
				auto index = pr::physics::ChildIndex(value.m_handle);
				auto& slot = imported_shapes[index];
				slot.m_generation = pr::physics::ChildGeneration(value.m_handle);
				slot.m_object = std::make_unique<pr::physics::ShapeRecord>();
				slot.m_object->m_data = std::move(value.m_data);
				slot.m_object->m_children = std::move(value.m_children);
			}
			auto require_imported_shape = [&](PhysicsShapeHandle handle) -> pr::physics::ShapeRecord&
			{
				auto const index = pr::physics::ChildIndex(handle);
				if (pr::physics::ChildCookie(handle) != header.m_engine_cookie ||
					index >= imported_shapes.size() ||
					imported_shapes[index].m_generation != pr::physics::ChildGeneration(handle) ||
					!imported_shapes[index].m_object)
					throw pr::physics::ApiException(PhysicsStatus::InvalidArgument, "Checkpoint shape identity is inconsistent");

				return *imported_shapes[index].m_object;
			};
			for (auto const& slot : imported_shapes)
			{
				if (!slot.m_object)
					continue;

				for (auto child : slot.m_object->m_children)
					++require_imported_shape(child).m_compound_refs;
			}

			auto imported_bodies = std::vector<pr::physics::ObjectSlot<pr::physics::BodyRecord>>(bodies.empty() ? 0 : max_body_index + 1);
			auto imported_body_handles = std::unordered_map<pr::physics::RigidBody const*, PhysicsBodyHandle>{};
			imported_body_handles.reserve(bodies.size());
			for (auto const& entry : bodies)
			{
				auto const& value = entry.m_state;
				auto index = pr::physics::ChildIndex(value.body);
				auto& shape_record = require_imported_shape(value.shape);
				auto& slot = imported_bodies[index];
				slot.m_generation = pr::physics::ChildGeneration(value.body);
				slot.m_object = std::make_unique<pr::physics::BodyRecord>();
				slot.m_object->m_body = std::make_unique<pr::physics::RigidBody>(shape_record.Shape(), pr::physics::ToNative(value.object_to_world), pr::physics::Inertia::Infinite(), entry.m_shape_scale);
				slot.m_object->m_shape = value.shape;
				pr::physics::ApplyBodyState(*slot.m_object, value);
				imported_body_handles.emplace(slot.m_object->m_body.get(), value.body);
				++shape_record.m_body_refs;
			}

			// Build a fresh native engine on the existing D3D device so configuration and material setup also complete before the live state changes.
			auto imported_engine = std::make_unique<pr::physics::Engine>(
				pr::physics::ToNative(pr::physics::RequireStruct(&header.m_config)),
				record.m_shader_cache.get(),
				record.m_engine->Device());
			for (auto const& value : materials)
			{
				imported_engine->Material(pr::physics::Material{
					.m_id = value.id,
					.m_friction_static = value.static_friction,
					.m_elasticity_norm = value.normal_elasticity,
					.m_elasticity_tang = value.tangential_elasticity,
					.m_elasticity_tors = value.torsional_elasticity,
					.m_density = value.density,
					.m_rolling_resistance = value.rolling_resistance,
					.m_spin_resistance = value.spin_resistance,
				});
			}
			record.BindEvents(*imported_engine);

			// Claim the restored namespace and commit only noexcept ownership swaps after all fallible work has succeeded.
			pr::physics::ClaimEngineCookie(record, header.m_engine_cookie);
			record.m_shapes.swap(imported_shapes);
			record.m_bodies.swap(imported_bodies);
			record.m_body_handles.swap(imported_body_handles);
			record.m_articulations.clear();
			record.m_constraints.clear();
			record.m_constraint_handles.clear();
			record.m_constraint_set = {};
			record.m_collision_ignore_pairs.swap(ignore_pairs);
			record.m_step_bodies.clear();
			record.m_step_articulations.clear();
			record.m_step_collision_ignore_pairs.clear();
			record.m_engine.swap(imported_engine);
			record.m_submitted_step = header.m_submitted_step;
			record.m_completed_step = header.m_completed_step;
			record.m_events.clear();
		});
	}
}
