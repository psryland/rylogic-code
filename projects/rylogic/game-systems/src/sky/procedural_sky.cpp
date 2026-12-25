//************************************
// Game Systems
//  Copyright (c) Rylogic Ltd 2025
//************************************
#include "pr/game-systems/forward.h"
#include "pr/game-systems/sky/procedural_sky.h"
#include "pr/game-systems/sky/weather_map.h"
#include "game-systems/src/shaders/hlsl/sky/procedural_sky_cbuf.hlsli"

#ifdef NDEBUG
#define PR_GAME_SYSTEMS_SHADER_COMPILED_DIR(file) PR_STRINGISE(game-systems/src/shaders/hlsl/compiled/release/##file)
#else
#define PR_GAME_SYSTEMS_SHADER_COMPILED_DIR(file) PR_STRINGISE(game-systems/src/shaders/hlsl/compiled/debug/##file)
#endif

namespace pr::game_systems
{
	namespace shader_code
	{
		// The sky's build-time shader bytecode
		namespace compiled
		{
			#include PR_GAME_SYSTEMS_SHADER_COMPILED_DIR(procedural_sky_vs.h)
			#include PR_GAME_SYSTEMS_SHADER_COMPILED_DIR(procedural_sky_ps.h)
		}
		static compute::ByteCode const procedural_sky_vs(compiled::procedural_sky_vs);
		static compute::ByteCode const procedural_sky_ps(compiled::procedural_sky_ps);
	}

	namespace
	{
		// Scramble a lattice point and seed into a well-mixed 32-bit value.
		uint32_t LatticeHash(int x, int y, uint32_t seed)
		{
			// Multiply by large odd constants and fold the high bits down so neighbouring cells are uncorrelated.
			auto h = s_cast<uint32_t>(x) * 0x8DA6B343u ^ s_cast<uint32_t>(y) * 0xD8163841u ^ seed * 0x165667B1u;
			h ^= h >> 13;
			h *= 0x5BD1E995u;
			h ^= h >> 15;
			return h;
		}

		// The angle, in radians, by which the camera-space point 'p' lies outside a view that looks along -Z with half-angle tangents 'tan_x'
		// and 'tan_y'. The angle is measured from the view axis, through the point, to the edge of the view. Negative inside the view.
		float AngleOutsideView(v4 p, float tan_x, float tan_y)
		{
			// The point's angle from the view axis, in its plane through the axis.
			auto r = std::hypot(p.x, p.y);
			auto angle = std::atan2(r, -p.z);
			if (r == 0)
				return angle - std::atan(std::min(tan_x, tan_y));

			// The edge of the view, in the same plane, is on whichever side of the view's rectangle that plane crosses first.
			auto ax = std::abs(p.x);
			auto ay = std::abs(p.y);
			auto edge = tan_x * ay < tan_y * ax ? tan_x * r / ax : tan_y * r / ay;
			return angle - std::atan(edge);
		}

		// Smooth gradient noise that repeats every 'period' lattice cells in x and y. Values lie in about [-0.7, 0.7] with a mean of 0.
		struct PeriodicNoise
		{
			int m_period;
			std::vector<v2> m_gradients;

			// Pick one random unit gradient per lattice point of one period.
			PeriodicNoise(int period, uint32_t seed)
				: m_period(period)
				, m_gradients(s_cast<size_t>(period) * period)
			{
				for (int y = 0; y != period; ++y)
				{
					for (int x = 0; x != period; ++x)
					{
						// Hash bits map to an angle, which gives uniformly distributed directions.
						auto angle = (LatticeHash(x, y, seed) & 0xFFFFu) * (6.2831853f / 65536.0f);
						m_gradients[s_cast<size_t>(y) * period + x] = v2(std::cos(angle), std::sin(angle));
					}
				}
			}

			// Noise at 'p', in lattice cells.
			float operator()(v2 p) const
			{
				// Blend the ramps from the four surrounding lattice points with a smooth fade, wrapping the lattice so the pattern repeats.
				auto ix = s_cast<int>(std::floor(p.x));
				auto iy = s_cast<int>(std::floor(p.y));
				auto f = v2(p.x - ix, p.y - iy);
				auto fade = [](float t)
				{
					return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
				};
				auto ramp = [&](int dx, int dy)
				{
					auto x = ((ix + dx) % m_period + m_period) % m_period;
					auto y = ((iy + dy) % m_period + m_period) % m_period;
					auto g = m_gradients[s_cast<size_t>(y) * m_period + x];
					return g.x * (f.x - dx) + g.y * (f.y - dy);
				};
				auto u = fade(f.x);
				auto v = fade(f.y);
				return Lerp(Lerp(ramp(0, 0), ramp(1, 0), u), Lerp(ramp(0, 1), ramp(1, 1), u), v);
			}
		};

		// Create the tileable cloud noise texture, with mips. Channels R and G are independent broad noise that sets the cloud masses.
		// Channels B and A are independent heaped noise, where each octave is folded into rounded lumps with creases between them.
		// Each channel is normalised to a mean of 0.5 and a spread of 0.17, so cover thresholds in the shader have a consistent meaning.
		Texture2DPtr CreateCloudNoise(ResourceFactory& factory)
		{
			// Channel recipes: lattice cells per tile for the first octave, octave count, amplitude gain per octave, and whether to fold into lumps.
			struct Recipe
			{
				int cells;
				int octaves;
				float gain;
				bool heaped;
			};
			constexpr int size = PR_SKY_CLOUD_NOISE_SIZE;
			Recipe const recipes[] = {
				{ .cells = 8, .octaves = 3, .gain = 0.45f, .heaped = false },
				{ .cells = 8, .octaves = 3, .gain = 0.45f, .heaped = false },
				{ .cells = 16, .octaves = 4, .gain = 0.5f, .heaped = true },
				{ .cells = 16, .octaves = 4, .gain = 0.5f, .heaped = true },
			};

			std::vector<uint32_t> texels(s_cast<size_t>(size) * size);
			std::vector<float> values(texels.size());
			for (int ch = 0; ch != 4; ++ch)
			{
				// Sum the octaves. Doubling the lattice cells per octave keeps every octave periodic over one tile.
				auto const& recipe = recipes[ch];
				std::fill(values.begin(), values.end(), 0.0f);
				auto amp = 1.0f;
				for (int o = 0; o != recipe.octaves; ++o)
				{
					auto cells = recipe.cells << o;
					PeriodicNoise noise(cells, s_cast<uint32_t>(ch * 16 + o + 1));
					auto scale = s_cast<float>(cells) / size;
					for (int y = 0; y != size; ++y)
					{
						for (int x = 0; x != size; ++x)
						{
							// Folding 1 - n^2 turns each octave into rounded bulges that meet in soft creases.
							auto n = noise(v2(x + 0.5f, y + 0.5f) * scale);
							if (recipe.heaped)
							{
								auto k = std::clamp(n / 0.7f, -1.0f, 1.0f);
								n = 1.0f - k * k;
							}
							values[s_cast<size_t>(y) * size + x] += amp * n;
						}
					}
					amp *= recipe.gain;
				}

				// Normalise to a known mean and spread, then pack as 8-bit unsigned normalised values.
				auto mean = 0.0;
				auto mean_sq = 0.0;
				for (auto v : values)
				{
					mean += v;
					mean_sq += s_cast<double>(v) * v;
				}
				mean /= values.size();
				auto spread = std::sqrt(std::max(mean_sq / values.size() - mean * mean, 1e-12));
				for (size_t i = 0; i != values.size(); ++i)
				{
					auto v = std::clamp(0.5 + 0.17 * (values[i] - mean) / spread, 0.0, 1.0);
					texels[i] |= s_cast<uint32_t>(std::lround(v * 255.0)) << (8 * ch);
				}
			}

			// A full mip chain lets distant cloud read pre-filtered noise instead of shimmering.
			auto image = ::pr::compute::Image(size, size, texels.data(), DXGI_FORMAT_R8G8B8A8_UNORM);
			return factory.CreateTexture2D(TextureDesc(AutoId, ResDesc::Tex2D(image, 0)).name("ProceduralSkyCloudNoise"));
		}
	}

	// Replaces the forward vertex/pixel stages while using its existing overlay constant-buffer slot.
	struct ProceduralSkyShader : Shader
	{
		sky::CBufProceduralSky m_cbuf;
		TextureCubePtr m_background;
		WeatherMapPtr m_weather;
		Texture2DPtr m_cloud_noise;
		::pr::compute::Descriptor m_null_cube;
		::pr::compute::Descriptor m_null_weather;

		// Use the renderer's build-time shader bytecode and default daylight parameters.
		explicit ProceduralSkyShader(Renderer& rdr)
			: Shader(rdr)
			, m_cbuf{
				.sun_colour = v4(1.0f, 0.95f, 0.85f, 1),
				.sun_intensity = 1.0f,
				.blend_weight = 1.0f,
				.exposure = v4(1, 1, 0, 0),
				.world_to_cube = m4x4::Identity(),
				.moon_direction = Normalise(v4(-0.5f, -0.3f, 0.5f, 0)),
				.moon_light_direction = Normalise(v4(0.5f, 0.3f, -0.5f, 0)),
				.sky_to_stars = m4x4::Identity(),
				.clouds = {
					.sun_direction = Normalise(v4(0.5f, 0.3f, 0.8f, 0)),
					.shadow_strength = 1.0f,
					.weather_area = v4(0, 0, 1, 1),
					.world_to_sky = m4x4::Identity(),
				},
			}
		{
			static_assert(sizeof(m_cbuf) == 624);
			m_code.VS = shader_code::procedural_sky_vs;
			m_code.PS = shader_code::procedural_sky_ps;

			// Bind valid null descriptors even when the atmosphere has no source cubemap or weather map.
			ResourceStore::Access store(rdr);
			auto cube_desc = D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_R8G8B8A8_UNORM,
				.ViewDimension = D3D12_SRV_DIMENSION_TEXTURECUBE,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.TextureCube = { .MostDetailedMip = 0, .MipLevels = 1, .ResourceMinLODClamp = 0 },
			};
			auto weather_desc = D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_R32_FLOAT,
				.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Texture2D = { .MostDetailedMip = 0, .MipLevels = 1, .PlaneSlice = 0, .ResourceMinLODClamp = 0 },
			};
			m_null_cube = store.Descriptors().Create(nullptr, cube_desc);
			m_null_weather = store.Descriptors().Create(nullptr, weather_desc);
		}

		// Return the owned null views to the store; the texture members release their sources independently.
		~ProceduralSkyShader() override
		{
			ResourceStore::Access store(rdr());
			store.Descriptors().Release(m_null_cube);
			store.Descriptors().Release(m_null_weather);
		}

		// Read the weather area now, so moving the area takes effect without re-binding the map.
		void UpdateWeatherArea()
		{
			// Without a map, the cover is uniform and the area is unused.
			m_cbuf.clouds.has_weather = m_weather ? 1.0f : 0.0f;
			m_cbuf.clouds.weather_area = m_weather
				? v4(m_weather->m_area_min.x, m_weather->m_area_min.y, 1.0f / (m_weather->m_area_max.x - m_weather->m_area_min.x), 1.0f / (m_weather->m_area_max.y - m_weather->m_area_min.y))
				: v4(0, 0, 1, 1);
		}

		// The cube, the weather map and the cloud noise, in the order of the sky's contiguous descriptor table.
		void Textures(::pr::compute::Descriptor (&textures)[3]) const
		{
			// Missing sources use null views, so the table is always complete.
			textures[0] = m_background ? m_background->m_srv : m_null_cube;
			textures[1] = m_weather ? m_weather->m_tex->m_srv : m_null_weather;
			textures[2] = m_cloud_noise->m_srv;
		}

		// Bind sky constants and the background without replacing the shared material or reflection descriptors.
		void SetupElement(ID3D12GraphicsCommandList* cmd_list, GpuUploadBuffer& upload, Scene const& scene, CameraTransforms const&, DrawListElement const* dle) override
		{
			if (dle == nullptr)
				return;

			UpdateWeatherArea();
			// A cube outlives a flash. Remove cloud light and viewer dazzle only from this draw, never from the live sky.
			auto const* constants = &m_cbuf;
			sky::CBufProceduralSky capture;
			if (AnySet(scene.m_inst_exclude, EInstFlag::EnvMapCaptureExclude))
			{
				// Keep the weather, animation clock and sunset glow identical to the live view.
				capture = m_cbuf;
				for (auto& flash : capture.lightning)
					flash = v4::Zero();

				// Fork glows are independent of the caller's cloud flashes.
				for (auto& glow : capture.fork_glow)
					glow = v4::Zero();

				// Exposure belongs to the viewer, not the environment.
				capture.exposure.x = 1.0f;
				constants = &capture;
			}

			// Upload just the constants for this view.
			auto gpu_address = upload.Add(*constants, D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT, true).VirtualAddress();
			cmd_list->SetGraphicsRootConstantBufferView(static_cast<UINT>(shaders::fwd::ERootParam::CBufScreenSpace), gpu_address);

			// The textures are a contiguous descriptor table. The renderer's baked cloud shadow map (see ICloudSky) ends the table, but the sky
			// shader does not read it, so the weather map fills that slot here.
			::pr::compute::Descriptor textures[3];
			Textures(textures);
			::pr::compute::Descriptor descriptors[] = { textures[0], textures[1], textures[2], textures[1] };
			auto table = scene.wnd().m_heap_view.Add(descriptors);
			cmd_list->SetGraphicsRootDescriptorTable(static_cast<UINT>(shaders::fwd::ERootParam::SkyTexture), table);
		}
	};

	// Build one persistent background triangle whose shader derives world directions from the camera.
	ProceduralSky::ProceduralSky(Renderer& rdr)
		: m_inst()
		, m_shader()
		, m_last_time()
		, m_frames()
		, m_frame_blend(1.0)
		, m_cloud_evolve()
		, m_low_cloud_drift()
		, m_strikes()
		, m_lightning_time()
		, m_factory(new ResourceFactory(rdr, EResourceFactoryLifetime::Retained))
	{
		// Strike slots are reserved so they never move. Scenes refer to their instances until the next frame.
		m_strikes.reserve(StrikesMax);

		// A full-screen triangle covers perspective and orthographic views without cube seams or clip-distance dependence.
		rdr12::ModelGenerator::Buffers<Vert> buf;
		buf.Reset(3, 0, 0, sizeof(uint16_t));
		static v4 const verts[] = {
			v4(-1, -1, 1, 1),
			v4(-1, +3, 1, 1),
			v4(+3, -1, 1, 1),
		};
		for (int i = 0; i != 3; ++i)
		{
			auto& v = buf.m_vcont[i];
			v.m_vert = verts[i];
			v.m_diff = Colour(1.0f, 1.0f, 1.0f, 1.0f);
			v.m_norm = v4::Zero();
			v.m_tex0 = v2::Zero();
			v.m_idx0 = iv2::Zero();
			buf.m_icont.push_back(s_cast<uint16_t>(i));
		}
		buf.m_bbox = BBox(v4::Origin(), v4(1, 1, 1, 0));

		// The material retains the shader, so its pointer remains valid for the lifetime of the model.
		auto shdr = Shader::Create<ProceduralSkyShader>(rdr);
		m_shader = shdr.get();

		buf.m_ncont.push_back(
			NuggetDesc(ETopo::TriList, EGeom::Vert | EGeom::Colr)
				.flags(ENuggetFlag::ShadowCastExclude)
				.pso<EPipeState::CullMode>(D3D12_CULL_MODE_NONE)
				.pso<EPipeState::DepthWriteMask>(D3D12_DEPTH_WRITE_MASK_ZERO)
				.pso<EPipeState::DepthFunc>(D3D12_COMPARISON_FUNC_GREATER_EQUAL)
				.mat([&](MaterialSimple& m) {
					m.use_shader_overlay(ERenderStep::RenderForward, shdr);
				})
			);

		// Upload geometry and the cloud noise once; subsequent frames change only sky constants and the optional source binding.
		auto colour = Colour32White;
		auto opts = ModelGenerator::CreateOptions().colours({ &colour, 1 });
		ResourceFactory factory(rdr);
		ModelGenerator::Cache cache{buf};
		m_inst.m_model = ModelGenerator::Create<Vert>(factory, cache, &opts);
		m_inst.m_i2w = m4x4::Identity();
		m_inst.m_sko.Group(ESortGroup::Skybox);
		shdr->m_cloud_noise = CreateCloudNoise(factory);
		factory.FlushToGpu(EGpuFlush::Block);
	}

	// Release the strikes' resources before the factory that created them.
	ProceduralSky::~ProceduralSky()
	{
		m_strikes.clear();
		m_factory.reset();
	}

	// True when 'matrix' is a finite pure rotation of directions, with no scale or translation.
	static bool IsDirectionRotation(m4x4 const& matrix)
	{
		// Reject any non-finite component before testing orthonormality.
		for (auto column : {matrix.x, matrix.y, matrix.z, matrix.pos})
		{
			for (auto value : {column.x, column.y, column.z, column.w})
			{
				if (!std::isfinite(value))
					return false;
			}
		}
		return IsOrthonormal(matrix.rot, 0.0001f) && matrix.x.w == 0 && matrix.y.w == 0 && matrix.z.w == 0 &&
			matrix.pos.x == 0 && matrix.pos.y == 0 && matrix.pos.z == 0 && matrix.pos.w == 1;
	}

	// Reject invalid values before modifying the live shader so failed updates leave the previous sky intact.
	void ProceduralSky::Update(ProceduralSkySettings const& settings)
	{
		auto sun_direction = settings.m_sun_direction;
		auto sun_colour = settings.m_sun_colour;
		sun_direction.w = 0;
		auto length_sq = LengthSq(sun_direction);
		if (!std::isfinite(length_sq) || length_sq <= 0 ||
			!std::isfinite(sun_colour.x) || !std::isfinite(sun_colour.y) || !std::isfinite(sun_colour.z) ||
			sun_colour.x < 0 || sun_colour.y < 0 || sun_colour.z < 0 ||
			!std::isfinite(settings.m_sun_intensity) || settings.m_sun_intensity < 0)
			throw std::invalid_argument("Procedural sky requires a finite nonzero sun direction and finite nonnegative colour/intensity");
		if (!(settings.m_cloud_cover >= 0 && settings.m_cloud_cover <= 1) ||
			!(settings.m_wind_speed >= 0) || !std::isfinite(settings.m_wind_speed) ||
			!std::isfinite(settings.m_wind_direction) || !std::isfinite(settings.m_time) ||
			!(settings.m_cloud_shadow_strength >= 0 && settings.m_cloud_shadow_strength <= 1))
			throw std::invalid_argument("Procedural sky requires cloud cover and cloud shadow strength in [0,1], a finite nonnegative wind speed, and a finite wind direction and time");
		static_assert(ProceduralSkySettings::LightningMax == PR_SKY_LIGHTNING_MAX);
		for (auto const& flash : settings.m_lightning)
		{
			// Unused flashes have zero brightness. A visible flash needs a finite position and a positive radius.
			if (!std::isfinite(flash.w) || flash.w < 0 || (flash.w > 0 && (!std::isfinite(flash.x) || !std::isfinite(flash.y) || !std::isfinite(flash.z) || flash.z <= 0)))
				throw std::invalid_argument("Procedural sky lightning requires a finite nonnegative brightness, and a finite position and positive radius when visible");
		}

		// The moon's directions only matter while it is shown, so a hidden moon may leave them unset.
		auto moon_direction = settings.m_moon_direction;
		auto moon_light_direction = settings.m_moon_light_direction;
		moon_direction.w = 0;
		moon_light_direction.w = 0;
		if (!std::isfinite(settings.m_moon_intensity) || settings.m_moon_intensity < 0)
			throw std::invalid_argument("Procedural sky requires a finite nonnegative moon intensity");
		if (settings.m_moon_intensity > 0)
		{
			auto moon_sq = LengthSq(moon_direction);
			auto light_sq = LengthSq(moon_light_direction);
			if (!std::isfinite(moon_sq) || moon_sq <= 0 || !std::isfinite(light_sq) || light_sq <= 0)
				throw std::invalid_argument("Procedural sky requires finite nonzero moon and moon light directions when the moon is shown");
		}
		if (!IsDirectionRotation(settings.m_sky_to_stars))
			throw std::invalid_argument("Procedural sky requires the sky-to-stars transform to be a finite rotation");
		if (!std::isfinite(settings.m_exposure) || settings.m_exposure < 0 || !std::isfinite(settings.m_lightning_time))
			throw std::invalid_argument("Procedural sky requires a finite nonnegative exposure and a finite lightning time");
		if (!std::isfinite(settings.m_sunset_glow) || settings.m_sunset_glow < 0)
			throw std::invalid_argument("Procedural sky requires a finite nonnegative sunset glow");

		// Align the wind frames with the wind. The first update aligns frame 1 immediately. Later, once any cross-fade has finished, a wind that
		// has turned too far from frame 1 starts a cross-fade to a new frame. The new frame keeps the old frame's offsets, which is harmless
		// because its noise is read along different axes, and it starts with no weight.
		auto wind_direction = std::fmod(s_cast<double>(settings.m_wind_direction), constants<double>::tau);
		auto dt = m_last_time ? std::max(settings.m_time - *m_last_time, 0.0) : 0.0;
		if (!m_last_time)
		{
			m_frames[1].m_angle = wind_direction;
			m_frame_blend = 1.0;
		}
		m_last_time = settings.m_time;
		m_frame_blend = std::min(m_frame_blend + dt / WindFrameFade, 1.0);
		if (m_frame_blend >= 1.0 && std::abs(std::remainder(wind_direction - m_frames[1].m_angle, constants<double>::tau)) > WindFrameTurn)
		{
			m_frames[0] = m_frames[1];
			m_frames[1].m_angle = wind_direction;
			m_frame_blend = 0.0;
		}

		// Move the clouds by the wind over the elapsed time. The first update, and time going backwards, do not move them.
		auto wind = settings.m_wind_speed * s_cast<float>(dt) * v2(s_cast<float>(std::cos(wind_direction)), s_cast<float>(std::sin(wind_direction)));
		v4 const layers[] = { v4(PR_SKY_CLOUD_LAYER0), v4(PR_SKY_CLOUD_LAYER1), v4(PR_SKY_CLOUD_LAYER2) };
		m_low_cloud_drift[0] += s_cast<double>(wind.x * layers[0].w);
		m_low_cloud_drift[1] += s_cast<double>(wind.y * layers[0].w);
		for (int i = 0; i != 3; ++i)
		{
			auto const& layer = layers[i];
			for (auto& frame : m_frames)
			{
				// Both frames move with the wind, along and across their axes, so the clouds never jump while the frames cross-fade.
				// Offsets are wrapped at the noise period, so they stay precise over long run times.
				auto axis = v2(s_cast<float>(std::cos(frame.m_angle)), s_cast<float>(std::sin(frame.m_angle)));
				auto move = layer.w * v2(Dot(wind, axis) / layer.y, Dot(wind, v2(-axis.y, axis.x)) / layer.z);
				auto period = s_cast<double>(PR_SKY_CLOUD_PERIOD);
				auto& offset = frame.m_offset[i];
				offset.x = s_cast<float>(std::fmod(s_cast<double>(offset.x) + move.x, period));
				offset.y = s_cast<float>(std::fmod(s_cast<double>(offset.y) + move.y, period));
			}

			// Shapes change slowly in still air, and faster in wind: a quarter of an evolution unit per tile travelled.
			auto evolve_rate = PR_SKY_CLOUD_EVOLVE_RATE + 0.25 * settings.m_wind_speed * layer.w / std::min(layer.y, layer.z);
			m_cloud_evolve[i] = s_cast<float>(std::fmod(m_cloud_evolve[i] + evolve_rate * dt, s_cast<double>(PR_SKY_CLOUD_EVOLVE_PERIOD)));
		}

		auto& clouds = m_shader->m_cbuf.clouds;
		clouds.sun_direction = Normalise(sun_direction);
		clouds.cover = settings.m_cloud_cover;
		clouds.frame_blend = s_cast<float>(m_frame_blend);
		clouds.shadow_strength = settings.m_cloud_shadow_strength;
		clouds.frame_axes = v4(
			s_cast<float>(std::cos(m_frames[0].m_angle)), s_cast<float>(std::sin(m_frames[0].m_angle)),
			s_cast<float>(std::cos(m_frames[1].m_angle)), s_cast<float>(std::sin(m_frames[1].m_angle)));
		for (int i = 0; i != 3; ++i)
			clouds.offsets[i] = v4(m_frames[0].m_offset[i], m_frames[1].m_offset[i]);

		clouds.hidden_layers = settings.m_hidden_cloud_layers;
		clouds.wind_speed = settings.m_wind_speed;
		clouds.evolve = v4(m_cloud_evolve[0], m_cloud_evolve[1], m_cloud_evolve[2], 0);
		m_shader->m_cbuf.sun_colour = sun_colour;
		m_shader->m_cbuf.sun_intensity = settings.m_sun_intensity;
		m_shader->m_cbuf.time = s_cast<float>(std::fmod(settings.m_time, s_cast<double>(PR_SKY_TIME_PERIOD)));
		for (int i = 0; i != PR_SKY_LIGHTNING_MAX; ++i)
			m_shader->m_cbuf.lightning[i] = settings.m_lightning[i].w > 0 ? settings.m_lightning[i] : v4::Zero();

		// A hidden moon keeps its previous directions, which the shader does not read.
		m_shader->m_cbuf.moon_intensity = settings.m_moon_intensity;
		if (settings.m_moon_intensity > 0)
		{
			m_shader->m_cbuf.moon_direction = Normalise(moon_direction);
			m_shader->m_cbuf.moon_light_direction = Normalise(moon_light_direction);
		}
		m_shader->m_cbuf.sky_to_stars = settings.m_sky_to_stars;
		m_shader->m_cbuf.exposure = v4(settings.m_exposure, settings.m_sunset_glow, 0, 0);

		// Each strike lights the cloud where the bolt starts and where it leaves the cloud base. Strikes that have ended add no glow.
		static_assert(StrikesMax * 2 == PR_SKY_FORK_GLOW_MAX);
		m_lightning_time = settings.m_lightning_time;
		for (int i = 0; i != PR_SKY_FORK_GLOW_MAX; ++i)
			m_shader->m_cbuf.fork_glow[i] = v4::Zero();

		for (int i = 0; i != isize(m_strikes); ++i)
		{
			// The glow follows the bolt's brightness, so it flickers with the return strokes.
			auto& strike = m_strikes[i];
			auto light = strike.Show(s_cast<float>(m_lightning_time - strike.m_start_time));
			auto const& bolt = strike.m_bolt;
			m_shader->m_cbuf.fork_glow[2 * i + 0] = v4(bolt.m_origin.x, bolt.m_origin.y, ForkGlowRadius, 0.8f * light.m_glow);
			m_shader->m_cbuf.fork_glow[2 * i + 1] = v4(bolt.m_exit.x, bolt.m_exit.y, ForkGlowRadius, 0.8f * light.m_glow);
		}
	}

	// Grow the bolt below the cloud base at the strike point, and use a free slot, or the slot of the strike that ends first.
	void ProceduralSky::Strike(v4 const& ground, uint32_t seed)
	{
		// The cloud base is lowered over storms in the same way as the shader lowers it (see CloudLowerScale).
		auto const& clouds = m_shader->m_cbuf.clouds;
		auto cover = m_shader->m_weather ? m_shader->m_weather->CoverAt(v2(ground.x, ground.y), clouds.cover) : clouds.cover;
		auto cloud_base = v4(PR_SKY_CLOUD_LAYER0).x * Lerp(1.0f, PR_SKY_CLOUD_LOWER_SCALE, SmoothStep(PR_SKY_CLOUD_LOWER_START, 1.0f, cover));
		if (!IsFinite(ground.w1()) || !(ground.z < cloud_base))
			throw std::invalid_argument("A lightning strike requires a finite ground point below the cloud base");

		// A new strike replaces a strike that has ended, or the one that will end soonest.
		LightningStrike strike(*m_factory, LightningBolt(ground, cloud_base, seed), m_lightning_time);
		m_factory->FlushToGpu(EGpuFlush::Async);
		if (isize(m_strikes) != StrikesMax)
		{
			m_strikes.push_back(std::move(strike));
			return;
		}
		auto end_time = [](LightningStrike const& s)
		{
			return s.m_start_time + s.m_bolt.m_duration;
		};
		auto slot = std::min_element(m_strikes.begin(), m_strikes.end(), [&](auto const& a, auto const& b) { return end_time(a) < end_time(b); });
		*slot = std::move(strike);
	}

	// The strongest dazzle of any strike at the given time, weakened for strikes outside the camera's view.
	float ProceduralSky::Dazzle(double lightning_time, Camera const& camera, float away_scale) const
	{
		// The away scale blends between full and reduced dazzle, so it must be a fraction.
		if (!(away_scale >= 0 && away_scale <= 1))
			throw std::invalid_argument("The dazzle away scale must be in [0,1]");

		// Bolt nodes are in the sky frame. Rotate them into the scene, as AddStrikesToScene does, then into camera space.
		auto sky_to_world = Transpose3x3(m_shader->m_cbuf.clouds.world_to_sky);
		sky_to_world.pos = v4::Origin();
		auto sky_to_camera = camera.WorldToCamera() * sky_to_world;
		auto tan_x = s_cast<float>(std::tan(camera.FovX() / 2));
		auto tan_y = s_cast<float>(std::tan(camera.FovY() / 2));

		auto dazzle = 0.0f;
		for (auto const& strike : m_strikes)
		{
			// A strike that cannot beat the current dazzle, even in full view, needs no view test.
			auto strike_dazzle = strike.m_bolt.LightAt(s_cast<float>(lightning_time - strike.m_start_time)).m_dazzle;
			if (strike_dazzle <= dazzle)
				continue;

			// The bolt is as visible as its node nearest to the view. Any node inside the view gives full dazzle.
			auto outside = constants<float>::tau;
			for (auto const& node : strike.m_bolt.m_nodes)
			{
				outside = std::min(outside, AngleOutsideView(sky_to_camera * node.m_pos, tan_x, tan_y));
				if (outside <= 0)
					break;
			}

			// Fade smoothly from full dazzle at the edge of the view to the away scale.
			auto view = Lerp(1.0f, away_scale, SmoothStep(0.0f, DazzleViewFade, outside));
			dazzle = std::max(dazzle, strike_dazzle * view);
		}
		return dazzle;
	}

	// The ground point and stroke flash of each strike that is lighting the ground.
	std::vector<LightningGroundLight> ProceduralSky::GroundLights(double lightning_time) const
	{
		// Ground points are in the sky frame. Rotate them into the scene, as AddStrikesToScene does.
		auto sky_to_world = Transpose3x3(m_shader->m_cbuf.clouds.world_to_sky);
		sky_to_world.pos = v4::Origin();

		std::vector<LightningGroundLight> lights;
		for (auto const& strike : m_strikes)
		{
			// Only strikes whose return strokes are flashing light the ground.
			auto flash = strike.m_bolt.LightAt(s_cast<float>(lightning_time - strike.m_start_time)).m_flash;
			if (!(flash > 0))
				continue;

			lights.push_back(LightningGroundLight{ .m_position = sky_to_world * strike.m_bolt.m_ground, .m_brightness = flash });
		}
		return lights;
	}

	// Retain the weather map; the shader reads its area and texture each frame.
	void ProceduralSky::Weather(WeatherMapPtr weather)
	{
		if (weather && weather->m_rdr != &m_shader->rdr())
			throw std::invalid_argument("The weather map must belong to the same renderer as the sky");

		m_shader->m_weather = std::move(weather);
	}

	// The shader handles the far plane, while the instance remains at the camera for scene bookkeeping.
	void ProceduralSky::AddToScene(Scene& scene)
	{
		if (!m_inst.m_model)
			return;

		// Keep the model independent of the application's world scale and draw distance.
		m_inst.m_i2w = m4x4::Identity();
		m_inst.m_i2w.pos = scene.m_cam.CameraToWorld().pos;
		scene.AddInstance(m_inst);
		scene.CloudSky(this);
		AddStrikesToScene(scene);
	}

	// Strikes are positioned in the sky frame, so their instances rotate the sky frame into the scene.
	void ProceduralSky::AddStrikesToScene(Scene& scene)
	{
		// The sky owns these instances, so the capture's top-level skybox filter cannot exclude them.
		if (AnySet(scene.m_inst_exclude, EInstFlag::EnvMapCaptureExclude))
			return;

		// Only strikes that are visible at the last update are drawn.
		auto sky_to_world = Transpose3x3(m_shader->m_cbuf.clouds.world_to_sky);
		sky_to_world.pos = v4::Origin();
		for (auto& strike : m_strikes)
		{
			auto age = m_lightning_time - strike.m_start_time;
			if (!(age >= 0 && age < strike.m_bolt.m_duration))
				continue;

			strike.m_inst.m_i2w = sky_to_world;
			scene.AddInstance(strike.m_inst);
		}
	}

	// The shadows weaken with the atmosphere's share of the background, so a cubemap-only background casts none.
	bool ProceduralSky::CloudShadows(shaders::CloudConstants& clouds, Descriptor (&textures)[3]) const
	{
		// Copy the constants with the current weather area.
		m_shader->UpdateWeatherArea();
		clouds = m_shader->m_cbuf.clouds;
		clouds.shadow_strength *= m_shader->m_cbuf.blend_weight;
		m_shader->Textures(textures);
		return clouds.shadow_strength > 0;
	}

	// The total low cloud movement, for views that follow the cloud between frames.
	std::array<double, 2> ProceduralSky::LowCloudDrift() const
	{
		return { m_low_cloud_drift[0], m_low_cloud_drift[1] };
	}

	// Validate first so a rejected update cannot partly replace the source or its direction mapping.
	void ProceduralSky::Blend(TextureCubePtr background, float weight, m4x4 const& world_to_sky, m4x4 const& world_to_background)
	{
		if (!std::isfinite(weight) || weight < 0 || weight > 1 || (!background && weight != 1))
			throw std::invalid_argument("Sky blend weight must be in [0,1], or 1 when no cubemap is supplied");

		// Only direction rotations are accepted; translation and scale belong to the caller's scene geometry.
		// A cube map orientation may also be a mirror (see TextureCube::m_cube2w), so its handedness is normalised before the rotation check
		auto valid_cube_orientation = [&](m4x4 const& matrix)
		{
			auto rotation = matrix;
			if (Triple(rotation.x, rotation.y, rotation.z) < 0)
				rotation.z = -rotation.z;

			return IsDirectionRotation(rotation);
		};
		if (!IsDirectionRotation(world_to_sky) || !IsDirectionRotation(world_to_background) ||
			(background && (!valid_cube_orientation(background->m_cube2w) || &background->rdr() != &m_shader->rdr())))
			throw std::invalid_argument("Sky direction transforms must be finite rotations, the cubemap orientation must be orthonormal, and the cubemap must belong to this renderer");

		// Retain the native texture independently of the caller's wrapper; update only constants during a fade.
		m_shader->m_cbuf.blend_weight = weight;
		m_shader->m_cbuf.clouds.world_to_sky = world_to_sky;
		m_shader->m_cbuf.world_to_cube = background ? Transpose3x3(background->m_cube2w) * world_to_background : m4x4::Identity();
		m_shader->m_background = std::move(background);
	}
}
