#include "forward.h"
#include "render_test_support.h"

// Fixture bytecode calls the production atlas sampler with synthetic depth maps.
namespace render_tests::compiled
{
	#include "shadow_transition.h"
}

namespace render_tests
{
	// Sample deliberately disagreeing depth maps to measure cascade-border continuity independently of scene geometry and shadow bias.
	void ShadowTransitionTests()
	{
		// A fine black view and a coarser white view make any hard selection boundary a full visibility jump.
		Fixture fixture(1);
		auto* device = fixture.m_device.Get();
		constexpr UINT width = 512, height = 256, sample_count = 257, case_count = 27, edge_count = 8;
		constexpr UINT result_count = sample_count * case_count * edge_count;
		auto buffer = [device](UINT64 bytes, D3D12_HEAP_TYPE type, D3D12_RESOURCE_STATES state, D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE)
		{
			// Each buffer owns its storage through completion of the bounded command list.
			auto heap = D3D12_HEAP_PROPERTIES{.Type = type};
			auto desc = D3D12_RESOURCE_DESC{.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER, .Width = bytes, .Height = 1, .DepthOrArraySize = 1, .MipLevels = 1, .SampleDesc = {1, 0}, .Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR, .Flags = flags};
			ComPtr<ID3D12Resource> resource;
			Check(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, state, nullptr, IID_PPV_ARGS(&resource)));
			return resource;
		};
		auto upload = [&](void const* data, size_t bytes)
		{
			// Upload heaps keep immutable fixture inputs available without a second copy command.
			auto resource = buffer(bytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
			void* mapped = nullptr;
			Check(resource->Map(0, nullptr, &mapped));
			std::memcpy(mapped, data, bytes);
			resource->Unmap(0, nullptr);
			return resource;
		};

		// Duplicate only the public shader ABI here; the production ShadowVisibility implementation runs unchanged on the GPU.
		struct View
		{
			pr::m4x4 m_w2s;
			pr::v4 m_ws_origin;
			pr::v4 m_rect;
			pr::v4 m_bias;
		};
		static_assert(sizeof(View) == 112);
		auto views = std::array<View, case_count * 3>{};
		for (UINT c = 0; c != case_count; ++c)
		{
			// The second view has half the resolution and twice the world coverage; a third view exercises overlapping blend bands.
			// A zero origin makes each 'm_w2s' an ordinary world to clip transform.
			auto filter = c < 9 ? 5.0f : 7.0f;
			auto fine = View{pr::m4x4::Identity(), {}, {0.5f, 1, 0, 0}, {0, filter, 0, 0}};
			auto coarse = View{pr::m4x4{{0.5f, 0, 0, 0}, {0, 0.5f, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}, {}, {0.25f, 0.5f, 0.5f, 0}, {0, filter, 0, 0}};
			views[3 * c] = fine;
			views[3 * c + 1] = coarse;
			views[3 * c + 2] = coarse;
			views[3 * c + 1].m_w2s.pos.x = c % 9 == 2 ? 100.0f : 0.0f;
			views[3 * c].m_bias.z = c % 9 == 3 ? 10.0f : 0.0f;
			views[3 * c].m_bias.w = c % 9 == 3 ? 20.0f : 0.0f;
			if (c % 9 == 4)
			{
				// The medium view overlaps the fine blend band but is black, so the final broad white view must also contribute.
				views[3 * c + 1].m_w2s.x.x = 0.95f;
				views[3 * c + 1].m_w2s.y.y = 0.95f;
				views[3 * c + 1].m_rect = pr::v4{0.25f, 0.5f, 0.75f, 0};
			}
			if (c % 9 == 8)
			{
				// A non-nested coarse view enters inside the fine blend band; its appearance must not create another seam.
				views[3 * c + 1].m_w2s.pos.x = -1.42f;
				views[3 * c + 1].m_bias.y = 1;
			}
		}
		auto view_buffer = upload(views.data(), sizeof(views));
		auto pixels = std::vector<float>(width * height, 0.0f);
		for (UINT y = 0; y != 128; ++y)
		{
			// White occupies only the coarse view; adjacent atlas regions stay black to expose cross-region filtering.
			for (UINT x = 256; x != 384; ++x)
				pixels[y * width + x] = 1;
		}
		auto texture_upload = upload(pixels.data(), pixels.size() * sizeof(float));
		auto heap = D3D12_HEAP_PROPERTIES{.Type = D3D12_HEAP_TYPE_DEFAULT};
		auto texture_desc = D3D12_RESOURCE_DESC{.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D, .Width = width, .Height = height, .DepthOrArraySize = 1, .MipLevels = 1, .Format = DXGI_FORMAT_R32_FLOAT, .SampleDesc = {1, 0}};
		ComPtr<ID3D12Resource> atlas;
		Check(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &texture_desc, D3D12_RESOURCE_STATE_COPY_DEST, nullptr, IID_PPV_ARGS(&atlas)));
		auto output = buffer(result_count * sizeof(float), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
		auto readback = buffer(result_count * sizeof(float), D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);

		// Bind the atlas as a texture table and the structured inputs/output as root descriptors, matching their HLSL resource types.
		auto range = D3D12_DESCRIPTOR_RANGE{D3D12_DESCRIPTOR_RANGE_TYPE_SRV, 1, 0, 0, 0};
		auto parameters = std::array<D3D12_ROOT_PARAMETER, 3>{};
		parameters[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
		parameters[0].DescriptorTable = {1, &range};
		parameters[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
		parameters[1].Descriptor = {1, 0};
		parameters[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
		parameters[2].Descriptor = {0, 0};
		auto sampler = D3D12_STATIC_SAMPLER_DESC{.Filter = D3D12_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT, .AddressU = D3D12_TEXTURE_ADDRESS_MODE_CLAMP, .AddressV = D3D12_TEXTURE_ADDRESS_MODE_CLAMP, .AddressW = D3D12_TEXTURE_ADDRESS_MODE_CLAMP, .ComparisonFunc = D3D12_COMPARISON_FUNC_LESS_EQUAL, .MaxLOD = D3D12_FLOAT32_MAX};
		auto signature_desc = D3D12_ROOT_SIGNATURE_DESC{static_cast<UINT>(parameters.size()), parameters.data(), 1, &sampler};
		ComPtr<ID3DBlob> signature_bytes, errors;
		Check(D3D12SerializeRootSignature(&signature_desc, D3D_ROOT_SIGNATURE_VERSION_1, &signature_bytes, &errors));
		ComPtr<ID3D12RootSignature> signature;
		Check(device->CreateRootSignature(0, signature_bytes->GetBufferPointer(), signature_bytes->GetBufferSize(), IID_PPV_ARGS(&signature)));
		auto pipeline_desc = D3D12_COMPUTE_PIPELINE_STATE_DESC{.pRootSignature = signature.Get(), .CS = {compiled::shadow_transition, sizeof(compiled::shadow_transition)}};
		ComPtr<ID3D12PipelineState> pipeline;
		Check(device->CreateComputePipelineState(&pipeline_desc, IID_PPV_ARGS(&pipeline)));
		auto descriptor_desc = D3D12_DESCRIPTOR_HEAP_DESC{D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV, 1, D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE};
		ComPtr<ID3D12DescriptorHeap> descriptors;
		Check(device->CreateDescriptorHeap(&descriptor_desc, IID_PPV_ARGS(&descriptors)));
		auto srv = D3D12_SHADER_RESOURCE_VIEW_DESC{.Format = DXGI_FORMAT_R32_FLOAT, .ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D, .Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING};
		srv.Texture2D.MipLevels = 1;
		device->CreateShaderResourceView(atlas.Get(), &srv, descriptors->GetCPUDescriptorHandleForHeapStart());

		// Execute and read back a bounded dispatch on a fixture-owned queue without touching a running application's device.
		auto queue_desc = D3D12_COMMAND_QUEUE_DESC{};
		ComPtr<ID3D12CommandQueue> queue;
		ComPtr<ID3D12CommandAllocator> allocator;
		ComPtr<ID3D12GraphicsCommandList> list;
		Check(device->CreateCommandQueue(&queue_desc, IID_PPV_ARGS(&queue)));
		Check(device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&allocator)));
		Check(device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, allocator.Get(), pipeline.Get(), IID_PPV_ARGS(&list)));
		auto source = D3D12_TEXTURE_COPY_LOCATION{.pResource = texture_upload.Get(), .Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT};
		source.PlacedFootprint.Footprint = {DXGI_FORMAT_R32_FLOAT, width, height, 1, width * sizeof(float)};
		auto destination = D3D12_TEXTURE_COPY_LOCATION{.pResource = atlas.Get(), .Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX};
		list->CopyTextureRegion(&destination, 0, 0, 0, &source, nullptr);
		auto barrier = D3D12_RESOURCE_BARRIER{.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION};
		barrier.Transition = {atlas.Get(), D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE};
		list->ResourceBarrier(1, &barrier);
		ID3D12DescriptorHeap* heaps[] = {descriptors.Get()};
		list->SetDescriptorHeaps(1, heaps);
		list->SetComputeRootSignature(signature.Get());
		list->SetComputeRootDescriptorTable(0, descriptors->GetGPUDescriptorHandleForHeapStart());
		list->SetComputeRootShaderResourceView(1, view_buffer->GetGPUVirtualAddress());
		list->SetComputeRootUnorderedAccessView(2, output->GetGPUVirtualAddress());
		list->Dispatch((sample_count + 63) / 64, case_count, edge_count);
		barrier.Transition = {output.Get(), D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_STATE_COPY_SOURCE};
		list->ResourceBarrier(1, &barrier);
		list->CopyBufferRegion(readback.Get(), 0, output.Get(), 0, result_count * sizeof(float));
		Check(list->Close());
		ID3D12CommandList* lists[] = {list.Get()};
		queue->ExecuteCommandLists(1, lists);
		ComPtr<ID3D12Fence> fence;
		Check(device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&fence)));
		Check(queue->Signal(fence.Get(), 1));
		auto event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
		Require(event != nullptr, "Shadow transition fence event creation failed");
		auto completion = fence->SetEventOnCompletion(1, event);
		auto wait = SUCCEEDED(completion) ? WaitForSingleObject(event, 10000) : WAIT_FAILED;
		CloseHandle(event);
		Check(completion);
		Require(wait == WAIT_OBJECT_0, "Shadow transition readback timed out");

		// Assert the full transition profile, not merely a blended pixel, and retain constant single-view/fallback behavior.
		void* mapped = nullptr;
		Check(readback->Map(0, nullptr, &mapped));
		auto results = std::vector<float>(result_count);
		std::memcpy(results.data(), mapped, result_count * sizeof(float));
		readback->Unmap(0, nullptr);
		for (UINT c = 0; c != case_count; ++c)
		{
			// Check 5/7-texel filters and the single-sample shader limit on all four sides and corners.
			auto mode = c % 9;
			for (UINT edge = 0; edge != edge_count; ++edge)
			{
				// Smooth cases must contain a broad monotonic ramp, with no hard jump at the exact filter-safe border.
				auto const* row = results.data() + (c * edge_count + edge) * sample_count;
				if (mode == 0 || mode == 3 || mode == 4 || mode == 8)
				{
					// Distance fading affects the final visibility once, after the cascade contributions are combined.
					auto floor = mode == 3 ? 0.5f : 0.0f;
					Require(std::abs(row[0] - floor) < 1e-4f && std::abs(row[256] - 1) < 1e-4f, "Cascade transition endpoints changed");
					auto blended = 0;
					for (UINT i = 1; i != sample_count; ++i)
					{
						// A hard selection gives a unit jump and no intermediate values, even if its location moves.
						Require(std::isfinite(row[i]) && row[i] >= row[i - 1] - 1e-4f && row[i] - row[i - 1] < (mode == 8 ? 0.08f : 0.04f), "Cascade border is discontinuous");
						blended += row[i] > floor + 0.05f && row[i] < 0.95f;
					}
					Require(blended > 25, "Cascade transition is too narrow to hide the map border");
				}
				else
				{
					// An absent coarse map keeps the fine shadow, while receivers outside every map remain lit.
					for (UINT i = 0; i != sample_count; ++i)
					{
						// The fully outside tail of a single/fallback view is lit; covered samples must not fade to white.
						auto x = 0.6f + 0.45f * i / 256.0f;
						auto expected = mode == 7 || x > 1 ? 1.0f : 0.0f;
						Require(std::abs(row[i] - expected) < 1e-4f, "Single-view or missing-coverage shadow behavior changed");
					}
				}
			}
		}
		fixture.CheckDebugLayer();
		std::cout << "PASS 55,512 GPU shadow samples: borders, corners, unequal resolutions, overlapping bands, non-nested coverage, distance fade, and point/spot isolation\n";
	}

	// Average linear red over an image rectangle
	float RegionRed(std::vector<unsigned char> const& image, int x0, int x1, int y0, int y1)
	{
		// Red is enough because the test lights and surfaces are grey
		auto sum = 0.0f;
		for (auto y = y0; y != y1; ++y)
		{
			for (auto x = x0; x != x1; ++x)
				sum += Linear(image[4 * (y * ImageSize + x)]);
		}
		return sum / ((x1 - x0) * (y1 - y0));
	}

	// Verify shadow atlas rendering for point and spot lights, batching across viewport arrays, and the shadow settings API
	void ShadowTests(int samples)
	{
		// A receiver behind a narrow caster, lit from the side so the shadow falls on the visible part of the receiver.
		// The caster covers world x in [-10,10] at depth 40. A light at (30,0,-20) projects it onto the receiver at depth 60 over x in [-50,-10].
		Fixture fixture(samples);
		auto receiver = fixture.Quad(60, 0xFFFFFFFF, 45, nullptr, 0, 0xFFFFFFFF, false, true);
		auto caster = fixture.Quad(40, 0xFFFFFFFF, 10, nullptr, 0, 0xFFFFFFFF, false, true);
		(void)receiver;

		// Image regions (pixels) inside the expected shadow and on the lit receiver outside it
		auto shadow_region = [](std::vector<unsigned char> const& image) { return RegionRed(image, 15, 35, 40, 88); };
		auto lit_region = [](std::vector<unsigned char> const& image) { return RegionRed(image, 90, 110, 40, 88); };

		// Replace the default directional light with a single point light that casts shadows
		auto main_light = View3D_LightGet(fixture.m_window, 0);
		main_light.m_on = FALSE;
		View3D_LightSet(fixture.m_window, 0, main_light);
		View3D_AmbientSet(fixture.m_window, 0xFF000000);
		auto light = api::Light{};
		light.m_type = api::ELight::Point;
		light.m_position = api::Vec4{30, 0, -20, 1};
		light.m_direction = api::Vec4{0, 0, -1, 0};
		light.m_diffuse = 0xFFFFFFFF;
		light.m_specular = 0xFF000000;
		light.m_specular_power = 1;
		light.m_intensity = 1;
		light.m_range = 500;
		light.m_falloff = 0;
		light.m_inner_angle = 0.5f;
		light.m_outer_angle = 1.2f;
		light.m_cast_shadow = 1.0f;
		light.m_cam_relative = FALSE;
		light.m_on = TRUE;
		auto point_index = View3D_LightAdd(fixture.m_window, light);
		fixture.CheckErrors();

		// Settings round trip with the documented defaults
		auto settings = View3D_ShadowSettingsGet(fixture.m_window);
		Require(settings.m_atlas_size == 4096 && settings.m_max_shadow_lights == 4, "Unexpected default shadow settings");

		// Compare the image with and without the caster in the shadow pass
		auto shadow_difference = [&](char const* message)
		{
			// The caster must darken its shadow region without changing the lit region
			auto with_shadow = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, TRUE, nullptr);
			auto without_shadow = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, FALSE, nullptr);
			fixture.CheckErrors();
			Require(shadow_region(with_shadow) < 0.5f * shadow_region(without_shadow), message);
			Require(std::abs(lit_region(with_shadow) - lit_region(without_shadow)) < 0.02f, "Shadow darkened a region the caster cannot shade");
			return ImageDifference(with_shadow, without_shadow);
		};

		// Point lights render six cube face views
		shadow_difference("Point light cube shadow missing");

		// A shadow model replaces only the caster's shadow geometry. A strip at x in [20,21] casts its shadow at x in [10,12], outside the tested region,
		// and clearing the shadow model restores the caster's own shadow. The caster leaves the scene while its shadow model changes and is then re-added.
		{
			auto set_shadow_model = [&](api::Object source)
			{
				// Change the shadow model only while the caster is out of the scene
				View3D_WindowRemoveObject(fixture.m_window, caster);
				View3D_ObjectShadowModelSet(caster, source, nullptr);
				View3D_WindowAddObject(fixture.m_window, caster);
			};
			auto delete_source = [&](api::Object source)
			{
				// Delete a source object so the caster holds the last reference to its model
				std::erase(fixture.m_objects, source);
				View3D_ObjectDelete(source);
			};

			// Reference images without any caster shadow, with the strip's shadow, then with the caster's own shadow again
			auto strip = fixture.QuadRect(20, 21, 40);
			View3D_WindowRemoveObject(fixture.m_window, strip);
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, TRUE, nullptr);
			auto without_shadow = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, FALSE, nullptr);
			set_shadow_model(strip);
			auto strip_shadow = fixture.Image();
			set_shadow_model(nullptr);
			auto own_shadow = fixture.Image();
			fixture.CheckErrors();
			Require(std::abs(shadow_region(strip_shadow) - shadow_region(without_shadow)) < 0.02f, "Shadow model did not replace the caster's shadow geometry");
			Require(shadow_region(own_shadow) < 0.5f * shadow_region(without_shadow), "Clearing the shadow model did not restore the caster's shadow");

			// Replacing and clearing a drawn shadow model whose source was deleted releases its last reference only after the caster leaves the scene.
			// The replacement leaves the scene before the render so that only the caster's removal clears the old shadow model's drawlist nuggets.
			auto replacement = fixture.QuadRect(20, 21, 40);
			View3D_WindowRemoveObject(fixture.m_window, replacement);
			set_shadow_model(strip);
			fixture.Image();
			delete_source(strip);
			set_shadow_model(replacement);
			auto replaced_shadow = fixture.Image();
			delete_source(replacement);
			set_shadow_model(nullptr);
			auto restored_shadow = fixture.Image();
			fixture.CheckErrors();
			Require(std::abs(shadow_region(replaced_shadow) - shadow_region(without_shadow)) < 0.02f, "Replacement shadow model was not drawn");
			Require(shadow_region(restored_shadow) < 0.5f * shadow_region(without_shadow), "Clearing a deleted source's shadow model did not restore the caster's shadow");
		}

		// Spot lights render one perspective view
		light.m_type = api::ELight::Spot;
		light.m_direction = api::Vec4{-0.6f, 0, -0.8f, 0};
		View3D_LightSet(fixture.m_window, point_index, light);
		shadow_difference("Spot light shadow missing");

		// Four point shadow lights need 24 views, more than one viewport batch. The first light's shadow must survive batching.
		// The extra lights are far above the scene so they light the receiver evenly without shading the tested regions.
		light.m_type = api::ELight::Point;
		View3D_LightSet(fixture.m_window, point_index, light);
		for (int i = 0; i != 3; ++i)
		{
			auto extra = light;
			extra.m_position = api::Vec4{-40.0f + 40.0f * i, 60, 200, 1};
			extra.m_intensity = 0.1f;
			View3D_LightAdd(fixture.m_window, extra);
		}
		fixture.CheckErrors();
		shadow_difference("Point light shadow missing when shadow views span more than one batch");

		// Zero shadow lights disables shadows, making the caster flag irrelevant
		settings.m_max_shadow_lights = 0;
		View3D_ShadowSettingsSet(fixture.m_window, settings);
		{
			auto disabled = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, TRUE, nullptr);
			auto excluded = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, FALSE, nullptr);
			fixture.CheckErrors();
			Require(ImageDifference(disabled, excluded) == 0, "Shadows rendered with zero shadow lights");
		}

		// A smaller atlas recreates the atlas and still renders shadows
		settings.m_max_shadow_lights = 4;
		settings.m_atlas_size = 1024;
		View3D_ShadowSettingsSet(fixture.m_window, settings);
		Require(View3D_ShadowSettingsGet(fixture.m_window).m_atlas_size == 1024, "Shadow settings did not round trip");
		shadow_difference("Shadow missing after atlas resize");

		// Invalid settings are reported and leave the current settings unchanged
		auto invalid = settings;
		invalid.m_atlas_size = 1000;
		View3D_ShadowSettingsSet(fixture.m_window, invalid);
		Require(!fixture.m_errors.empty(), "Non power-of-two atlas size was accepted");
		fixture.m_errors.clear();
		Require(View3D_ShadowSettingsGet(fixture.m_window).m_atlas_size == 1024, "Rejected shadow settings changed the scene");
		std::cout << "PASS point/spot shadow views, shadow model replacement, viewport batching, shadow light limit, atlas resize, and settings validation: MSAA " << samples << '\n';
	}

	// Verify directional light cascades, the shadow edge filter sizes, and shadow view caching
	void DirectionalShadowTests(int samples)
	{
		// A receiver behind a narrow caster, lit by a directional light travelling along (-1.5, 0, -1).
		// The caster covers world x in [-10,10] at depth 40, so its shadow on the receiver at depth 60 covers x in [-40,-20].
		Fixture fixture(samples);
		auto receiver = fixture.Quad(60, 0xFFFFFFFF, 45, nullptr, 0, 0xFFFFFFFF, false, true);
		auto caster = fixture.Quad(40, 0xFFFFFFFF, 10, nullptr, 0, 0xFFFFFFFF, false, true);
		(void)receiver;

		// Image regions (pixels) inside the expected shadow and on the lit receiver outside it
		auto shadow_region = [](std::vector<unsigned char> const& image) { return RegionRed(image, 15, 35, 40, 88); };
		auto lit_region = [](std::vector<unsigned char> const& image) { return RegionRed(image, 90, 110, 40, 88); };

		// Make the main light a world-space directional light that casts shadows
		View3D_AmbientSet(fixture.m_window, 0xFF000000);
		auto light = View3D_LightGet(fixture.m_window, 0);
		light.m_type = api::ELight::Directional;
		light.m_direction = api::Vec4{-0.8320503f, 0, -0.5547002f, 0};
		light.m_diffuse = 0xFFFFFFFF;
		light.m_specular = 0xFF000000;
		light.m_intensity = 1;
		light.m_cast_shadow = 1.0f;
		light.m_cam_relative = FALSE;
		light.m_on = TRUE;
		View3D_LightSet(fixture.m_window, 0, light);
		fixture.CheckErrors();

		// The documented defaults
		auto settings = View3D_ShadowSettingsGet(fixture.m_window);
		Require(settings.m_cascade_count == 3 && settings.m_directional_resolution == 1024 && settings.m_filter_size == 5 && settings.m_shadow_distance == 0 && settings.m_cache_views != FALSE, "Unexpected default cascade settings");

		// Compare the image with and without the caster in the shadow pass
		auto shadow_difference = [&](char const* message)
		{
			// The caster must darken its shadow region without changing the lit region
			auto with_shadow = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, TRUE, nullptr);
			auto without_shadow = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, FALSE, nullptr);
			fixture.CheckErrors();
			Require(shadow_region(with_shadow) < 0.5f * shadow_region(without_shadow), message);
			Require(std::abs(lit_region(with_shadow) - lit_region(without_shadow)) < 0.02f, "Shadow darkened a region the caster cannot shade");
		};

		// Every cascade count and both filter sizes render the shadow
		for (int cascades = 1; cascades <= 4; ++cascades)
		{
			for (int filter : { 5, 7 })
			{
				settings.m_cascade_count = cascades;
				settings.m_filter_size = filter;
				View3D_ShadowSettingsSet(fixture.m_window, settings);
				fixture.CheckErrors();
				shadow_difference("Directional cascade shadow missing");
			}
		}

		// A single-sided caster drawn from both sides must also cast a shadow when it faces away from the light. Turning the caster half a turn
		// about Y, then moving it back to depth 40, points its front face away from the light without moving its shadow.
		{
			api::Mat4x4 turned{{-1,0,0,0}, {0,1,0,0}, {0,0,-1,0}, {0,0,-80,1}};
			View3D_ObjectO2WSet(caster, turned, nullptr);
			shadow_difference("Two-sided caster facing away from the light cast no shadow");
			View3D_ObjectO2WSet(caster, api::Mat4x4{{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}}, nullptr);
		}

		// Cached views must match views rendered every frame, both for a static scene and after a caster moves
		auto render_pair = [&](char const* message)
		{
			// Render twice with caching so the second image uses cached views, then once without caching
			settings.m_cache_views = TRUE;
			View3D_ShadowSettingsSet(fixture.m_window, settings);
			fixture.Image();
			auto cached = fixture.Image();
			settings.m_cache_views = FALSE;
			View3D_ShadowSettingsSet(fixture.m_window, settings);
			auto uncached = fixture.Image();
			settings.m_cache_views = TRUE;
			View3D_ShadowSettingsSet(fixture.m_window, settings);
			fixture.CheckErrors();
			Require(ImageDifference(cached, uncached) == 0, message);
			return cached;
		};
		settings.m_cascade_count = 3;
		settings.m_filter_size = 5;
		auto before = render_pair("Cached shadow views differ from rendered views in a static scene");
		api::Mat4x4 moved{{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {8,0,0,1}};
		View3D_ObjectO2WSet(caster, moved, nullptr);
		auto first_after_move = fixture.Image();
		auto after = render_pair("Cached shadow views were not updated after a caster moved");
		Require(ImageDifference(before, after) > 50, "Moving the caster did not move its shadow");
		Require(ImageDifference(first_after_move, after) == 0, "The first frame after a caster moved used stale cached views");

		// Invalid cascade and filter settings are rejected
		auto invalid = settings;
		invalid.m_cascade_count = 5;
		View3D_ShadowSettingsSet(fixture.m_window, invalid);
		Require(!fixture.m_errors.empty(), "Cascade count above the maximum was accepted");
		fixture.m_errors.clear();
		invalid = settings;
		invalid.m_filter_size = 6;
		View3D_ShadowSettingsSet(fixture.m_window, invalid);
		Require(!fixture.m_errors.empty(), "Unsupported filter size was accepted");
		fixture.m_errors.clear();
		std::cout << "PASS directional cascades, filter sizes, shadow view caching, and cascade settings validation: MSAA " << samples << '\n';
	}

	// Verify that a live projection switch preserves caster/receiver depth comparisons on the GPU.
	void LispsmShadowTests(api::ELight light_type)
	{
		// Match the orthographic fixture's framing at the receiver plane, but use a perspective camera to enable the warp.
		Fixture fixture(1);
		fixture.Quad(60, 0xFFFFFFFF, 45, nullptr, 0, 0xFFFFFFFF, false, true);
		auto caster = fixture.Quad(40, 0xFFFFFFFF, 10, nullptr, 0, 0xFFFFFFFF, false, true);
		View3D_CameraOrthographicSet(fixture.m_window, FALSE);
		View3D_CameraViewRectAtDistanceSet(fixture.m_window, {100, 100}, 60.0f);
		View3D_AmbientSet(fixture.m_window, 0xFF000000);
		auto light = View3D_LightGet(fixture.m_window, 0);
		light.m_type = light_type;
		light.m_direction = {-0.8320503f, 0, -0.5547002f, 0};
		light.m_position = {15, 0, -20, 1};
		light.m_range = 100;
		light.m_falloff = 0;
		light.m_diffuse = 0xFFFFFFFF;
		light.m_specular = 0xFF000000;
		light.m_intensity = 1;
		light.m_cast_shadow = 1;
		light.m_cam_relative = FALSE;
		light.m_on = TRUE;
		View3D_LightSet(fixture.m_window, 0, light);

		// Start with the default projection, then switch both ways to exercise the cached atlas.
		auto settings = View3D_ShadowSettingsGet(fixture.m_window);
		Require(settings.m_use_lispsm == TRUE, "New View3D windows must enable LiSPSM");
		settings.m_atlas_size = 512;
		settings.m_directional_resolution = 512;
		settings.m_point_resolution = 128;
		settings.m_cascade_count = 1;
		for (auto warp : {TRUE, FALSE, TRUE})
		{
			// Removing the caster from the shadow pass must only brighten the pixels it actually shadows.
			settings.m_use_lispsm = warp;
			View3D_ShadowSettingsSet(fixture.m_window, settings);
			Require(View3D_ShadowSettingsGet(fixture.m_window).m_use_lispsm == warp, "Shadow projection did not round trip");
			auto shaded = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, TRUE, nullptr);
			auto unshaded = fixture.Image();
			View3D_ObjectFlagsSet(caster, api::ELdrFlags::ShadowCastExclude, FALSE, nullptr);
			switch (light_type)
			{
				case api::ELight::Directional:
				{
					// The shadow on the receiver covers world X [-40,-20].
					Require(RegionRed(shaded, 16, 34, 44, 84) < 0.5f * RegionRed(unshaded, 16, 34, 44, 84), "Projection lost the directional shadow");
					break;
				}
				case api::ELight::Point:
				{
					// The shadow covers world X [-35,5] and crosses the -X/-Z cube boundary at X = -25 (pixel 32).
					for (auto x = 25; x != 40; ++x)
					{
						// A light leak at the seam must fail even when the rest of the shadow is intact.
						Require(RegionRed(shaded, x, x + 1, 44, 84) < 0.5f * RegionRed(unshaded, x, x + 1, 44, 84), "Point shadow leaked into a column crossing the cube seam");
					}
					break;
				}
				default:
				{
					// This fixture exercises only light types with a warp.
					throw std::invalid_argument("Unsupported LiSPSM test light");
				}
			}
			Require(std::abs(RegionRed(shaded, 90, 110, 44, 84) - RegionRed(unshaded, 90, 110, 44, 84)) < 0.02f, "Projection shadowed the lit region");
		}
		fixture.CheckErrors();
		fixture.CheckDebugLayer();
	}

	// Verify that the warped directional view's normal offset is measured in its own texels, so a grazing shadow keeps its true length.
	void LispsmShadowLengthTest()
	{
		// A ground plane seen at a grazing angle under a low sun crossing the view gives a strongly warped view, like a landscape camera.
		// The receiver is the plane z = -60 with normal +Z. The camera is just above it and looks along +Y.
		Fixture fixture(1);
		auto ground = fixture.Quad(60, 0xFFFFFFFF, 200, nullptr, 0, 0xFFFFFFFF, false, true);
		View3D_CameraOrthographicSet(fixture.m_window, FALSE);
		View3D_CameraViewRectAtDistanceSet(fixture.m_window, {100, 100}, 100.0f);
		View3D_CameraClipPlanesSet(fixture.m_window, 0.5f, 400, api::EClipPlanes::Both);
		View3D_CameraPositionSet(fixture.m_window, {0, -60, -52, 1}, {0, 0, -60, 1}, {0, 0, 1, 0});
		View3D_AmbientSet(fixture.m_window, 0xFF000000);

		// A vertical wall near the camera, 3 units tall and facing the sun, casts a shadow about 10.5 units long towards -X.
		auto normal = api::Vec4{1, 0, 0, 0};
		api::Vertex verts[] =
		{
			{{8,-40,-60,1}, normal, {}, 0xFFFFFFFF, 0},
			{{8,-30,-60,1}, normal, {}, 0xFFFFFFFF, 0},
			{{8,-30,-57,1}, normal, {}, 0xFFFFFFFF, 0},
			{{8,-40,-57,1}, normal, {}, 0xFFFFFFFF, 0},
		};
		UINT16 indices[] = {0,1,2,0,2,3};
		auto nugget = api::Nugget{};
		nugget.m_topo = api::ETopo::TriList;
		nugget.m_geom = static_cast<api::EGeom>(static_cast<int>(api::EGeom::Vert) | static_cast<int>(api::EGeom::Norm));
		nugget.m_cull_mode = api::ECullMode::None;
		nugget.m_tint = 0xFFFFFFFF;
		auto wall = View3D_ObjectCreate("Wall", 0xFFFFFFFF, 4, 6, 1, verts, indices, &nugget, GUID{});
		Require(wall != nullptr, "Wall creation failed");
		fixture.m_objects.push_back(wall);
		View3D_WindowAddObject(fixture.m_window, wall);

		// The sun is 16 degrees above the ground and at right angles to the view direction.
		auto light = View3D_LightGet(fixture.m_window, 0);
		light.m_type = api::ELight::Directional;
		light.m_direction = {-0.9612617f, 0, -0.2756374f, 0};
		light.m_diffuse = 0xFFFFFFFF;
		light.m_specular = 0xFF000000;
		light.m_intensity = 1;
		light.m_cast_shadow = 1;
		light.m_cam_relative = FALSE;
		light.m_on = TRUE;
		View3D_LightSet(fixture.m_window, 0, light);
		auto settings = View3D_ShadowSettingsGet(fixture.m_window);
		settings.m_atlas_size = 1024;
		settings.m_directional_resolution = 1024;
		settings.m_cascade_count = 1;
		settings.m_shadow_distance = 200;

		// Find the image column of the shadow's tip with each projection. Removing the wall from the shadow pass gives the unshadowed image.
		// The tip is the leftmost pixel that has lost more than half of its light, which puts it in the middle of a soft edge.
		auto shadow_tip = [&](BOOL warp)
		{
			// Compare each pixel with itself, so shading across the receiver does not affect the result.
			settings.m_use_lispsm = warp;
			View3D_ShadowSettingsSet(fixture.m_window, settings);
			auto shaded = fixture.Image();
			View3D_ObjectFlagsSet(wall, api::ELdrFlags::ShadowCastExclude, TRUE, nullptr);
			auto unshaded = fixture.Image();
			View3D_ObjectFlagsSet(wall, api::ELdrFlags::ShadowCastExclude, FALSE, nullptr);

			// Scan every row, keeping the leftmost shadowed column.
			auto tip = ImageSize;
			for (auto y = 0; y != ImageSize; ++y)
			{
				for (auto x = 0; x != tip; ++x)
				{
					// Only columns left of the current tip can move it, so stop at the first shadowed one.
					if (RegionRed(shaded, x, x + 1, y, y + 1) >= 0.5f * RegionRed(unshaded, x, x + 1, y, y + 1))
						continue;

					tip = x;
					break;
				}
			}
			return tip;
		};
		// Project the geometric tip at the wall's near end, which is the leftmost point of the true shadow.
		// The tip is at x = 8 - 3 / tan(16°) = -2.46, and the camera's half field of view has a tangent of 0.5.
		using namespace pr;
		auto to_tip = v4(-2.4622f, -40, -60, 1) - v4(0, -60, -52, 1);
		auto depth = Dot(to_tip, Normalise(v4(0, 60, -8, 0)));
		auto expected = (to_tip.x / (0.5f * depth) + 1) * 0.5f * ImageSize;

		// The normal offset shortens a grazing shadow by a few texels of its view. The warped view's texels near the camera are much finer
		// than the standard view's, so its shadow must end close to the true tip and must not be shorter than the standard one.
		auto warped = shadow_tip(TRUE);
		auto standard = shadow_tip(FALSE);
		std::cout << "Shadow tip columns: expected " << expected << ", warped " << warped << ", standard " << standard << '\n';
		Require(standard > 0 && standard < ImageSize, "The wall's shadow is not fully in view");
		Require(std::abs(warped - expected) <= 3, "LiSPSM changed the length of the directional shadow");
		Require(warped <= standard, "LiSPSM shortened the directional shadow");

		// The ground cannot shadow itself, so any lit pixel that is darker than with shadows off is acne.
		auto acne = [&](BOOL warp, int cascades)
		{
			// Render the ground alone with and without shadow casting, and count the pixels that lost more than a tenth of their light.
			View3D_ObjectFlagsSet(wall, api::ELdrFlags::ShadowCastExclude, TRUE, nullptr);
			settings.m_use_lispsm = warp;
			settings.m_cascade_count = cascades;
			View3D_ShadowSettingsSet(fixture.m_window, settings);
			auto shaded = fixture.Image();
			light.m_cast_shadow = 0;
			View3D_LightSet(fixture.m_window, 0, light);
			auto lit = fixture.Image();
			light.m_cast_shadow = 1;
			View3D_LightSet(fixture.m_window, 0, light);
			View3D_ObjectFlagsSet(wall, api::ELdrFlags::ShadowCastExclude, FALSE, nullptr);
			auto count = 0;
			for (auto y = 0; y != ImageSize; ++y)
			{
				for (auto x = 0; x != ImageSize; ++x)
				{
					// Skip pixels that are not part of the lit ground.
					auto l = RegionRed(lit, x, x + 1, y, y + 1);
					if (l < 0.05f)
						continue;

					count += RegionRed(shaded, x, x + 1, y, y + 1) < 0.9f * l ? 1 : 0;
				}
			}
			return count;
		};
		// A game camera stands just above a landscape far from the world origin. Its LiSPSM texels near the camera are a fraction of a
		// millimetre, so projecting large world coordinates directly loses enough precision to put the ground in its own shadow.
		View3D_CameraClipPlanesSet(fixture.m_window, 0.02f, 400, api::EClipPlanes::Both);
		settings.m_atlas_size = 2048;
		settings.m_directional_resolution = 2048;
		settings.m_first_cascade_distance = 20;
		settings.m_shadow_distance = 0;
		auto const ofs = 4000.0f;
		auto move = api::Mat4x4{{1,0,0,0},{0,1,0,0},{0,0,1,0},{ofs,ofs,0,1}};
		View3D_ObjectO2WSet(ground, move, nullptr);
		View3D_ObjectO2WSet(wall, move, nullptr);
		View3D_CameraPositionSet(fixture.m_window, {ofs, ofs - 45, -58.5f, 1}, {ofs, ofs - 38, -60, 1}, {0, 0, 1, 0});
		for (auto cascades : {1, 4})
		{
			// Neither projection may darken the ground.
			auto warped_acne = acne(TRUE, cascades);
			auto standard_acne = acne(FALSE, cascades);
			std::cout << "Acne pixels far from the origin (" << cascades << " cascades): warped " << warped_acne << ", standard " << standard_acne << '\n';
			Require(warped_acne == 0 && standard_acne == 0, "Shadows far from the world origin put the ground in its own shadow");
		}
		fixture.CheckErrors();
		fixture.CheckDebugLayer();
	}

	// Check the warp's texel distribution, receiver coverage, and invariance along light rays.
	void LispsmProjectionTests()
	{
		// With light travelling along +X and the camera looking down -Z, a world Y interval measures density across the light.
		using namespace pr;
		using namespace pr::rdr12;
		auto camera = ShadowCamera{m4x4::Identity(), 1, 64, v2(2, 2), 1000, false};
		auto bounds = BBox(v4(0, 0, -32, 1), v4(60, 60, 32, 0));
		Light light;
		light.m_direction = v4::XAxis();
		light.m_cast_shadow = 1;
		ShadowSettings settings;
		settings.m_cascade_count = 1;
		ShadowViewSet standard, warped;
		BuildShadowViews({&light, 1}, bounds, camera, settings, warped);
		settings.m_use_lispsm = false;
		BuildShadowViews({&light, 1}, bounds, camera, settings, standard);
		Require(warped.m_views.size() == 1 && warped.m_views[0].m_atlas_rect == standard.m_views[0].m_atlas_rect, "LiSPSM changed the atlas allocation");
		auto const& w2s = warped.m_views[0].m_w2s;
		auto project = [&](v4 point)
		{
			// Light depth and map coordinates come from the same positive homogeneous denominator.
			auto clip = w2s * point;
			Require(clip.w > 0, "LiSPSM put a covered receiver behind the warp plane");
			return clip / clip.w;
		};
		auto near_span = std::abs(project(v4(0, 1, -1, 1)).x);
		auto far_span = std::abs(project(v4(0, 1, -64, 1)).x);
		Require(near_span > 7 * far_span, "LiSPSM did not move texel density toward the camera");
		auto const& uniform = standard.m_views[0].m_w2s;
		Require(near_span > 7 * Length((uniform * v4::YAxis()).xy), "LiSPSM did not improve near density over the same standard tile");
		for (auto dist : {1.0f, 64.0f})
		{
			// All slice corners fit; moving a point along its light ray changes only depth, monotonically.
			for (auto sign : {-1.0f, 1.0f})
			{
				// The camera corners at this depth are at +/-dist along each camera axis.
				auto a = project(v4(-dist, sign * dist, -dist, 1));
				auto b = project(v4(+dist, sign * dist, -dist, 1));
				Require(std::abs(a.x) <= 1.00001f && std::abs(a.y) <= 1.00001f, "LiSPSM clipped a slice corner");
				Require(a.x == b.x && a.y == b.y && a.z < b.z, "LiSPSM changed the light ray or reversed its depth");
			}
		}

		// Parallel light/view axes have no warp direction; use exactly the same projection as standard in that case.
		light.m_direction = -v4::ZAxis();
		settings.m_use_lispsm = true;
		BuildShadowViews({&light, 1}, bounds, camera, settings, warped);
		settings.m_use_lispsm = false;
		BuildShadowViews({&light, 1}, bounds, camera, settings, standard);
		Require(warped.m_views.size() == 1 && All(warped.m_views[0].m_w2s == standard.m_views[0].m_w2s), "LiSPSM did not use the standard projection for parallel axes");

		// A camera at the point light has no preferred direction, so it uses standard cube faces.
		light.m_type = ELight::Point;
		BuildShadowViews({&light, 1}, bounds, camera, settings, standard);
		settings.m_use_lispsm = true;
		BuildShadowViews({&light, 1}, bounds, camera, settings, warped, true);
		Require(warped.m_views.size() == 6 && standard.m_views.size() == 6, "Point light must keep all six faces");
		for (auto i = 0; i != 6; ++i)
		{
			// Test both the generated projection and the raster depth policy.
			Require(All(warped.m_views[i].m_w2s == standard.m_views[i].m_w2s) && !warped.m_views[i].m_clamp_depth && !warped.m_views[i].m_conservative_raster, "LiSPSM warped a point light at the camera");
		}
	}

	// Check that perpendicular directional cascades can blend even when packing shrinks the finer view.
	void LispsmCascadeOverlapTest()
	{
		// Along -Z the nominal cascade edges meet at half the far distance; fitting must provide finite interior overlap.
		using namespace pr;
		using namespace pr::rdr12;
		auto camera = ShadowCamera{m4x4::Identity(), 1, 64, v2(2, 2), 1000, false};
		auto bounds = BBox(v4(0, 0, -32, 1), v4(60, 60, 32, 0));
		Light light;
		light.m_direction = v4::XAxis();
		light.m_cast_shadow = 1;
		ShadowSettings settings;
		settings.m_cascade_count = 2;
		settings.m_first_cascade_distance = 32;
		settings.m_atlas_size = 256;
		settings.m_directional_resolution = 1024;
		settings.m_far_cascade_resolution = 64;
		settings.m_filter_size = 7;
		ShadowViewSet views;

		// Measure the same normalized filter-safe edge distance used by ShadowVisibility.
		auto edge = [&](ShadowView const& view, v4 point)
		{
			// Project into the atlas tile, where the shader blends over the outer tenth of the safe region.
			auto clip = view.m_w2s * point;
			Require(clip.w > 0, "Split receiver is behind the warp plane");
			auto safe = 1.0f - (settings.m_filter_size + 2.0f) / view.m_atlas_rect.SizeX();
			return 0.5f * (1.0f - std::max(std::abs(clip.x), std::abs(clip.y)) / (clip.w * safe));
		};
		for (auto far_depth : {64.0f, 640.0f})
		{
			// The larger near/far ratio exposes padding that traps the fine view's asymptote inside its usable region.
			camera.m_far = far_depth;
			bounds = BBox(v4(0, 0, -0.5f * far_depth, 1), v4(0.9375f * far_depth, 0.9375f * far_depth, 0.5f * far_depth, 0));
			settings.m_first_cascade_distance = 0.5f * far_depth;
			BuildShadowViews({&light, 1}, bounds, camera, settings, views);
			Require(views.m_views.size() == 2 && views.m_views[0].m_atlas_rect.SizeX() == 128 && views.m_views[1].m_atlas_rect.SizeX() == 64, "Expected differently sized packed cascades");
			for (auto y : {-0.5f * far_depth, 0.0f, 0.5f * far_depth})
			{
				// Include the slice corners, not just the centre ray where footprint overlap is easiest to obtain.
				auto point = v4(0, y, -0.5f * far_depth, 1);
				Require(edge(views.m_views[0], point) > 0 && edge(views.m_views[1], point) >= 0.09999f, "Split lacks fine coverage or full-weight coarse coverage");
			}

			// A finite interval must blend both views and then transfer all weight to the coarse view before the camera's far plane.
			auto blends = false;
			auto previous_fine = 1.0f;
			for (auto i = 1; i != 257; ++i)
			{
				// Fine coverage must decrease continuously along the centre ray rather than reappear at a distant depth.
				auto point = v4(0, 0, -far_depth * (0.25f + 0.75f * i / 256.0f), 1);
				auto fine = edge(views.m_views[0], point);
				Require(fine <= previous_fine + 1e-5f, "Fine cascade coverage increased with receiver depth");
				previous_fine = fine;
				blends |= fine > 0.025f && fine < 0.075f && edge(views.m_views[1], point) >= 0.1f;
			}
			Require(blends, "No interior region blends fine and coarse shadows");
			Require(edge(views.m_views[0], v4(0, 0, -0.8f * far_depth, 1)) <= 0, "Fine cascade still contributes beyond its finite receiver slice");
			Require(edge(views.m_views[0], v4(0, 0, -1000 * far_depth, 1)) < 0, "Fine cascade asymptote retains shadow weight");
		}

		// An atlas with no filter-safe tile interior must not reverse the projection or receiver normal bias.
		settings.m_atlas_size = 16;
		settings.m_directional_resolution = 16;
		settings.m_far_cascade_resolution = 16;
		BuildShadowViews({&light, 1}, bounds, camera, settings, views);
		Require(views.m_views.size() == 2, "Expected two tiny packed cascades");
		for (auto const& view : views.m_views)
		{
			// The packer halves both requests to 8 pixels, smaller than the 9-pixel filter border.
			Require(view.m_atlas_rect.SizeX() == 8, "Expected an 8-pixel cascade tile");
			Require(std::isfinite(view.m_normal_bias) && view.m_normal_bias > 0, "Tiny cascade tile reversed or invalidated the normal bias");
		}
	}

	// Check full cube coverage and texel density with the warped projections, including after atlas packing shrinks the tiles.
	void PointLispsmProjectionTests()
	{
		// Put the camera to the left of the light and force six oversized requests into a small atlas.
		using namespace pr;
		using namespace pr::rdr12;
		auto camera = ShadowCamera{m4x4::Identity(), 1, 64, v2(2, 2), 1000, false};
		camera.m_c2w.pos = v4(-20, 6, 10, 1);
		auto bounds = BBox(v4::Origin(), v4(60, 60, 60, 0));
		Light light;
		light.m_type = ELight::Point;
		light.m_range = 50;
		light.m_cast_shadow = 1;
		ShadowSettings settings;
		settings.m_atlas_size = 256;
		settings.m_point_resolution = 256;
		settings.m_filter_size = 7;
		ShadowViewSet standard, warped, unsupported;
		BuildShadowViews({&light, 1}, bounds, camera, settings, unsupported, false);
		BuildShadowViews({&light, 1}, bounds, camera, settings, warped, true);
		settings.m_use_lispsm = false;
		BuildShadowViews({&light, 1}, bounds, camera, settings, standard);
		Require(warped.m_views.size() == 6 && standard.m_views.size() == 6 && unsupported.m_views.size() == 6, "Point light must keep all six faces");
		for (auto f = 0; f != 6; ++f)
		{
			// Test both sides of shared edges and corners: each incident face must support its own full filter footprint.
			auto const& view = warped.m_views[f];
			auto size = view.m_atlas_rect.SizeX();
			auto inset = 1.0f - (settings.m_filter_size + 2.0f) / size;
			Require(view.m_atlas_rect == standard.m_views[f].m_atlas_rect && size < settings.m_point_resolution && !view.m_clamp_depth && view.m_conservative_raster, "Warp did not preserve allocation and depth clipping with conservative coverage");
			Require(All(unsupported.m_views[f].m_w2s == standard.m_views[f].m_w2s) && unsupported.m_views[f].m_atlas_rect == view.m_atlas_rect && !unsupported.m_views[f].m_conservative_raster, "Point LiSPSM did not fall back to standard mapping without conservative rasterization");
			for (auto x : {-1.0f, 0.0f, 1.0f})
			{
				// The two axes across each face cover the edge midpoints and corners as well as the face centre.
				for (auto y : {-1.0f, 0.0f, 1.0f})
				{
					// Along each ray, the map coordinates stay fixed and the caster closer to the light writes a smaller depth.
					auto axis = f / 2;
					auto ray = v4::Zero();
					ray[axis] = f % 2 == 0 ? 1.0f : -1.0f;
					ray[(axis + 1) % 3] = x;
					ray[(axis + 2) % 3] = y;
					auto near_ = view.m_w2s * (0.51f * ray).w1();
					auto far_ = view.m_w2s * (49.99f * ray).w1();
					Require(near_.w > 0 && far_.w > 0, "Point warp put a cube ray behind its face");
					near_ /= near_.w;
					far_ /= far_.w;
					Require(std::abs(near_.x) <= inset + 1e-5f && std::abs(near_.y) <= inset + 1e-5f, "Point warp lost filter-safe cube coverage");
					Require(Length(near_.xy - far_.xy) < 1e-5f && 0 <= near_.z && near_.z < far_.z && far_.z <= 1, "Point warp changed the light ray or clipped its depth");
				}
			}
		}

		// Measure a short segment in the +Z face toward the camera and one with the same length on the opposite side.
		auto span = [](m4x4 const& w2s, float x)
		{
			// The square tile's scale cancels when comparing projected lengths.
			auto a = w2s * v4(x, 2, 10, 1);
			auto b = w2s * v4(x + 0.1f, 2, 10, 1);
			return Length(a.xy / a.w - b.xy / b.w);
		};
		auto const& view = warped.m_views[4].m_w2s;
		auto near_span = span(view, -8);
		Require(near_span > 1.5f * span(view, 8) && near_span > 1.1f * span(standard.m_views[4].m_w2s, -8), "Point warp did not improve texel density toward the camera");
	}

	// Check that the post in the reported camera view still shadows the ground when it straddles two texels.
	void PointLispsmThinCasterTests()
	{
		// Match the demo's post, ground, lamp and reported camera pose. The post spans roughly [76.59, 77.39] in the warped +Y tile:
		// it overlaps two texels, but neither centre is covered.
		Fixture fixture(1);
		auto add = [&](char const* script)
		{
			// Keep the script object alive until the fixture releases its window.
			auto object = View3D_ObjectCreateLdrA(script, FALSE, nullptr, nullptr);
			Require(object != nullptr, "Could not create the thin-caster test geometry");
			fixture.m_objects.push_back(object);
			View3D_WindowAddObject(fixture.m_window, object);
			return object;
		};
		add("*Plane ground FFC0C0C0 { *Data {40 120} *AxisId {+3} *o2w {*pos {0 54 0}} }");
		auto post = add("*Box post FF4080FF { *Data {0.16 0.16 2.4} *o2w {*pos {-1 24 1.2}} }");
		View3D_CameraOrthographicSet(fixture.m_window, FALSE);
		View3D_CameraPositionSet(fixture.m_window, {-0.311f, 35.690f, 4.129f, 1}, {-0.352f, 34.724f, 3.875f, 1}, {0, 0, 1, 0});
		View3D_CameraViewRectAtDistanceSet(fixture.m_window, {100, 100}, 60.0f);
		// Set absolute clip distances after framing, which changes the focus distance used to scale them.
		View3D_CameraClipPlanesSet(fixture.m_window, 1, 140, api::EClipPlanes::Both);
		View3D_AmbientSet(fixture.m_window, 0xFF202020);
		auto light = View3D_LightGet(fixture.m_window, 0);
		light.m_type = api::ELight::Point;
		light.m_position = {-6, 8, 5, 1};
		light.m_range = 120;
		light.m_falloff = 0;
		light.m_diffuse = 0xFFFFFFFF;
		light.m_specular = 0xFF000000;
		light.m_intensity = 1;
		light.m_cast_shadow = 1;
		light.m_cam_relative = FALSE;
		light.m_on = TRUE;
		View3D_LightSet(fixture.m_window, 0, light);

		// Sample the ground along the ray through the post, away from its visible silhouette. Toggling only shadow casting keeps the
		// post visible in both images, so its appearance cannot count as a shadow.
		auto nss = View3D_WSPointToNSSPoint(fixture.m_window, {0.875f, 30, 0, 1});
		auto pixel = View3D_NSSPointToSSPoint(fixture.m_window, {nss.x, nss.y});
		auto px = static_cast<int>(pixel.x);
		auto py = static_cast<int>(pixel.y);
		Require(px >= 2 && px < ImageSize - 2 && py >= 2 && py < ImageSize - 2, "Ground probe is outside the fixture");
		auto settings = View3D_ShadowSettingsGet(fixture.m_window);
		settings.m_atlas_size = 512;
		settings.m_point_resolution = 128;
		for (auto warp : {FALSE, TRUE})
		{
			// The ground must receive some shadow from the post in either mode, including on GPUs that use the standard projection for both.
			settings.m_use_lispsm = warp;
			View3D_ShadowSettingsSet(fixture.m_window, settings);
			auto shaded = fixture.Image();
			View3D_ObjectFlagsSet(post, api::ELdrFlags::ShadowCastExclude, TRUE, nullptr);
			auto unshaded = fixture.Image();
			View3D_ObjectFlagsSet(post, api::ELdrFlags::ShadowCastExclude, FALSE, nullptr);
			fixture.CheckErrors();
			auto contrast = RegionRed(unshaded, px - 2, px + 3, py - 2, py + 3) - RegionRed(shaded, px - 2, px + 3, py - 2, py + 3);
			if (contrast <= 0.002f)
			{
				// Include the measured contrast so an entirely missing shadow is distinguishable from weak filtering.
				throw std::runtime_error(std::format("{}: ground shadow contrast {:.5f} at ({}, {})", warp ? "Point LiSPSM" : "Standard point mapping", contrast, px, py));
			}
		}
		fixture.CheckDebugLayer();
	}
}

namespace pr::unittests::view3d12
{
	PRUnitTest(View3d12_ShadowTransitions, Extended | Serial)
	{
		// Run only the synthetic sampler regression so scene-based shadow cases remain independently selectable.
		render_tests::ShadowTransitionTests();
	}

	PRUnitTest(View3d12_Shadows, Extended | Serial)
	{
		render_tests::ShadowTests(1);
		render_tests::ShadowTests(4);
	}
	PRUnitTest(View3d12_DirectionalShadows, Extended | Serial)
	{
		render_tests::DirectionalShadowTests(1);
		render_tests::DirectionalShadowTests(4);
	}
	PRUnitTest(View3d12_LispsmShadows, Extended | Serial)
	{
		// Exercise the native settings API, the shadow pass and forward sampling together.
		render_tests::LispsmShadowTests(pr::view3d::ELight::Directional);
	}
	PRUnitTest(View3d12_LispsmProjection, Quick)
	{
		// Measure the projection independently of rasterisation and shadow filtering.
		render_tests::LispsmProjectionTests();
	}
	PRUnitTest(View3d12_LispsmCascadeOverlap, Quick)
	{
		// Check the projected blend region independently of rasterisation.
		render_tests::LispsmCascadeOverlapTest();
	}
	PRUnitTest(View3d12_LispsmShadowLength, Extended | Serial)
	{
		// Check that the warp does not change how far the receiver normal offset moves a shadow.
		render_tests::LispsmShadowLengthTest();
	}
	PRUnitTest(View3d12_PointLispsmShadows, Extended | Serial)
	{
		// Check for an actual shadow crossing the cube face boundary.
		render_tests::LispsmShadowTests(pr::view3d::ELight::Point);
	}
	PRUnitTest(View3d12_PointLispsmProjection, Quick)
	{
		// Verify coverage and texel distribution using the packed view matrices.
		render_tests::PointLispsmProjectionTests();
	}
	PRUnitTest(View3d12_PointLispsmThinCaster, Extended | Serial)
	{
		// Compare ground lighting with and without the post writing into the atlas.
		render_tests::PointLispsmThinCasterTests();
	}
}
