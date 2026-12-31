//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/main/window.h"
#include "pr/view3d-12/main/settings.h"
#include "pr/view3d-12/main/renderer.h"
#include "pr/view3d-12/main/frame.h"
#include "pr/view3d-12/resource/resource_store.h"
#include "pr/view3d-12/scene/scene.h"
#include "pr/view3d-12/openxr/openxr.h"

namespace pr::rdr12
{
	using namespace ::pr::compute;

	constexpr int HeapCapacityView = 65536;
	// Each frame in flight (and each view) holds its own copy of every distinct sampler it binds until the GPU finishes it,
	// so size the sampler ring for the D3D12 shader-visible maximum rather than for the number of distinct samplers.
	constexpr int HeapCapacitySamp = D3D12_MAX_SHADER_VISIBLE_SAMPLER_HEAP_SIZE - 1;
	constexpr int HeapIdxMsaaRtv = 0;
	constexpr int HeapIdxMsaaDsv = 0;
	constexpr int HeapIdxViewRtv = 1;
	constexpr int HeapIdxSwapRtv = 2;

	// Constructor
	WindowBase::WindowBase(Renderer& rdr, WndSettings const& settings)
		: m_rdr(&rdr)
		, m_hwnd(settings.m_hwnd)
		, m_hwnd_dummy()
		, m_swap_chain_flags(settings.m_swap_chain_flags)
		, m_swap_chain_dbg()
		, m_swap_chain()
		, m_rtv_heap()
		, m_dsv_heap()
		, m_d2d_dc()
	{}
	WindowBase::~WindowBase()
	{
		// Destroy the D2D device context
		if (m_d2d_dc != nullptr)
		{
			PR_EXPAND(PR_DBG_RDR, auto rcnt = m_d2d_dc.RefCount());
			PR_ASSERT(PR_DBG_RDR, rcnt == 1, "Outstanding references to the immediate device context");
			m_d2d_dc->SetTarget(nullptr);
			m_d2d_dc = nullptr;
		}

		// Destroying a swap chain
		if (m_swap_chain != nullptr)
		{
			// You may not release a swap chain in full-screen mode because doing so may create thread contention
			// (which will cause DXGI to raise a non-continuable exception). Before releasing a swap chain, first
			// switch to windowed mode (using IDXGISwapChain::SetFullscreenState( FALSE, NULL )) and then call IUnknown::Release.
			PR_EXPAND(PR_DBG_RDR, auto rcnt = m_swap_chain.RefCount());
			PR_ASSERT(PR_DBG_RDR, rcnt == 1, "Outstanding references to the swap chain");
			m_swap_chain->SetFullscreenState(FALSE, nullptr);
			m_swap_chain = nullptr;
		}

		// Release the debug swap chain
		if (m_swap_chain_dbg != nullptr)
		{
			PR_EXPAND(PR_DBG_RDR, auto rcnt = m_swap_chain_dbg.RefCount());
			PR_ASSERT(PR_DBG_RDR, rcnt == 1, "Outstanding references to the dbg swap chain");
			m_swap_chain_dbg->SetFullscreenState(FALSE, nullptr);
			m_swap_chain_dbg = nullptr;
		}
	}

	// Constructor
	Window::Window(Renderer& rdr, WndSettings const& settings)
		:WindowBase(rdr, settings)
		, m_gsync(rdr.D3DDevice())
		, m_frame_ready(::CreateEventExW(nullptr, nullptr, CREATE_EVENT_INITIAL_SET, EVENT_ALL_ACCESS))
		, m_swap_bb(settings.m_buffer_count)
		, m_msaa_bb()
		, m_view_bb()
		, m_view_layout(EViewLayout::Mono)
		, m_bb_index()
		, m_rt_props(settings.m_mode.Format, settings.m_bkgd_colour)
		, m_ds_props(settings.m_depth_format, 0.0f, 0) // Reversed depth: the far plane is at 0
		, m_cmd_alloc_pool(m_gsync)
		, m_cmd_list_pool(m_gsync)
		, m_heap_view(HeapCapacityView, m_gsync)
		, m_heap_samp(HeapCapacitySamp, m_gsync)
		, m_alpha_kbuffer()
		, m_frame(rdr.d3d(), m_gsync, m_cmd_alloc_pool, m_msaa_bb, BackBuffer::Null())
		, m_diag(*this)
		, m_frame_number()
		, m_frame_wait_s()
		, m_draw_counts()
		, m_vsync(settings.m_vsync)
		, m_dither_amount(0.0f)
		, m_idle(false)
		, m_name(settings.m_name)
		, m_resolved_depth()
		, m_resolved_depth_size()
		, m_resolved_depth_format(DXGI_FORMAT_UNKNOWN)
		, m_resolved_depth_frame(-1)
	{
		// Notes:
		//  The swap chain is the data that's sent to the monitor, and monitors can't display MSAA textures.
		//  In older versions of D3D, they allowed you to do this, and internally they pulled some magic to resolve the MSAA data
		//  to a non-MSAA texture before it was sent to the monitor. D3D12 gets rid of all that internal magic. So -
		//  create your swap chain as normal (non-MSAA), but create yourself another texture that is MSAA and render
		//  the scene to it. Then resolve your MSAA texture to your non-MSAA swap chain.
		//
		// Todo: w-buffer
		//  https://docs.microsoft.com/en-us/windows-hardware/drivers/display/w-buffering
		//  https://www.mvps.org/directx/articles/using_w-buffers.htm

		auto device = rdr.D3DDevice();
		Check(static_cast<bool>(m_frame_ready), "Creating the frame-ready event failed");

		// Validate settings
		if (AllSet(m_swap_chain_flags, DXGI_SWAP_CHAIN_FLAG_GDI_COMPATIBLE) && !AllSet(m_rdr->Settings().m_options, ERdrOptions::BGRASupport))
			Check(false, "D3D device has not been created with GDI compatibility");
		if (AllSet(m_swap_chain_flags, DXGI_SWAP_CHAIN_FLAG_GDI_COMPATIBLE) && settings.m_multisamp.Count != 1)
			Check(false, "GDI compatibility does not support multi-sampling");
		if (!settings.m_windowed && settings.m_vsync && (settings.m_mode.RefreshRate.Numerator == 0 || settings.m_mode.RefreshRate.Denominator == 0))
			Check(false, "Fullscreen VSync requires a refresh rate matching the selected output");
		if (settings.m_multisamp.Count < 1 || settings.m_multisamp.Count > D3D12_MAX_MULTISAMPLE_SAMPLE_COUNT)
			Check(false, "MSAA sample count invalid");

		// Check feature support
		auto const& features = rdr.Features();
		auto multisamp = settings.m_multisamp;
		multisamp.ScaleQualityLevel(device, m_rt_props.Format);
		multisamp.ScaleQualityLevel(device, m_ds_props.Format);
		if (multisamp.Count != 1 && !features.Format(m_rt_props.Format).Check(D3D12_FORMAT_SUPPORT1_RENDER_TARGET | D3D12_FORMAT_SUPPORT1_MULTISAMPLE_RESOLVE | D3D12_FORMAT_SUPPORT1_MULTISAMPLE_RENDERTARGET))
			Check(false, "Device does not support MSAA for requested render target format");
		if (multisamp.Count != 1 && !features.Format(m_ds_props.Format).Check(D3D12_FORMAT_SUPPORT1_DEPTH_STENCIL | D3D12_FORMAT_SUPPORT1_MULTISAMPLE_RENDERTARGET))
			Check(false, "Device does not support MSAA for requested depth stencil format");
		if (!features.Options.ROVsSupported)
			Check(false, "K-buffer alpha sorting requires Rasterizer Ordered Views");
		if (!features.Format(DXGI_FORMAT_R32G32B32A32_UINT).CheckUAV())
			Check(false, "K-buffer alpha sorting requires R32G32B32A32_UINT typed UAV support");

		// Get the factory that was used to create 'rdr.m_device'
		D3DPtr<IDXGIFactory4> factory;
		Check(rdr.Adapter()->GetParent(__uuidof(IDXGIFactory4), (void**)factory.address_of()));

		// Create the swap chain, if there is a HWND. (Depth Stencil created into BackBufferSize)
		if (settings.m_hwnd != nullptr)
		{
			DXGI_SWAP_CHAIN_DESC1 desc0 = {
				.Width = settings.m_mode.Width,
				.Height = settings.m_mode.Height,
				.Format = settings.m_mode.Format,
				.Stereo = false, // interesting...
				.SampleDesc = MultiSamp{}, // Flip Swap chains are always 1 sample
				.BufferUsage = settings.m_usage,
				.BufferCount = settings.m_buffer_count,
				.Scaling = settings.m_scaling,
				.SwapEffect = settings.m_swap_effect,
				.AlphaMode = settings.m_alpha_mode,
				.Flags = s_cast<UINT>(settings.m_swap_chain_flags),
			};
			DXGI_SWAP_CHAIN_FULLSCREEN_DESC desc1 = {
				.RefreshRate = settings.m_mode.RefreshRate,
				.ScanlineOrdering = settings.m_mode.ScanlineOrdering,
				.Scaling = settings.m_mode.Scaling,
				.Windowed = settings.m_windowed,
			};

			// Windowed presentation has no fullscreen mode or refresh rate. Swap chains contain render targets, not depth buffers.
			D3DPtr<IDXGISwapChain1> swap_chain;
			Check(factory->CreateSwapChainForHwnd(rdr.GfxQueue(), settings.m_hwnd, &desc0, settings.m_windowed ? nullptr : &desc1, nullptr, swap_chain.address_of()));
			Check(swap_chain->QueryInterface(m_swap_chain.address_of()));
			DebugName(m_swap_chain, "SwapChain");

			// Make DXGI monitor for Alt-Enter and switch between windowed and full screen
			Check(factory->MakeWindowAssociation(settings.m_hwnd, settings.m_allow_alt_enter ? 0 : DXGI_MWA_NO_ALT_ENTER));
		}
		else
		{
			// Creating a 'Window' with hwnd == nullptr is allowed if you only want to render to off-screen render targets.
			m_swap_bb.resize(0); // callers should use CustomSwapChain().
		}

		// Create a descriptor heap for the back buffers (MSAA RT + view RT + swap chain buffers).
		D3D12_DESCRIPTOR_HEAP_DESC rtv_heap_desc = {
			.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV,
			.NumDescriptors = s_cast<UINT>(HeapIdxSwapRtv + m_swap_bb.size()),
			.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_NONE,
		};
		Check(device->CreateDescriptorHeap(&rtv_heap_desc, __uuidof(ID3D12DescriptorHeap), (void**)m_rtv_heap.address_of()));

		// Create a descriptor heap for the depth stencil
		D3D12_DESCRIPTOR_HEAP_DESC dsv_heap_desc = {
			.Type = D3D12_DESCRIPTOR_HEAP_TYPE_DSV,
			.NumDescriptors = 1,
			.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_NONE,
		};
		Check(device->CreateDescriptorHeap(&dsv_heap_desc, __uuidof(ID3D12DescriptorHeap), (void**)m_dsv_heap.address_of()));

		// If D2D is enabled, create a device context for this window
		if (AllSet(m_swap_chain_flags, DXGI_SWAP_CHAIN_FLAG_GDI_COMPATIBLE))
		{
			// Create a D2D device context
			Check(rdr.D2DDevice()->CreateDeviceContext(D2D1_DEVICE_CONTEXT_OPTIONS_ENABLE_MULTITHREADED_OPTIMIZATIONS, m_d2d_dc.address_of()));
		}

		// In device debug mode, create a dummy swap chain so that the graphics debugging sees 'Present' calls allowing it to capture frames.
		if (AllSet(compute::D3D12Diagnostics(), compute::ED3D12Diagnostics::DebugLayer) && m_swap_chain == nullptr) // Don't need 'm_swap_chain_dbg' if we have a normal swap chain
		{
			DXGI_SWAP_CHAIN_DESC sd = {
				.BufferDesc = DisplayMode(16,16),
				.SampleDesc = MultiSamp(),
				.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT,
				.BufferCount = 2,
				.OutputWindow = m_hwnd_dummy,
				.Windowed = TRUE,
				.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD,
				.Flags = s_cast<DXGI_SWAP_CHAIN_FLAG>(0),
			};
			Check(factory->CreateSwapChain(rdr.GfxQueue(), &sd, m_swap_chain_dbg.address_of()));
			DebugName(m_swap_chain_dbg, FmtS("swap chain dbg"));
		}

		// Initialise the render target views
		BackBufferSize(iv2{ s_cast<int>(settings.m_mode.Width), s_cast<int>(settings.m_mode.Height) }, true, &multisamp);

		// XR support
		if (settings.m_xr_support)
		{
			using namespace openxr;
			Config cfg = Config().device(rdr.D3DDevice()).queue(rdr.ComQueue());
			m_open_xr = CreateInstance(cfg);
		}
	}

	// Access the renderer manager classes
	ID3D12Device4* Window::d3d() const
	{
		return rdr().d3d();
	}
	Renderer& Window::rdr() const
	{
		return *m_rdr;
	}

	// Return the current DPI for this window. Use DIPtoPhysical(pt, Dpi()) for converting points
	v2 Window::Dpi() const
	{
		// Don't cache the DPI value. It can change at any point.
		#if WINVER >= 0x0605
		auto dpi = m_hwnd != nullptr ? (float)::GetDpiForWindow(m_hwnd) : (float)::GetDpiForSystem();
		return v2(dpi, dpi);
		#else
		// Support old windows by dynamically looking for the new DPI functions
		// and falling back to the GDI functions if not available.
		auto user32 = CreateStateScope(
			[=] { return ::LoadLibraryW(L"user32.dll"); },
			[=](HMODULE m) {::FreeLibrary(m); });

		// Look for the new windows functions for DPI
		auto GetDpiForWindowFunc = reinterpret_cast<UINT(far __stdcall*)(HWND)>(GetProcAddress(user32.m_state, "GetDpiForWindow"));
		auto GetDpiForSystemFunc = reinterpret_cast<UINT(far __stdcall*)()>(GetProcAddress(user32.m_state, "GetDpiForSystem"));

		if (m_hwnd != nullptr && GetDpiForWindowFunc != nullptr)
		{
			auto dpi = (float)GetDpiForWindowFunc(m_hwnd);
			return v2(dpi, dpi);
		}
		if (GetDpiForSystemFunc != nullptr)
		{
			auto dpi = (float)GetDpiForSystemFunc();
			return v2(dpi, dpi);
		}

		gdi::Graphics g(m_hwnd);
		auto dpi = v2(g.GetDpiX(), g.GetDpiY());
		return dpi;
		//auto desktop_dc = CreateStateScope(
		//	[&] { return g.GetHDC(); },
		//	[&](HDC dc) { g.ReleaseHDC(dc); });
		//
		//auto logical_screen_height  = GetDeviceCaps(desktop_dc.m_state, VERTRES);
		//auto physical_screen_height = GetDeviceCaps(desktop_dc.m_state, DESKTOPVERTRES);
		//if (logical_screen_height  != 0 && physical_screen_height != 0)
		//	dpi = physical_screen_height * 96.0f / logical_screen_height;
		//else
		//	dpi = 96.0f;
		#endif
	}

	// The current swap chain back buffer index
	int Window::BBIndex() const
	{
		return m_swap_chain != nullptr ? m_swap_chain->GetCurrentBackBufferIndex() : m_bb_index;
	}
	int Window::BBCount() const
	{
		return s_cast<int>(m_swap_bb.size());
	}

	// The number of times 'RenderFrame' has been called
	int64_t Window::FrameNumber() const
	{
		return m_frame_number;
	}

	// Get/Set the window background colour / clear value
	Colour Window::BkgdColour() const
	{
		return Colour(m_rt_props.Color);
	}
	void Window::BkgdColour(Colour const& colour)
	{
		if (BkgdColour() == colour)
			return;

		m_rt_props.Color[0] = colour.r;
		m_rt_props.Color[1] = colour.g;
		m_rt_props.Color[2] = colour.b;
		m_rt_props.Color[3] = colour.a;

		// Need to recreate the MSAA render target because the clear colour has changed
		if (auto& bb = m_msaa_bb; true)
		{
			// Flush any GPU commands that are still in flight
			auto queue = rdr().GfxQueue();
			m_gsync.AddSyncPoint(queue);
			m_gsync.Wait();

			auto size = m_msaa_bb.rt_size();
			bb = CreateRenderTarget(size, bb.m_multisamp, m_rt_props, m_ds_props);
		}
	}

	// Get/Set the size of the swap chain back buffer (basically the window size in pixels)
	iv2 Window::BackBufferSize() const
	{
		return BBCount() != 0 ? m_swap_bb[BBIndex()].rt_size() : iv2::Zero();
	}
	void Window::BackBufferSize(iv2 size, bool force, MultiSamp const* multisamp)
	{
		// Notes:
		//  - Resizing normally recreates the MSAA target and the swap chain targets.
		//    If a custom swap chain is used however, then only the MSAA target is recreated.
		//    It's up to the caller to ensure the custom swap chains are the correct size.
		if (size.x <= 0 || size.y <= 0)
			throw std::runtime_error("Back buffer size must be greater than zero");

		// No-op if not a resize
		if (!force && All(BackBufferSize() == size))
			return;

		// A recreated target contains no submitted frame yet.
		m_frame_output = nullptr;

		// Flush any GPU commands that are still in flight. Swap chain buffers can only be resized when nothing references them,
		// so release the references held for completed command lists.
		auto queue = rdr().GfxQueue();
		m_gsync.AddSyncPoint(queue);
		m_gsync.Wait();
		m_cmd_alloc_pool.Sweep();

		for (auto& bb : m_swap_bb)
		{
			bb.Release(*this);
		}

		// Swap chain render targets
		if (m_swap_chain != nullptr)
		{
			CreateSwapChain(size);
		}

		RecreateViewTargets(size, multisamp);
	}

	// Recreate the targets that each view renders into, for an output of 'bb_size'. The output (swap chain) buffers are not changed.
	// GPU work referencing the old targets must have completed before calling this.
	void Window::RecreateViewTargets(iv2 bb_size, MultiSamp const* multisamp)
	{
		// Release the view-sized targets
		if (auto& bb = m_msaa_bb; true)
		{
			bb.Release(*this);
		}
		if (auto& bb = m_view_bb; true)
		{
			bb.Release(*this);
		}

		// The resolved-depth copy is sized to the view target, so it is dropped here and recreated
		// on demand by the next pass that needs it.
		if (m_resolved_depth != nullptr)
		{
			m_resolved_depth = nullptr;
			m_resolved_depth_size = iv2{};
			m_resolved_depth_format = DXGI_FORMAT_UNKNOWN;
		}

		// The view render targets. Every view renders into these at the same size, one view after another.
		auto rt_size = RenderTargetSize(bb_size);
		if (auto& bb = m_msaa_bb; true)
		{
			multisamp = multisamp != nullptr ? multisamp : &bb.m_multisamp;
			bb = CreateRenderTarget(rt_size, *multisamp, m_rt_props, m_ds_props);
			m_alpha_kbuffer.Resize(rdr(), rt_size, m_rt_props, m_ds_props);
		}
		if (ViewCount() > 1)
		{
			m_view_bb = CreateViewTarget(rt_size);
		}

		// Notify subscribers that the render target size has changed.
		// Scenes use this to update viewport dimensions and scissor rects.
		BackBufferSizeChangedEventArgs args(rt_size, true);
		rdr().BackBufferSizeChanged(*this, args);
	}

	// Get/Set how the output is divided into views
	EViewLayout Window::ViewLayout() const
	{
		return m_view_layout;
	}
	void Window::ViewLayout(EViewLayout layout)
	{
		if (m_view_layout == layout)
			return;

		// The view targets depend on the layout, but the output buffers do not. Keeping the output buffers matters when they are
		// supplied by the caller (see 'CustomSwapChain'), because the window cannot recreate those itself.
		m_view_layout = layout;
		if (auto size = BackBufferSize(); size.x > 0 && size.y > 0)
		{
			// The last submitted frame may borrow a view target, and the GPU may still reference the targets being replaced
			m_frame_output = nullptr;
			m_gsync.AddSyncPoint(rdr().GfxQueue());
			m_gsync.Wait();
			m_cmd_alloc_pool.Sweep();

			RecreateViewTargets(size, nullptr);
		}

		// A presented swap chain may be idle (occluded test presents only), so force a real present of the new layout
		m_idle = false;
	}

	// The number of views that each frame records
	int Window::ViewCount() const
	{
		switch (m_view_layout)
		{
			case EViewLayout::Mono: return 1;
			case EViewLayout::SideBySide: return 2;
			default: throw std::runtime_error("Unknown view layout");
		}
	}

	// The size of the target that each view is rendered into
	iv2 Window::RenderTargetSize() const
	{
		return RenderTargetSize(BackBufferSize());
	}
	iv2 Window::RenderTargetSize(iv2 bb_size) const
	{
		switch (m_view_layout)
		{
			case EViewLayout::Mono:
			{
				return bb_size;
			}
			case EViewLayout::SideBySide:
			{
				// Each half rounds down. An odd output width leaves its last column uncovered, which is cleared to the background colour.
				return iv2{ std::max(1, bb_size.x / 2), bb_size.y };
			}
			default:
			{
				throw std::runtime_error("Unknown view layout");
			}
		}
	}

	// The position of 'view' within the output
	iv2 Window::ViewOffset(int view) const
	{
		switch (m_view_layout)
		{
			case EViewLayout::Mono:
			{
				return iv2::Zero();
			}
			case EViewLayout::SideBySide:
			{
				return iv2{ view * RenderTargetSize().x, 0 };
			}
			default:
			{
				throw std::runtime_error("Unknown view layout");
			}
		}
	}

	// An auto-reset event that is signalled when the next NewFrame will not block
	HANDLE Window::FrameReadyEvent() const
	{
		return m_frame_ready;
	}

	// The host time the latest NewFrame spent blocked waiting for its back buffer
	double Window::FrameWaitSeconds() const
	{
		return m_frame_wait_s;
	}

	// Get/Set whether the swap chain owns an output in DXGI exclusive fullscreen mode
	bool Window::FullScreen() const
	{
		if (m_swap_chain == nullptr)
			return false;

		auto fullscreen = BOOL{};
		Check(m_swap_chain->GetFullscreenState(&fullscreen, nullptr));
		return fullscreen != FALSE;
	}
	void Window::FullScreen(bool fullscreen)
	{
		if (m_swap_chain == nullptr)
		{
			if (fullscreen)
				throw std::runtime_error("An off-screen window cannot enter exclusive fullscreen mode");

			return;
		}
		if (FullScreen() == fullscreen)
			return;

		Check(m_swap_chain->SetFullscreenState(fullscreen ? TRUE : FALSE, nullptr));

		// Flip-model swap chains require ResizeBuffers after every fullscreen transition, even when the buffer dimensions do not change.
		BackBufferSize(BackBufferSize(), true);
		m_idle = false;
	}

	// Get/Set the multi sampling used.
	MultiSamp Window::MultiSampling() const
	{
		return m_msaa_bb.m_multisamp;
	}
	void Window::MultiSampling(MultiSamp ms)
	{
		if (MultiSampling() == ms)
			return;

		// Check feature support
		auto const& features = rdr().Features();
		ms.ScaleQualityLevel(d3d(), m_rt_props.Format);
		ms.ScaleQualityLevel(d3d(), m_ds_props.Format);
		if (ms.Count != 1 && !features.Format(m_rt_props.Format).Check(D3D12_FORMAT_SUPPORT1_RENDER_TARGET | D3D12_FORMAT_SUPPORT1_MULTISAMPLE_RESOLVE | D3D12_FORMAT_SUPPORT1_MULTISAMPLE_RENDERTARGET))
			Check(false, "Device does not support MSAA for requested render target format");
		if (ms.Count != 1 && !features.Format(m_ds_props.Format).Check(D3D12_FORMAT_SUPPORT1_DEPTH_STENCIL | D3D12_FORMAT_SUPPORT1_MULTISAMPLE_RENDERTARGET))
			Check(false, "Device does not support MSAA for requested depth stencil format");

		auto queue = rdr().GfxQueue();
		auto size = RenderTargetSize();

		// Flush any GPU commands that are still in flight
		m_gsync.AddSyncPoint(queue);
		m_gsync.Wait();

		// Release the MSAA render target and depth stencil
		if (auto& bb = m_msaa_bb; true)
		{
			bb.Release(*this);
		}

		// Create MSAA render target
		if (auto& bb = m_msaa_bb; true)
		{
			bb = CreateRenderTarget(size, ms, m_rt_props, m_ds_props);
		}
	}

	// Replace the swap chain buffers with new ones
	void Window::CustomSwapChain(std::span<BackBuffer> back_buffers)
	{
		m_frame_output = nullptr;
		auto old_size = BackBufferSize();

		// Release references to swap chain resources
		for (auto& bb : m_swap_bb)
		{
			bb.m_render_target = nullptr;
			bb.m_depth_stencil = nullptr;
			bb.m_d2d_target = nullptr;
		}

		// Need to resize the back buffer before assigning the custom swap chain
		// because resizing may release the current swap chain buffers (if the size is different).
		if (!back_buffers.empty())
		{
			auto new_size = back_buffers[0].rt_size();
			BackBufferSize(new_size, false);
		}

		// Copy the provided swap chain buffers
		m_swap_bb.resize(back_buffers.size());
		for (int i = 0; i != isize(m_swap_bb); ++i)
		{
			m_swap_bb[i] = back_buffers[i];
		}

		// Make sure the swap chain buffer index is within range
		if (!m_swap_bb.empty())
		{
			m_bb_index %= m_swap_bb.size();
		}
	}
	void Window::CustomSwapChain(std::span<Texture2D*> back_buffers)
	{
		std::vector<BackBuffer> bb(back_buffers.size());
		for (int i = 0; i != isize(back_buffers); ++i)
			bb[i] = BackBuffer(*this, MultiSamp(1, 0), back_buffers[i], nullptr);

		CustomSwapChain(bb);
	}

	// Start rendering a new frame. Returns an object that scenes can render into
	Frame& Window::NewFrame(std::initializer_list<Scene const*> scenes)
	{
		m_frame_output = nullptr;
		m_draw_counts = {};
		++m_frame_number;

		// Release skinned geometry that no window has drawn recently
		rdr().SkinnedGeometry().NewFrame();

		// The swap chain buffer that this frame is output to
		auto& bb_swap = BBCount() != 0 ? m_swap_bb[BBIndex()] : BackBuffer::Null();

		// Ensure the back buffer is available for rendering. The swap chain buffer's sync point bounds the number of frames in flight to the
		// buffer count. The MSAA target is shared by every frame, but all frames run in order on the graphics queue, so the CPU only waits
		// for it when there is no swap chain buffer to bound the frames in flight. Time the wait so callers can separate it from CPU work.
		auto wait_start = std::chrono::steady_clock::now();
		if (bb_swap.m_render_target != nullptr)
			m_gsync.Wait(bb_swap.m_sync_point);
		else
			m_gsync.Wait(m_msaa_bb.m_sync_point);

		m_frame_wait_s = seconds_t(std::chrono::steady_clock::now() - wait_start).count();

		// Bind D2D to the current swap chain render target
		if (AllSet(m_swap_chain_flags, DXGI_SWAP_CHAIN_FLAG_GDI_COMPATIBLE))
			m_d2d_dc->SetTarget(bb_swap.m_d2d_target.get());

		// Start recording the first view
		BeginView(0, scenes);
		return m_frame;
	}

	// Submit the recorded view and start recording the next view of the same frame
	Frame& Window::NextView(Frame& frame, std::initializer_list<Scene const*> scenes)
	{
		// Views are recorded in order into the window's frame
		assert(&frame == &m_frame && frame.m_view + 1 < ViewCount());
		SubmitView(frame);

		// Command allocators handed out from here on belong to the next view, so give them a later sync point than the submitted view's
		m_gsync.AddSyncPoint(rdr().GfxQueue());
		BeginView(frame.m_view + 1, scenes);
		return m_frame;
	}

	// Start recording 'view' of the current frame
	void Window::BeginView(int view, std::initializer_list<Scene const*> scenes)
	{
		// With one view, the scene is resolved straight into the swap chain buffer. With more, each view is resolved
		// into the view target, which SubmitView copies into the view's part of the swap chain buffer.
		auto& bb_main = m_msaa_bb;
		auto& bb_post =
			ViewCount() > 1 ? m_view_bb :
			BBCount() != 0 ? m_swap_bb[BBIndex()] :
			BackBuffer::Null();

		#if PR_DBG_RDR
		if (bb_post.m_render_target != nullptr)
		{
			// Check the back buffer and render target are the expected size
			auto rt_desc = bb_main.m_render_target->GetDesc();
			auto pt_desc = bb_post.m_render_target->GetDesc();
			assert(rt_desc.Width == pt_desc.Width && rt_desc.Height == pt_desc.Height);
		}
		#endif

		// Each view records its own depth resolve, since each view has its own depth content
		m_resolved_depth_frame = -1;

		// All contributing scenes share one set of sorted layers, including ones drawn before the reflecting scene.
		auto collect_reflections = rdr().RayTracing().Available() && std::ranges::any_of(scenes, [](Scene const* scene)
		{
			// Update handlers can replace render steps after the view starts. Preserve payloads if the final configuration is not yet known.
			return scene->OnUpdateScene || scene->RayTracedReflections();
		});
		m_alpha_kbuffer.SetReflectionAttributes(rdr(), collect_reflections);

		// Create the frame object to be passed to the scenes
		m_frame.Reset(bb_main, bb_post, view);
		auto vp = Viewport(bb_main.rt_size());
		auto scissor = vp.m_clip[0];

		auto heaps = { m_heap_view.get() };
		m_frame.m_prepare.SetDescriptorHeaps({ heaps.begin(), heaps.size() });
		m_frame.m_resolve.SetDescriptorHeaps({ heaps.begin(), heaps.size() });
		m_frame.m_composite.SetDescriptorHeaps({ heaps.begin(), heaps.size() });
		m_frame.m_final_overlay.SetDescriptorHeaps({ heaps.begin(), heaps.size() });
		m_frame.m_present.SetDescriptorHeaps({ heaps.begin(), heaps.size() });

		// Prepare
		if (bb_main.m_render_target != nullptr && bb_post.m_render_target != nullptr)
		{
			// The MSAA render target goes to the 'render target' state
			BarrierBatch bb(m_frame.m_prepare);
			bb.Transition(bb_main.m_render_target.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
			bb.Transition(bb_post.m_render_target.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
			bb.Commit();

			m_frame.m_prepare.ClearRenderTargetView(bb_main.m_rtv, bb_main.rt_clear());
			m_frame.m_prepare.ClearDepthStencilView(bb_main.m_dsv, D3D12_CLEAR_FLAG_DEPTH | D3D12_CLEAR_FLAG_STENCIL, bb_main.ds_depth(), bb_main.ds_stencil());
			m_alpha_kbuffer.Clear(m_frame.m_prepare, m_heap_view);
		}
		else if (bb_main.m_render_target != nullptr)
		{
			// The MSAA render target goes to the 'resolve source' state
			BarrierBatch bb(m_frame.m_prepare);
			bb.Transition(bb_main.m_render_target.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
			bb.Commit();
		}

		// Resolve
		if (bb_main.m_render_target != nullptr && bb_post.m_render_target != nullptr)
		{
			if (bb_main.m_multisamp.Count > 1)
			{
				// Resolve the MSAA render target into the swap chain render target
				BarrierBatch bb(m_frame.m_resolve);
				bb.Transition(bb_main.m_render_target.get(), D3D12_RESOURCE_STATE_RESOLVE_SOURCE);
				bb.Transition(bb_post.m_render_target.get(), D3D12_RESOURCE_STATE_RESOLVE_DEST);
				bb.Commit();

				// Resolve the MSAA render target into the swap chain render target
				m_frame.m_resolve.ResolveSubresource(bb_post.m_render_target.get(), bb_main.m_render_target.get(), m_rt_props.Format);
				m_alpha_kbuffer.CopyOpaqueBuffer(m_frame.m_resolve, bb_main.m_render_target.get(), m_rt_props.Format, true);

				// Each phase restores the swap target's declared boundary state, which is its default resource state.
				bb.Transition(bb_post.m_render_target.get(), DefaultResState(bb_post.m_render_target.get()));
				bb.Transition(bb_main.m_render_target.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb.Commit();
			}
			else
			{
				// Copy the MSAA render target into the swap chain render target
				BarrierBatch bb(m_frame.m_resolve);
				bb.Transition(bb_main.m_render_target.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
				bb.Transition(bb_post.m_render_target.get(), D3D12_RESOURCE_STATE_COPY_DEST);
				bb.Commit();

				m_frame.m_resolve.CopyResource(bb_post.m_render_target.get(), bb_main.m_render_target.get());
				m_alpha_kbuffer.CopyOpaqueBuffer(m_frame.m_resolve, bb_main.m_render_target.get(), m_rt_props.Format, false);

				// Each phase restores the swap target's declared boundary state, which is its default resource state.
				bb.Transition(bb_post.m_render_target.get(), DefaultResState(bb_post.m_render_target.get()));
				bb.Transition(bb_main.m_render_target.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb.Commit();
			}
		}

		// Composite transparent scene content before any final overlay.
		if (bb_post.m_render_target != nullptr)
			m_alpha_kbuffer.ResolveAlpha(m_frame.m_composite, m_heap_view, bb_post, vp, scissor, m_dither_amount);
	}

	// Copy the recorded view into its part of the output, then execute the frame's command lists
	void Window::SubmitView(Frame& frame)
	{
		// Copy a view that was rendered into the view target into its part of the swap chain buffer. Both resources return to
		// their boundary state (their default resource state), so the next view, and the frame's presentation, see them as before.
		auto& bb_swap = BBCount() != 0 ? m_swap_bb[BBIndex()] : BackBuffer::Null();
		if (ViewCount() > 1 && bb_swap.m_render_target != nullptr && m_view_bb.m_render_target != nullptr)
		{
			auto swap_rt = bb_swap.m_render_target.get();
			auto view_rt = m_view_bb.m_render_target.get();
			auto out_size = bb_swap.rt_size();
			auto view_size = m_view_bb.rt_size();
			auto offset = ViewOffset(frame.m_view);
			BarrierBatch bb(frame.m_present);

			// Output pixels that no view covers (e.g. the last column of an odd width) show the background colour
			if (frame.m_view == 0 && (out_size.x != view_size.x * ViewCount() || out_size.y != view_size.y))
			{
				bb.Transition(swap_rt, D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb.Commit();

				frame.m_present.ClearRenderTargetView(bb_swap.m_rtv, m_rt_props.Color);
			}

			// Copy the view into place
			bb.Transition(view_rt, D3D12_RESOURCE_STATE_COPY_SOURCE);
			bb.Transition(swap_rt, D3D12_RESOURCE_STATE_COPY_DEST);
			bb.Commit();

			auto src = D3D12_TEXTURE_COPY_LOCATION{ .pResource = view_rt, .Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX, .SubresourceIndex = 0 };
			auto dst = D3D12_TEXTURE_COPY_LOCATION{ .pResource = swap_rt, .Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX, .SubresourceIndex = 0 };
			auto box = D3D12_BOX{ .left = 0, .top = 0, .front = 0, .right = s_cast<UINT>(view_size.x), .bottom = s_cast<UINT>(view_size.y), .back = 1 };
			frame.m_present.CopyTextureRegion(&dst, s_cast<UINT>(offset.x), s_cast<UINT>(offset.y), 0, &src, &box);

			bb.Transition(view_rt, DefaultResState(view_rt));
			bb.Transition(swap_rt, DefaultResState(swap_rt));
			bb.Commit();
		}

		frame.m_prepare.Close();
		frame.m_world_depth.Close();
		frame.m_resolve.Close();
		frame.m_composite.Close();
		frame.m_depth_resolve.Close();
		frame.m_post_effects.Close();
		frame.m_world_overlay.Close();
		frame.m_final_overlay.Close();
		frame.m_present.Close();

		#if PR_PIX_ENABLED
		static bool capture = false;
		::pr::compute::pix::CaptureScope pix_capture("E:/Dump/PIXCaptures/View3d.wpix", capture);
		capture = false;
		#endif

		// Submit the command lists to the GPU. World-depth work is scene-adjacent so it runs
		// against the multi-sampled target before the resolve; the depth resolve runs after all
		// scene depth writes (including post-processing) so the copy it produces is complete;
		// post effects then read the composited colour and resolved depth; and world overlays
		// run after the scene output is final but before screen-space overlays, which stay
		// strictly last.
		rdr().ExecuteGfxCommandLists({
			frame.m_prepare,
			frame.m_main,
			frame.m_world_depth,
			frame.m_resolve,
			frame.m_post,
			frame.m_composite,
			frame.m_depth_resolve,
			frame.m_post_effects,
			frame.m_world_overlay,
			frame.m_final_overlay,
			frame.m_present,
		});
	}

	// Present the frame to the display
	void Window::Present(Frame& frame, EGpuFlush flush, bool display)
	{
		// Be careful that you never have the message-pump thread wait on the render thread.
		// For instance, calling IDXGISwapChain1::Present1 (from the render thread) may cause
		// the render thread to wait on the message-pump thread. When a mode change occurs,
		// this scenario is possible if Present1 calls ::SetWindowPos() or ::SetWindowStyle()
		// and either of these methods call ::SendMessage(). In this scenario, if the message-pump
		// thread has a critical section guarding it or if the render thread is blocked, then the
		// two threads will deadlock.
		if (flush == EGpuFlush::DontFlush)
			return;

		// Every view must be recorded before the frame is output
		assert(&frame == &m_frame && frame.m_view + 1 == ViewCount());

		// DXGI advances its slot on Present, so retain the target identity before submitting this frame.
		auto frame_output = BBCount() != 0 ? &m_swap_bb[BBIndex()] : nullptr;

		// Submit the last view
		SubmitView(frame);

		// Present with the debug swap chain so that graphics debugging detects a frame
		if (m_swap_chain_dbg != nullptr && display)
			m_swap_chain_dbg->Present(m_vsync, 0);

		// If there is no swap chain, then we must be using a custom swap chain. They can handle their own presentation.
		// A hidden frame is not presented, so the next frame renders over the same back buffer.
		if (m_swap_chain != nullptr && display)
		{
			// Render to the display
			// IDXGISwapChain1::Present1 will inform you if your output window is entirely occluded via DXGI_STATUS_OCCLUDED.
			// When this occurs, we recommended that your application go into standby mode (by calling IDXGISwapChain1::Present1
			// with DXGI_PRESENT_TEST) since resources used to render the frame are wasted. Using DXGI_PRESENT_TEST will prevent
			// any data from being presented while still performing the occlusion check. Once IDXGISwapChain1::Present1 returns
			// S_OK, you should exit standby mode; do not use the return code to switch to standby mode as doing so can leave
			// the swap chain unable to relinquish full-screen mode.
			// ^^ This means: Don't use calls to Present(?, DXGI_PRESENT_TEST) to test if the window is occluded,
			// only use it after Present() has returned DXGI_STATUS_OCCLUDED.
			auto res = m_swap_chain->Present(m_vsync, m_idle ? DXGI_PRESENT_TEST : 0);
			switch (res)
			{
				case S_OK:
				{
					m_idle = false;
					break;
				}
				case DXGI_STATUS_OCCLUDED:
				{
					// This happens when the window is not visible on-screen, the app should go into idle mode
					m_idle = true;
					break;
				}
				case DXGI_STATUS_MODE_CHANGED:
				case DXGI_STATUS_MODE_CHANGE_IN_PROGRESS:
				{
					// Fullscreen transitions can make one presentation invisible while DXGI and the window's resize messages converge.
					m_idle = false;
					break;
				}
				case DXGI_ERROR_DEVICE_RESET:
				{
					// The device failed due to a badly formed command. This is a run-time issue;
					// The application should destroy and recreate the device.
					Check(DXGI_ERROR_DEVICE_RESET, "Graphics adapter reset");
				}
				case DXGI_ERROR_DEVICE_REMOVED:
				{
					// This happens in situations like, laptop undocked, or remote desktop connect etc.
					// We'll just throw so the app can shutdown/reset/whatever
					Check(rdr().D3DDevice()->GetDeviceRemovedReason(), "Graphics adapter no longer available");
				}
				default:
				{
					throw std::runtime_error(FmtS("Unexpected result from SwapChain::Present: 0x%08X", static_cast<unsigned>(res)));
				}
			}
		}

		// Set the next sync point for the swap chain back buffer. Only a displayed frame advances to the next back buffer.
		auto sync_point = m_gsync.AddSyncPoint(rdr().GfxQueue());
		frame.bb_main().m_sync_point = sync_point;
		frame.bb_post().m_sync_point = sync_point;
		if (frame_output != nullptr)
			frame_output->m_sync_point = sync_point;

		m_frame_output = frame_output;
		if (display)
			++m_bb_index %= BBCount();

		// Signal the frame-ready event once the GPU releases the back buffer that the next NewFrame waits for.
		// Clear any earlier signal first. A frame rendered without waiting for the event (e.g. a caller's timeout fallback) leaves the previous
		// notification's signal unconsumed, and that stale signal would otherwise release every later frame one buffer early, so NewFrame blocks.
		auto& bb_next_post = BBCount() != 0 ? m_swap_bb[BBIndex()] : BackBuffer::Null();
		auto& bb_next = bb_next_post.m_render_target != nullptr ? bb_next_post : m_msaa_bb;
		::ResetEvent(m_frame_ready);
		m_gsync.NotifyOnCompletion(bb_next.m_sync_point, m_frame_ready);

		// Signal the renderer's deferred-deletion fence on the same queue
		rdr().AddDeferredSyncPoint();

		if (flush == EGpuFlush::Block)
			m_gsync.Wait();
	}

	// Wait for the GPU to finish rendering the current frame. Use before shutdown
	void Window::WaitForGpu()
	{
		m_gsync.Wait();
	}

	// Borrow the final colour target from the last submitted frame, not the next swap-chain slot.
	BackBuffer& Window::FrameOutput()
	{
		if (m_frame_output == nullptr)
			throw std::runtime_error("No submitted frame output is available");

		return *m_frame_output;
	}

	// Create the MSAA render target and depth stencil
	BackBuffer Window::CreateRenderTarget(iv2 size, MultiSamp ms, ClearValue rt_clear, ClearValue ds_clear)
	{
		auto device = rdr().D3DDevice();

		BackBuffer bb(*this, ms);

		// Render target
		{
			// The optimised clear describes the view that receives the linear colour, not the storage format used for resolves.
			auto const rtv_format = ::pr::compute::ToSRGB(rt_clear.Format);
			ResDesc rtdesc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, rt_clear.Format }, 1U, EUsage::RenderTarget)
				.multisamp(ms)
				.clear(rtv_format, Colour(rt_clear.Color));
			assert(rtdesc.Check());
			Check(device->CreateCommittedResource(
				&HeapProps::Default(), D3D12_HEAP_FLAG_NONE, &rtdesc, D3D12_RESOURCE_STATE_RENDER_TARGET,
				&*rtdesc.ClearValue, __uuidof(ID3D12Resource), (void**)bb.m_render_target.address_of()));
			DefaultResState(bb.m_render_target.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
			DebugName(bb.m_render_target, "RenderTarget");
			PR_GPU_MEMORY_TRACK(bb.m_render_target.get(), "Render targets");

			// Save the pointer to where the RTV descriptor will be stored
			D3D12_CPU_DESCRIPTOR_HANDLE rtv_handle = m_rtv_heap->GetCPUDescriptorHandleForHeapStart();
			auto rtv_size = s_cast<int64_t>(device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV));
			rtv_handle.ptr += s_cast<size_t>(HeapIdxMsaaRtv * rtv_size);
			bb.m_rtv = rtv_handle;

			// Create RTV for the MSAA render target. Promote to the sRGB sibling (if one exists) so the GPU performs the
			// linear -> sRGB gamma encode automatically when shaders write to the RTV. The MSAA resource stays UNORM so
			// it can be resolved into the UNORM swap-chain buffer with a UNORM resolve format.
			auto rtvdesc = D3D12_RENDER_TARGET_VIEW_DESC{
				.Format = rtv_format,
				.ViewDimension = D3D12_RTV_DIMENSION_TEXTURE2DMS,
			};
			device->CreateRenderTargetView(bb.m_render_target.get(), &rtvdesc, bb.m_rtv);
		}

		// Depth stencil
		{
			ResDesc dsdesc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, DepthResourceFormat(ds_clear.Format) }, 1U, EUsage::DepthStencil)
				.multisamp(ms)
				.clear(ds_clear);
			assert(dsdesc.Check());
			Check(device->CreateCommittedResource(
				&HeapProps::Default(), D3D12_HEAP_FLAG_NONE, &dsdesc, D3D12_RESOURCE_STATE_DEPTH_WRITE,
				&*dsdesc.ClearValue, __uuidof(ID3D12Resource), (void**)bb.m_depth_stencil.address_of()));
			DefaultResState(bb.m_depth_stencil.get(), D3D12_RESOURCE_STATE_DEPTH_WRITE);
			DebugName(bb.m_depth_stencil, "DepthStencil");
			PR_GPU_MEMORY_TRACK(bb.m_depth_stencil.get(), "Depth stencils");

			// Save the pointer to where the DSV descriptor will be stored
			D3D12_CPU_DESCRIPTOR_HANDLE dsv_handle = m_dsv_heap->GetCPUDescriptorHandleForHeapStart();
			auto dsv_size = s_cast<int64_t>(device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_DSV));
			dsv_handle.ptr += s_cast<size_t>(HeapIdxMsaaDsv * dsv_size);
			bb.m_dsv = dsv_handle;

			// Create the DSV for the MSAA depth stencil
			auto dsvdesc = D3D12_DEPTH_STENCIL_VIEW_DESC{
				.Format = m_ds_props.Format,
				.ViewDimension = D3D12_DSV_DIMENSION_TEXTURE2DMS,
			};
			device->CreateDepthStencilView(bb.m_depth_stencil.get(), &dsvdesc, bb.m_dsv);

			// Create the SRV for the MSAA depth stencil
			auto srvdesc = D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DepthSrvFormat(m_ds_props.Format),
				.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2DMS,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
			};
			ResourceStore::Access store(rdr());
			bb.m_depth_srv = store.Descriptors().Create(bb.m_depth_stencil.get(), srvdesc);
		}

		return bb;
	}

	// Create the 1x target that a view is resolved into before it is copied into the output
	BackBuffer Window::CreateViewTarget(iv2 size)
	{
		auto device = rdr().D3DDevice();

		// The view target stands in for a swap chain buffer, so it has the same format and the same PRESENT boundary state
		BackBuffer bb(*this, MultiSamp{ 1, 0 });
		ResDesc rtdesc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, m_rt_props.Format }, 1U, EUsage::RenderTarget);
		assert(rtdesc.Check());
		Check(device->CreateCommittedResource(
			&HeapProps::Default(), D3D12_HEAP_FLAG_NONE, &rtdesc, D3D12_RESOURCE_STATE_PRESENT,
			nullptr, __uuidof(ID3D12Resource), (void**)bb.m_render_target.address_of()));
		DefaultResState(bb.m_render_target.get(), D3D12_RESOURCE_STATE_PRESENT);
		DebugName(bb.m_render_target, "ViewTarget");
		PR_GPU_MEMORY_TRACK(bb.m_render_target.get(), "View targets");
		bb.m_sync_point = m_gsync.CompletedSyncPoint();

		// Create the RTV as the sRGB sibling, matching the swap chain RTVs
		D3D12_CPU_DESCRIPTOR_HANDLE rtv_handle = m_rtv_heap->GetCPUDescriptorHandleForHeapStart();
		auto rtv_size = s_cast<int64_t>(device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV));
		rtv_handle.ptr += s_cast<size_t>(HeapIdxViewRtv * rtv_size);
		bb.m_rtv = rtv_handle;
		bb.m_dsv = {};

		auto rtvdesc = D3D12_RENDER_TARGET_VIEW_DESC{ .Format = ::pr::compute::ToSRGB(m_rt_props.Format), .ViewDimension = D3D12_RTV_DIMENSION_TEXTURE2D };
		device->CreateRenderTargetView(bb.m_render_target.get(), &rtvdesc, bb.m_rtv);
		return bb;
	}

	// A single-sample, read-only copy of 'bb's depth buffer, owned by this window.
	ID3D12Resource* Window::ResolvedDepth(BackBuffer const& bb)
	{
		if (bb.m_depth_stencil == nullptr)
			return nullptr;

		auto desc = bb.m_depth_stencil->GetDesc();
		auto size = iv2{ s_cast<int>(desc.Width), s_cast<int>(desc.Height) };

		// Reuse the existing resource whenever it still matches the source; a mismatch can only
		// arise from a resize or a depth-format change, both of which are rare.
		if (m_resolved_depth != nullptr && All(m_resolved_depth_size == size) && m_resolved_depth_format == m_ds_props.Format)
			return m_resolved_depth.get();

		if (m_resolved_depth != nullptr)
		{
			m_resolved_depth = nullptr;
		}

		// Created with the same typeless resource format as the source depth buffer, so a
		// multi-sample resolve into it is always format-compatible, but single-sampled and without
		// the depth-stencil flag so it can be sampled as an ordinary texture.
		auto device = rdr().D3DDevice();
		ResDesc rddesc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, DepthResourceFormat(m_ds_props.Format) }, 1U, EUsage::Default)
			.multisamp(MultiSamp{ 1, 0 });
		assert(rddesc.Check());
		Check(device->CreateCommittedResource(
			&HeapProps::Default(), D3D12_HEAP_FLAG_NONE, &rddesc, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,
			nullptr, __uuidof(ID3D12Resource), (void**)m_resolved_depth.address_of()));
		DefaultResState(m_resolved_depth.get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
		DebugName(m_resolved_depth, "ResolvedDepth");
		PR_GPU_MEMORY_TRACK(m_resolved_depth.get(), "Resolved depth");

		m_resolved_depth_size = size;
		m_resolved_depth_format = m_ds_props.Format;
		return m_resolved_depth.get();
	}

	// The single-sample R-typed format a shader resource view of ResolvedDepth must use.
	DXGI_FORMAT Window::ResolvedDepthSrvFormat() const
	{
		return DepthSrvFormat(m_ds_props.Format);
	}

	// Record the resolve/copy of 'bb's depth buffer into the window's resolved-depth resource.
	void Window::RecordDepthResolve(GfxCmdList& cmd_list, BackBuffer const& bb)
	{
		// Several consumers may request the depth copy; the first request in a frame records it.
		if (m_resolved_depth_frame == m_frame_number)
			return;

		auto dst = ResolvedDepth(bb);
		if (dst == nullptr)
			return;

		m_resolved_depth_frame = m_frame_number;
		// D3DPtr propagates const from the back buffer reference, but the transfer does not modify the
		// source depth buffer's identity, only its contents' visibility to the copy engine.
		auto src = const_cast<ID3D12Resource*>(bb.m_depth_stencil.get());
		auto srv_format = ResolvedDepthSrvFormat();

		// Both resources are moved out of their declared boundary states for the transfer and back
		// again afterwards, so every other phase observes them exactly as before.
		BarrierBatch bb_transfer(cmd_list);
		bb_transfer.Transition(src, bb.m_multisamp.Count > 1 ? D3D12_RESOURCE_STATE_RESOLVE_SOURCE : D3D12_RESOURCE_STATE_COPY_SOURCE);
		bb_transfer.Transition(dst, bb.m_multisamp.Count > 1 ? D3D12_RESOURCE_STATE_RESOLVE_DEST : D3D12_RESOURCE_STATE_COPY_DEST);
		bb_transfer.Commit();

		if (bb.m_multisamp.Count > 1)
		{
			// MIN keeps the farthest sample under reversed depth, so a UI element only fades where every
			// sample of the pixel is occluded, which avoids shimmering along geometry silhouettes.
			D3DPtr<ID3D12GraphicsCommandList1> cmd_list1;
			Check(cmd_list.get()->QueryInterface(__uuidof(ID3D12GraphicsCommandList1), (void**)cmd_list1.address_of()));
			cmd_list1->ResolveSubresourceRegion(dst, 0, 0, 0, src, 0, nullptr, srv_format, D3D12_RESOLVE_MODE_MIN);
		}
		else
		{
			cmd_list.CopyResource(dst, src);
		}

		bb_transfer.Transition(dst, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
		bb_transfer.Transition(src, D3D12_RESOURCE_STATE_DEPTH_WRITE);
		bb_transfer.Commit();
	}

	// Create the swap chain back buffers
	void Window::CreateSwapChain(iv2 size)
	{
		auto device = rdr().D3DDevice();

		DXGI_SWAP_CHAIN_DESC scdesc = {};
		Check(m_swap_chain->GetDesc(&scdesc));
		Check(m_swap_chain->ResizeBuffers(scdesc.BufferCount, size.x, size.y, scdesc.BufferDesc.Format, scdesc.Flags));

		// Get the pointer and item size of the RTV descriptor heap.
		D3D12_CPU_DESCRIPTOR_HANDLE rtv_handle = m_rtv_heap->GetCPUDescriptorHandleForHeapStart();
		auto rtv_size = s_cast<int64_t>(device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV));
		rtv_handle.ptr += s_cast<size_t>(HeapIdxSwapRtv * rtv_size);

		m_swap_bb.resize(scdesc.BufferCount);
		for (int i = 0; i != isize(m_swap_bb); ++i)
		{
			auto& bb = m_swap_bb[i];
			bb.m_wnd = this;
			bb.m_sync_point = m_gsync.CompletedSyncPoint();

			// Get the render target resource pointer
			Check(m_swap_chain->GetBuffer(s_cast<UINT>(i), __uuidof(ID3D12Resource), (void**)bb.m_render_target.address_of()));
			DefaultResState(bb.m_render_target.get(), D3D12_RESOURCE_STATE_PRESENT);
			DebugName(bb.m_render_target, FmtS("SwapChainRT-%d", i));
			PR_GPU_MEMORY_TRACK(bb.m_render_target.get(), "Swap-chain buffers");

			// Save the pointers to where the descriptors will be stored
			bb.m_rtv = rtv_handle; rtv_handle.ptr += s_cast<size_t>(rtv_size); // one RTV for each back buffer
			bb.m_dsv = {};

			// Create RTVs for the back buffer resources. Promote to the sRGB sibling (if one exists) so the GPU performs
			// the linear -> sRGB gamma encode automatically when shaders or the post-resolve composite write to the RTV.
			// The swap-chain resource itself stays in the non-SRGB UNORM format that DXGI flip-model requires.
			auto rtvdesc = D3D12_RENDER_TARGET_VIEW_DESC{ .Format = ::pr::compute::ToSRGB(m_rt_props.Format), .ViewDimension = D3D12_RTV_DIMENSION_TEXTURE2D };
			device->CreateRenderTargetView(bb.m_render_target.get(), &rtvdesc, bb.m_rtv);

			// Re-link the D2D device context to the back buffer
			if (AllSet(m_swap_chain_flags, DXGI_SWAP_CHAIN_FLAG_GDI_COMPATIBLE))
			{
				// Direct2D needs the DXGI version of the back buffer
				D3DPtr<IDXGISurface> dxgi_back_buffer;
				Check(m_swap_chain->GetBuffer(s_cast<UINT>(i), __uuidof(IDXGISurface), (void**)dxgi_back_buffer.address_of()));

				// Create bitmap properties for the bitmap view of the back buffer
				auto bp = D2D1::BitmapProperties1(D2D1_BITMAP_OPTIONS_TARGET | D2D1_BITMAP_OPTIONS_CANNOT_DRAW, D2D1::PixelFormat(DXGI_FORMAT_B8G8R8A8_UNORM, D2D1_ALPHA_MODE_IGNORE));
				auto dpi = Dpi();
				bp.dpiX = dpi.x;
				bp.dpiY = dpi.y;

				// Wrap the back buffer as a bitmap for D2D
				Check(m_d2d_dc->CreateBitmapFromDxgiSurface(dxgi_back_buffer.get(), &bp, &bb.m_d2d_target.m_ptr));
			}
		}
	}
}

	#if 0 // todo
	// Flip the rendered scenes to the display
	void Window::Present()
	{
		// Be careful that you never have the message-pump thread wait on the render thread.
		// For instance, calling IDXGISwapChain1::Present1 (from the render thread) may cause
		// the render thread to wait on the message-pump thread. When a mode change occurs,
		// this scenario is possible if Present1 calls ::SetWindowPos() or ::SetWindowStyle()
		// and either of these methods call ::SendMessage(). In this scenario, if the message-pump
		// thread has a critical section guarding it or if the render thread is blocked, then the
		// two threads will deadlock.

		// IDXGISwapChain1::Present1 will inform you if your output window is entirely occluded via DXGI_STATUS_OCCLUDED.
		// When this occurs, we recommended that your application go into standby mode (by calling IDXGISwapChain1::Present1
		// with DXGI_PRESENT_TEST) since resources used to render the frame are wasted. Using DXGI_PRESENT_TEST will prevent
		// any data from being presented while still performing the occlusion check. Once IDXGISwapChain1::Present1 returns
		// S_OK, you should exit standby mode; do not use the return code to switch to standby mode as doing so can leave
		// the swap chain unable to relinquish full-screen mode.
		// ^^ This means: Don't use calls to Present(?, DXGI_PRESENT_TEST) to test if the window is occluded,
		// only use it after Present() has returned DXGI_STATUS_OCCLUDED.

		// Flip the back buffer after presenting
		auto do_flip = Scope([] {}, [this]
		{
			// Flip n-buffered items
			m_main_rt.flip();
			m_cmd_alloc.flip();

			// Reset (re-use) the memory associated with the next available command allocator.
			Check(m_cmd_alloc[0]->Reset());
		});

		// Present with the debug swap chain so that graphics debugging detects a frame
		if (m_swap_chain_dbg != nullptr)
			m_swap_chain_dbg->Present(m_vsync, 0);

		// If there is no swap chain, then we must be rendering to an off-screen texture.
		// In that case, flush to the graphics card
		if (m_swap_chain == nullptr)
		{
			#if 0 // todo
			Renderer::Lock lock(*m_rdr);
			auto dc = lock.ImmediateDC();

			// Flush is asynchronous so it may return before the frame has been rendered.
			// Call flush, then block until the GPU has finished processing all the commands.
			dc->Flush();
			for (;; std::this_thread::yield())
			{
				BOOL complete;
				auto res = dc->GetData(m_query.get(), &complete, sizeof(complete), static_cast<D3D11_ASYNC_GETDATA_FLAG>(0));
				if (res == S_OK) break;
				if (res == S_FALSE) continue;
				Check(res);
			}
			#endif
			return;
		}

		// Render to the display
		auto res = m_swap_chain->Present(m_vsync, m_idle ? DXGI_PRESENT_TEST : 0);
		switch (res)
		{
			case S_OK:
			{
				m_idle = false;
				break;
			}
			case DXGI_STATUS_OCCLUDED:
			{
				// This happens when the window is not visible on-screen, the app should go into idle mode
				m_idle = true;
				break;
			}
			case DXGI_ERROR_DEVICE_RESET:
			{
				// The device failed due to a badly formed command. This is a run-time issue;
				// The application should destroy and recreate the device.
				throw Exception<HRESULT>(DXGI_ERROR_DEVICE_RESET, "Graphics adapter reset");
			}
			case DXGI_ERROR_DEVICE_REMOVED:
			{
				// This happens in situations like, laptop un-docked, or remote desktop connect etc.
				// We'll just throw so the app can shutdown/reset/whatever
				Renderer::Lock lock(*m_rdr);
				throw Exception<HRESULT>(lock.D3DDevice()->GetDeviceRemovedReason(), "Graphics adapter no longer available");
			}
			default:
			{
				throw std::runtime_error("Unknown result from SwapChain::Present");
			}
		}
	}
	#endif


	#if 0 // unused
	void Window::TestRender()
	{
		Renderer::Lock lock(*m_rdr);
		auto device = lock.D3DDevice();

		// The first step in rendering is that we reset both the command allocator and command list memory.
		// You will notice here we use a pipeline that is currently NULL. This is because pipelines require
		// shaders and extra setup that we will not be covering until the next tutorial.

		// Reset (re-use) the memory associated command allocator.
		Check(m_cmd_alloc->Reset());

		// Reset the command list, use empty pipeline state for now since there are no shaders and we are just clearing the screen.
		Check(m_cmd_list->Reset(m_cmd_alloc.get(), m_pipeline_state.get()));

		// The second step is to use a resource barrier to synchronize/transition the next back buffer for rendering. We then set that as a step in the command list.

		// Record commands in the command list now.
		// Start by setting the resource barrier.
		D3D12_RESOURCE_BARRIER barrier;
		barrier.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE;
		barrier.Transition.pResource = m_main_rt[m_bb_index].get();
		barrier.Transition.StateBefore = D3D12_RESOURCE_STATE_PRESENT;
		barrier.Transition.StateAfter = D3D12_RESOURCE_STATE_RENDER_TARGET;
		barrier.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
		barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
		m_cmd_list->ResourceBarrier(1, &barrier);

		// The third step is to get the back buffer view handle and then set the back buffer as the render target.

		// Get the render target view handle for the current back buffer.
		D3D12_CPU_DESCRIPTOR_HANDLE rtv_handle = m_rtv_heap->GetCPUDescriptorHandleForHeapStart();
		rtv_handle.ptr += m_bb_index * device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV);

		// Set the back buffer as the render target.
		m_cmd_list->OMSetRenderTargets(1, &rtv_handle, false, nullptr);

		// In the fourth step we set the clear color and clear the render target using that color and submit that to the command list.

		// Then set the color to clear the window to.
		float rgba[4] = {1.0f, 1.0f, 0.0f, 1.0f};
		m_cmd_list->ClearRenderTargetView(rtv_handle, rgba, 0, nullptr);

		// And finally we then set the state of the back buffer to transition into a presenting state and store that in the command list.

		// Indicate that the back buffer will now be used to present.
		barrier.Transition.StateBefore = D3D12_RESOURCE_STATE_RENDER_TARGET;
		barrier.Transition.StateAfter = D3D12_RESOURCE_STATE_PRESENT;
		m_cmd_list->ResourceBarrier(1, &barrier);

		// Once we are done our rendering list we close the command list and then submit it to the command queue to execute that list for us.
		Check(m_cmd_list->Close());

		// Execute the list of commands.
		auto cmd_lists = {static_cast<ID3D12CommandList*>(m_cmd_list.get())};
		lock.CmdQueue()->ExecuteCommandLists(1, cmd_lists.begin());

		// We then call the swap chain to present the rendered frame to the screen.

		// Finally present the back buffer to the screen since rendering is complete.
		Check(m_swap_chain->Present(m_vsync, 0));

		// Then we setup the fence to synchronize and let us know when the GPU is complete rendering.
		// For this tutorial we just wait infinitely until it's done this single command list.
		// However you can get optimisations by doing other processing while waiting for the GPU to finish.

		// Add a sync point, and wait
		m_gsync_sync.AddSyncPoint(lock.CmdQueue());
		m_gsync_sync.Wait();

		// For the next frame swap to the other back buffer using the alternating index.

		// Alternate the back buffer index back and forth between 0 and 1 each frame.
		m_bb_index = (m_bb_index + 1) % m_bb_count;
	}
	#endif
