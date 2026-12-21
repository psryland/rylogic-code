//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/main/frame.h"
#include "pr/view3d-12/openxr/openxr.h"
#include "pr/view3d-12/render/back_buffer.h"
#include "pr/view3d-12/render/alpha_kbuffer.h"
#include "pr/view3d-12/utility/pipe_state.h"
#include "pr/view3d-12/utility/diagnostics.h"

namespace pr::rdr12
{
	struct WindowBase
	{
		// Notes:
		//  - This class is used to ensure types in 'Window' are destructed before types in here
		//    This allows reference counting to check that there are no outstanding references without
		//    having to early release everything.
		Renderer*                    m_rdr;              // The owning renderer
		HWND                         m_hwnd;             // The window handle this window is bound to
		DummyWindow                  m_hwnd_dummy;       // A dummy window handle for debug and message queues
		DXGI_SWAP_CHAIN_FLAG         m_swap_chain_flags; // Options to allow GDI and DX together (see DXGI_SWAP_CHAIN_FLAG)
		D3DPtr<IDXGISwapChain>       m_swap_chain_dbg;   // A swap chain bound to the dummy window handle for debugging
		D3DPtr<IDXGISwapChain3>      m_swap_chain;       // The swap chain bound to the window handle
		D3DPtr<ID3D12DescriptorHeap> m_rtv_heap;         // Render target view descriptors for the swap-chain
		D3DPtr<ID3D12DescriptorHeap> m_dsv_heap;         // Depth stencil view descriptor for the swap-chain
		D3DPtr<ID2D1DeviceContext>   m_d2d_dc;           // The device context for D2D

		WindowBase(Renderer& rdr, WndSettings const& settings);
		~WindowBase();
	};

	// How a window's output is divided into views. Each view is rendered as an ordinary image of its own size, then copied into its part of the output.
	enum class EViewLayout
	{
		Mono,       // One view that fills the output
		SideBySide, // Two views of equal size. View 0 fills the left half of the output and view 1 the right half.
	};

	struct Window : WindowBase
	{
		// Notes:
		//  - A window wraps an HWND and contains a SwapChain.
		//  - The stuff visible in a window is governed by one or more scenes.
		//  - A window where HWND = nullptr, is used for rendering to off-screen render targets only.
		//    So parallel command list building requires multiple command allocators.
		//  - Command allocators can only be reset when they are not used by the GPU any more.
		//  - The swap chain does not have a depth stencil resource, it's managed by the window.

		using ClearValue = ::pr::compute::ClearValue;
		using MultiSamp = ::pr::compute::MultiSamp;
		using RTProps = ClearValue;
		using DSProps = ClearValue;
		using BackBuffers = pr::vector<BackBuffer, 4, false>;
		using CmdLists = pr::vector<ID3D12CommandList*, 4, false>;
		using GpuViewHeap = ::pr::compute::GpuDescriptorHeap<D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV>;
		using GpuSampHeap = ::pr::compute::GpuDescriptorHeap<D3D12_DESCRIPTOR_HEAP_TYPE_SAMPLER>;
		using GpuSync = ::pr::compute::GpuSync;
		using GfxCmdAllocPool = ::pr::compute::GfxCmdAllocPool;
		using GfxCmdListPool = ::pr::compute::GfxCmdListPool;
		using GfxCmdList = ::pr::compute::GfxCmdList;
		using OpenXRPtr = std::unique_ptr<openxr::OpenXR>;

		// The nugget draws recorded by the forward passes of one frame, summed over all of its views and scenes. Full-screen composites are not counted.
		struct DrawCounts
		{
			int64_t m_forward;          // All forward nugget draw commands, direct and indirect.
			int64_t m_forward_indirect; // The forward draws whose arguments are read from a GPU buffer.
		};

		GpuSync                      m_gsync;            // GPU fence for frames
		Handle                       m_frame_ready;      // Auto-reset event signalled when the next NewFrame's back buffer is released by the GPU. See FrameReadyEvent
		BackBuffers                  m_swap_bb;          // Back buffer render targets from the swap chain.
		BackBuffer                   m_msaa_bb;          // The MSAA back buffer render target
		BackBuffer                   m_view_bb;          // The 1x target that each view is resolved into before it is copied into the output. Only used when there are multiple views.
		EViewLayout                  m_view_layout;      // How the output is divided into views
		BackBuffer*                  m_frame_output = nullptr; // Borrowed final target from the last submitted frame
		OpenXRPtr                    m_open_xr;          // OpenXR support (if not null)
		int                          m_bb_index;         // The current back buffer index
		RTProps                      m_rt_props;         // The properties of the MSAA back buffer
		DSProps                      m_ds_props;         // The properties of the depth stencil buffer
		GfxCmdAllocPool              m_cmd_alloc_pool;   // A pool of command allocators
		GfxCmdListPool               m_cmd_list_pool;    // A pool of command lists
		GpuViewHeap                  m_heap_view;        // Shader visible heap for CBV/SRV/UAV
		GpuSampHeap                  m_heap_samp;        // Shader visible heap for Samplers
		AlphaKBuffer                 m_alpha_kbuffer;    // 1x K-buffer resources used for alpha sorting
		Frame                        m_frame;            // Class for managing the rendering of a frame (for reuse)
		DiagState                    m_diag;             // Diagnostic variables
		int64_t                      m_frame_number;     // The number of times 'RenderFrame' has been called.
		double                       m_frame_wait_s;     // Host seconds the latest NewFrame spent blocked waiting for its back buffer. See FrameWaitSeconds
		DrawCounts                   m_draw_counts;      // The draws recorded since the latest NewFrame
		UINT                         m_vsync;            // Present SyncInterval value
		float                        m_dither_amount;    // Output dither noise amplitude in 8-bit sRGB steps. Zero disables dithering. See render/output_dithering.md.
		bool                         m_idle;             // True while the window is occluded
		string32                     m_name;             // A debugging name for the window

		Window(Renderer& rdr, WndSettings const& settings);

		// Access the renderer manager classes
		ID3D12Device4* d3d() const;
		Renderer& rdr() const;

		// Return the current DPI for this window. Use DIPtoPhysical(pt, Dpi()) for converting points
		v2 Dpi() const;

		// The current back buffer index
		int BBIndex() const;
		int BBCount() const;

		// The number of times 'RenderFrame' has been called
		int64_t FrameNumber() const;

		// Get/Set the window background colour / clear value
		Colour BkgdColour() const;
		void BkgdColour(Colour const& colour);

		// Get/Set the size of the back buffer
		iv2 BackBufferSize() const;
		void BackBufferSize(iv2 size, bool force, MultiSamp const* multisamp = nullptr);

		// Get/Set how the output is divided into views. Changing the layout recreates the render targets, like a resize.
		EViewLayout ViewLayout() const;
		void ViewLayout(EViewLayout layout);

		// The number of views that each frame records. See NextView.
		int ViewCount() const;

		// The size of the target that each view is rendered into. Scenes render at this size.
		iv2 RenderTargetSize() const;

		// The position of 'view' within the output, in pixels from the top left corner.
		iv2 ViewOffset(int view) const;

		// Get/Set whether the swap chain owns an output in DXGI exclusive fullscreen mode
		bool FullScreen() const;
		void FullScreen(bool fullscreen);

		// An auto-reset event that is signalled when the GPU has released the back buffer that the next NewFrame renders into, so NewFrame
		// will not block. Each Present clears and re-arms it, so a signal never refers to an earlier frame. Callers can wait on it before
		// rendering to keep that wait outside the render call. The window owns the handle. It remains valid until the window is destroyed.
		HANDLE FrameReadyEvent() const;

		// The host time, in seconds, that the latest NewFrame spent blocked waiting for the GPU to release its back buffer.
		// This is zero when the caller waited for FrameReadyEvent before rendering.
		double FrameWaitSeconds() const;

		// Get/Set the multi sampling used. Changing the multi-sampling is like resizing the MSAA back buffer only.
		MultiSamp MultiSampling() const;
		void MultiSampling(MultiSamp ms);
		
		// Replace the swap chain buffers with new ones.
		// Between frames, each buffer is in its default resource state (the state its texture was created with), so a texture
		// created with a shader-resource state can be sampled by another window after this window renders into it.
		void CustomSwapChain(std::span<BackBuffer> back_buffers);
		void CustomSwapChain(std::span<Texture2D*> back_buffers);

		// Start rendering a new frame. Returns an object that scenes can render into. The frame starts by recording view 0.
		// Supply all contributing scenes so the view can prepare shared targets before the first scene draws.
		Frame& NewFrame(std::initializer_list<Scene const*> scenes);

		// Submit the view recorded in 'frame' and start recording the next view of the same frame. Only valid while 'frame.m_view + 1 < ViewCount()'.
		// Each view renders into the same render targets at RenderTargetSize, and the GPU completes one view before the next view uses them.
		Frame& NextView(Frame& frame, std::initializer_list<Scene const*> scenes);

		// Present the frame to the display. A frame that is not 'display'ed is executed on the GPU but not shown, and the next frame reuses its back buffer.
		// Every view of the frame must have been recorded before calling Present.
		void Present(Frame& frame, EGpuFlush flush = EGpuFlush::Async, bool display = true);

		// Wait for the GPU to finish rendering the current frame. Use before shutdown
		void WaitForGpu();

		// Borrow the last submitted final colour target. It is in its default resource state: PRESENT for window-owned buffers, or the creation state of
		// a custom swap-chain texture (see CustomSwapChain). WaitForGpu must precede CPU readback.
		// Invalidated by NewFrame, resizing, or replacing the swap chain. Throws before a frame has been submitted.
		BackBuffer& FrameOutput();

		// Create an MSAA render target and depth stencil
		BackBuffer CreateRenderTarget(iv2 size, MultiSamp ms, ClearValue rt_clear, ClearValue ds_clear);

		// A single-sample, read-only copy of 'bb's depth buffer, owned by this window and recreated
		// on demand when the back buffer size or depth format changes. Returns null when 'bb' has no
		// depth buffer. The returned resource is only meaningful after RecordDepthResolve has
		// recorded the resolve/copy for the current frame.
		ID3D12Resource* ResolvedDepth(BackBuffer const& bb);

		// The single-sample R-typed format a shader resource view of ResolvedDepth must use.
		DXGI_FORMAT ResolvedDepthSrvFormat() const;

		// Record the multi-sample resolve (or plain copy) of 'bb's depth buffer into the window's
		// resolved-depth resource, leaving it in a pixel-shader-readable state. The window owns
		// every barrier involved; callers only choose when in the frame this happens. Only the
		// first call in each frame records commands, so independent consumers can all request it.
		void RecordDepthResolve(GfxCmdList& cmd_list, BackBuffer const& bb);

	private:

		D3DPtr<ID3D12Resource> m_resolved_depth; // Single-sample copy of the scene depth buffer, created on demand
		iv2 m_resolved_depth_size;               // Dimensions 'm_resolved_depth' was created with
		DXGI_FORMAT m_resolved_depth_format;     // Depth format 'm_resolved_depth' was created from
		int64_t m_resolved_depth_frame;          // The frame number whose depth resolve has been recorded

		// Create the swap chain back buffers
		void CreateSwapChain(iv2 size);

		// Create the 1x target that a view is resolved into before it is copied into the output
		BackBuffer CreateViewTarget(iv2 size);

		// Recreate the targets that each view renders into, for an output of 'bb_size'. 'multisamp' == nullptr keeps the current MSAA setting.
		void RecreateViewTargets(iv2 bb_size, MultiSamp const* multisamp);

		// The size of each view's render target for an output of 'bb_size'
		iv2 RenderTargetSize(iv2 bb_size) const;

		// Start recording 'view' of the current frame
		void BeginView(int view, std::initializer_list<Scene const*> scenes);

		// Copy the recorded view into its part of the output, then execute the frame's command lists
		void SubmitView(Frame& frame);
	};
}

#if 0 // todo
		// Draw text directly to the back buffer
		void DrawString(wchar_t const* text, float x, float y);

		// Set the viewport to all of the render target
		void RestoreFullViewport();

		// Get/Set full screen mode
		// Don't use the automatic alt-enter system, it's too uncontrollable
		// Handle WM_SYSKEYDOWN for VK_RETURN, then call FullScreenMode
		bool FullScreenMode() const;
		void FullScreenMode(bool on, DisplayMode mode);

		// The display mode of the main render target
		DXGI_FORMAT DisplayFormat() const;

		// Release all references to the swap chain to allow it to be created or resized.
		void RebuildRT(std::function<void(ID3D11Device*)> work);

		// Signal the start and end of a frame.
		// A frame can be any number of scenes rendered into the back buffer.
		void FrameBeg();
		void FrameEnd();
		auto FrameScope()
		{
			return Scope(
			[this] { FrameBeg(); },
			[this] { FrameEnd(); });
		}

		// Rendering:
		//  For each scene to be rendered:
		//     Build/Update the draw list for that scene
		//     Set the scene viewport
		//     Render the drawlist
		//
		// Rendering a Drawlist:
		//   Deferred using: http://www.catalinzima.com/tutorials/deferred-rendering-in-xna/creating-the-g-buffer/
		//
		// Drawlist Order:
		//   opaques
		//   sky box
		//   alphas
		//
		// Observations:
		//   Only immediate context needed for normal rendering,
		//   Deferred context might be useful for generating shadow data (dunno yet)
		//
		// Call Present() to present the scene to the display.
		//   From DirectX docs: To enable maximal parallelism between the CPU and the graphics
		//   accelerator, it is advantageous to call RenderEnd() as far ahead of calling Present()
		//   as possible. 'BltBackBuffer()' can be used to redraw the display from the last back
		//   buffer but this only works for D3DSWAPEFFECT_COPY.
		void Present();
		#endif
