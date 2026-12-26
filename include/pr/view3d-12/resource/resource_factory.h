//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/resource/stock_resources.h"
#include "pr/view3d-12/resource/mipmap_generator.h"
#include "pr/view3d-12/shaders/stock_shaders.h"

namespace pr::rdr12
{
	// The command recording and upload state that a resource factory uses to create resources.
	// Each factory normally owns one. Factories created inside a resource batch share the batch's state instead (see Renderer::BeginResourceBatch).
	struct ResourceFactoryState
	{
		using GpuSync = ::pr::compute::GpuSync;
		using KeepAlive = ::pr::compute::KeepAlive;
		using GfxCmdAllocPool = ::pr::compute::GfxCmdAllocPool;
		using GfxCmdList = ::pr::compute::GfxCmdList;
		using GpuUploadBuffer = ::pr::compute::GpuUploadBuffer;

		GpuSync         m_gsync;              // Sync with GPU
		KeepAlive       m_keep_alive;         // Keep alive for the resource manager
		GfxCmdAllocPool m_gfx_cmd_alloc_pool; // A pool of command allocators.
		GfxCmdList      m_gfx_cmd_list;       // Command list for resource manager operations.
		GpuUploadBuffer m_upload_buffer;      // Upload memory buffer for initialising resources
		MipMapGenerator m_mipmap_gen;         // Utility class for generating mip maps for a texture
		bool            m_flush_required;     // True if commands have been added to the command list and need sending to the GPU

		explicit ResourceFactoryState(Renderer& rdr);
		ResourceFactoryState(ResourceFactoryState const&) = delete;
		ResourceFactoryState& operator = (ResourceFactoryState const&) = delete;
	};

	// How long a resource factory lives, relative to the code that creates it
	enum class EResourceFactoryLifetime
	{
		// The factory lives only for the creation call that constructs it. It joins the open resource batch of its thread, if any.
		Scoped,

		// The factory is kept for later use (e.g. as a member). It always owns its state, because a resource batch ends before the factory does.
		Retained,
	};

	struct ResourceFactory
	{
		// Notes:
		// - The resource factory is an instance-able object used to create resources.
		// - Multiple resource factories can exist at any one time.
		// - The resource factory is expected to be used on one thread only.
		// - Outside a resource batch, the destructor waits for the GPU to finish the factory's work. Inside a batch, the destructor
		//   only submits the work, and the GPU ordering of the graphics queue ensures it completes before later rendering uses the resources.

	private:

		using GpuSync = ::pr::compute::GpuSync;
		using KeepAlive = ::pr::compute::KeepAlive;
		using GfxCmdAllocPool = ::pr::compute::GfxCmdAllocPool;
		using GfxCmdList = ::pr::compute::GfxCmdList;
		using GpuUploadBuffer = ::pr::compute::GpuUploadBuffer;
		using ResDesc = ::pr::compute::ResDesc;

		Renderer&                             m_rdr;   // The owning renderer instance
		std::unique_ptr<ResourceFactoryState> m_owned; // The state owned by this factory. Null when the factory uses a resource batch.
		ResourceFactoryState*                 m_state; // The state used to record creation work. Either 'm_owned' or the open resource batch.

	public:

		explicit ResourceFactory(Renderer& rdr, EResourceFactoryLifetime lifetime = EResourceFactoryLifetime::Scoped);
		ResourceFactory(ResourceFactory const&) = delete;
		ResourceFactory& operator = (ResourceFactory const&) = delete;
		~ResourceFactory();

		// Renderer access
		ID3D12Device4* d3d() const;
		Renderer& rdr() const;

		// Access the command list associated with this factory instance
		GfxCmdList& CmdList();

		// Access the upload buffer associated with this factory instance
		GpuUploadBuffer& UploadBuffer();

		// Flush creation commands to the GPU. Returns the sync point for when they've been executed
		uint64_t FlushToGpu(EGpuFlush flush);

		// Wait for the GPU to finish processing the internal command list
		void Wait(uint64_t sync_point) const;
		
		// Create and initialise a resource
		D3DPtr<ID3D12Resource> CreateResource(ResDesc const& desc, std::string_view name);

		// Record generation of all allocated mips below mip 0 on this factory's command list. 'texture' must be a non-array, single-sample 2D texture.
		// The generated mips are available after the next 'FlushToGpu'.
		void GenerateMips(ID3D12Resource* texture);

		// Create a model.
		ModelPtr CreateModel(ModelDesc const& mdesc, D3DPtr<ID3D12Resource> vb, D3DPtr<ID3D12Resource> ib);
		ModelPtr CreateModel(ModelDesc const& desc);
		ModelPtr CreateModel(EStockModel id);

		// Create a new nugget
		NuggetPtr CreateNugget(NuggetDesc const& ndata, Model* model);

		// Create a new texture instance.
		Texture2DPtr CreateTexture2D(TextureDesc const& desc);

		// Create a texture from a file
		Texture2DPtr CreateTexture2D(std::filesystem::path const& resource_path, TextureDesc const& desc, bool force_reload = false, EColourSpace colour_space = EColourSpace::Srgb);

		// Create a cube map texture from a file (or files)
		TextureCubePtr CreateTextureCube(std::filesystem::path const& resource_path, TextureDesc const& desc, bool force_reload = false, EColourSpace colour_space = EColourSpace::Srgb);

		// Create a cube map texture from six in-memory face images supplied in DX cube-map order: +X, -X, +Y, -Y, +Z, -Z.
		// All faces must be square, have identical dimensions, and share the same pixel format. The TextureDesc may
		// optionally carry a m_uri / m_name; the m_rdesc field is built internally from the faces.
		TextureCubePtr CreateTextureCube(std::span<::pr::compute::Image const> faces, TextureDesc const& desc);

		// Create a cube map texture from 'desc.m_rdesc', which must describe a six-slice cube resource. The resource content is
		// undefined unless the description includes initial data. A non-zero 'desc.m_uri' reuses an existing resource with that uri.
		TextureCubePtr CreateTextureCube(TextureDesc const& desc);

		// Create (or get) one of the stock textures
		Texture2DPtr CreateTexture(EStockTexture id);

		// Create (or Get) a new sampler instance.
		SamplerPtr CreateSampler(SamplerDesc const& desc);
		SamplerPtr CreateSampler(EStockSampler id);

		// Create a texture that references a shared resource
		Texture2DPtr OpenSharedTexture2D(HANDLE shared_handle, TextureDesc const& desc);

		// Create a shader
		ShaderPtr CreateShader(EStockShader id, char const* config);
	};
}
