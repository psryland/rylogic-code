//*********************************************
// Compute
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/compute/forward.h"

namespace pr::compute
{
	// D3D12 diagnostics for the whole process. D3D12 applies these to every device in the process, so they cannot be chosen per device or per renderer.
	enum class ED3D12Diagnostics
	{
		None = 0,

		// Record device removed data (DRED breadcrumbs and page faults), so that a GPU fault can be traced to the command and resource that caused it.
		DeviceRemovedData = 1 << 0,

		// Enable the D3D12 debug layer, which validates API usage. This is slow.
		DebugLayer = 1 << 1 | DeviceRemovedData,

		// Also validate the work on the GPU. This is very slow.
		GpuBasedValidation = 1 << 2 | DebugLayer,

		// Break into the debugger on D3D12 corruption and error messages, and also on warnings when a debugger is attached.
		BreakOnErrors = 1 << 3 | DebugLayer,

		_flags_enum = 0,
	};

	// Set the D3D12 diagnostics for this process.
	// Call this once at startup, before any D3D12 device exists, because enabling the debug layer removes every device that already exists.
	// Repeating the current value does nothing. Any other value throws std::runtime_error once the diagnostics are fixed, either by an earlier
	// call or by 'D3D12Diagnostics'.
	void ConfigureD3D12Diagnostics(ED3D12Diagnostics diagnostics);

	// Return the D3D12 diagnostics for this process.
	// If they have not been configured, this fixes them as 'None', because the caller is about to depend on them.
	ED3D12Diagnostics D3D12Diagnostics();

	// Create a D3D12 device on 'adapter' (the default adapter if null) that uses the process diagnostics.
	// Create devices with this rather than 'D3D12CreateDevice' so that the diagnostics are fixed before the device exists.
	D3DPtr<ID3D12Device4> CreateD3D12Device(IUnknown* adapter, D3D_FEATURE_LEVEL feature_level);
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::compute::tests
{
	PRUnitTest(D3D12DiagnosticsConfiguration, Quick)
	{
		// The diagnostics are fixed for the test process, so repeating them succeeds and changing them is rejected.
		auto const current = D3D12Diagnostics();
		ConfigureD3D12Diagnostics(current);
		auto const other = current == ED3D12Diagnostics::None ? ED3D12Diagnostics::DeviceRemovedData : ED3D12Diagnostics::None;
		PR_THROWS(ConfigureD3D12Diagnostics(other), std::runtime_error);
		PR_EXPECT(D3D12Diagnostics() == current);
	}
}
#endif
