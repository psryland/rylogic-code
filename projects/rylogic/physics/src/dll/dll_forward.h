//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "pr/physics/forward.h"
#include "pr/geometry/vessel_loft.h"
#include <bitset>
#include <filesystem>
#include <format>
#include <unordered_set>
#include <mutex>
#include <memory>
#include <dbghelp.h>
#include <processsnapshot.h>

namespace pr::physics
{
	using LockGuard = std::lock_guard<std::recursive_mutex>;

	struct Context;
	struct InteropState;

	// Access the process-wide DLL context after initialisation.
	// Pin the process context for the duration of an ABI operation.
	std::shared_ptr<Context> PinDll();

	// Pin the process context when it exists.
	std::shared_ptr<Context> TryPinDll();

	// Release the process context only after both caller tokens and retained engines have gone.
	void ReleaseUnusedContext();
}
