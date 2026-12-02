//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "src/dll/dll_forward.h"

namespace pr::physics
{
	// Process-wide crash dumps for exceptions that escape selected native operations.
	// A dump is written while the throwing stack is still intact, before any handler unwinds it, so the dump shows the code that raised the failure.
	// Dumps hold all committed process memory, so they can be several gigabytes. When a dump cannot be written, a '.txt' note with the same name
	// records the error instead.
	// 'directory' must name a directory that can be created; empty disables dumps. At most 'max_dumps' dumps are written after each call.
	void FailureDumpConfigure(std::filesystem::path const& directory, std::uint32_t max_dumps);

	// Call 'fn(ctx)'. When an exception escapes it, write a process memory dump if dumps are enabled and the limit allows, then let the exception
	// continue to the caller's handlers unchanged.
	void RunWithFailureDump(void (*fn)(void* ctx), void* ctx);
}
