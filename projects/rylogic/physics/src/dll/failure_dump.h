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
	// records the error instead. A dump is written from a snapshot of the process, so other threads keep running while it is written.
	// 'directory' must name a directory that can be created; empty disables dumps. At most 'max_dumps' dumps are written after each call.
	// 'writing_event' is an optional manual-reset event (null for none). A duplicate of it is kept, set while a dump is written, and reset afterwards.
	void FailureDumpConfigure(std::filesystem::path const& directory, std::uint32_t max_dumps, HANDLE writing_event);

	// Call 'fn(ctx)'. When an exception escapes it, write a process memory dump if dumps are enabled and the limit allows, then let the exception
	// continue to the caller's handlers unchanged. No dump is written, and none of the limit is used, when 'device' (which may be null) has been removed,
	// because a GPU fault leaves no evidence of its cause in process memory.
	void RunWithFailureDump(void (*fn)(void* ctx), void* ctx, ID3D12Device* device);
}
