//*********************************************
// Compute
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/compute/utility/cmd_list.h"
#include "pr/compute/utility/barrier_batch.h"

namespace pr::compute
{
	// Restore direct-list defaults without retaining resources beyond the command allocator's existing fence.
	void RestoreResourceStateDefaults(CmdList<D3D12_COMMAND_LIST_TYPE_DIRECT>& cmd_list, BarrierBatch<D3D12_COMMAND_LIST_TYPE_DIRECT>* committed_batch)
	{
		// A standalone list has no long-lived recording batch.
		BarrierBatch local(cmd_list);
		auto& bb = committed_batch ? *committed_batch : local;
		assert(&bb.m_cmd_list == &cmd_list && bb.m_barriers.empty());

		// Insert resource state transitions back to the default state for
		// any resource not in its default state at the end of the command list.
		// Each resource appears once in the state record, so the batch can skip the search for earlier transitions.
		for (auto const& [res, state] : cmd_list.m_res_state.States())
		{
			auto def_state = DefaultResState(res);
			if (state == def_state) continue;
			bb.TransitionNew(res, def_state);
		}
		bb.Commit();
	}
}
