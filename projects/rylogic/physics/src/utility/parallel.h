//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/forward.h"

namespace pr::physics
{
	// Return 'fn(item)' for every item, in item order, running the calls in parallel. 'fn' must be safe to call concurrently on different items.
	// Every call runs even when another call throws. After all calls finish, the exception of the first failing item, in item order, is rethrown,
	// so which error is reported does not depend on thread timing.
	template <typename Item, typename Fn>
	auto ParallelMap(std::span<Item const> items, Fn fn) -> std::vector<std::invoke_result_t<Fn&, Item const&>>
	{
		using Result = std::invoke_result_t<Fn&, Item const&>;

		// Parallel algorithms terminate the process when a callback throws, so each call stores its result or its exception in its own slot.
		auto results = std::vector<std::optional<Result>>(items.size());
		auto errors = std::vector<std::exception_ptr>(items.size());
		auto indices = std::vector<size_t>(items.size());
		std::iota(indices.begin(), indices.end(), size_t{0});
		std::for_each(std::execution::par, indices.begin(), indices.end(), [&](size_t i)
		{
			// Each index writes only its own slots, so no synchronisation is needed.
			try
			{
				results[i].emplace(fn(items[i]));
			}
			catch (...)
			{
				errors[i] = std::current_exception();
			}
		});

		// Report the earliest failure in item order, otherwise unwrap the results.
		for (auto const& error : errors)
		{
			if (error)
				std::rethrow_exception(error);
		}
		auto out = std::vector<Result>{};
		out.reserve(items.size());
		for (auto& result : results)
			out.push_back(std::move(*result));

		return out;
	}
}
