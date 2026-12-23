//*********************************************
// View3d-12 Tests
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Console entry point for the view3d-12-tests project.
// With '--interactive', shows the interactive demos. '--demo <name>' selects the initial demo. Otherwise, runs the unit tests using the same
// '-verbose'/'-exclude:'/'-flags:'/positional-filter command line contract as 'projects\tests\unittests\src\main.cpp'.
#include "pr/common/unittests.h"
#include "pr/compute/utility/diagnostics.h"
#include "interactive/interactive.h"
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

int main(int argc, char* argv[])
{
	// Interactive mode replaces the unit test run entirely
	auto interactive = false;
	auto demo_name = std::string_view{};
	for (auto i = 1; i != argc; ++i)
	{
		if (std::string_view{argv[i]} == "--interactive")
			interactive = true;
		else if (std::string_view{argv[i]} == "--demo" && i + 1 != argc)
			demo_name = argv[++i];
	}
	if (interactive)
		return RunInteractive(demo_name);


	// Parse the unit test selection options, rejecting invalid arguments before running anything.
	auto options = pr::unittests::UnitTestOptions{};
	if (!pr::unittests::TryParseUnitTestCommandLine(std::span{argv + 1, static_cast<std::size_t>(argc - 1)}, options, std::cerr))
		return 2;

	// The renderer tests check for D3D12 validation messages, so the whole process uses the debug layer. This must be configured before
	// any test creates a device, because the tests run in parallel and the diagnostics cannot change once a device exists.
	pr::compute::ConfigureD3D12Diagnostics(pr::compute::ED3D12Diagnostics::BreakOnErrors);

	return pr::unittests::RunAllTests(options);
}