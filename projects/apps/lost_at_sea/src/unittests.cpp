//************************************
// Lost at Sea
//  Copyright (c) Rylogic Ltd 2026
//************************************
#include "src/unittests.h"
#include "pr/common/unittests.h"

namespace las
{
	namespace
	{
		// Attach test output to the invoking terminal, or create a console for an Explorer launch.
		void OpenUnitTestConsole()
		{
			if (!AttachConsole(ATTACH_PARENT_PROCESS))
				AllocConsole();

			FILE* stream = nullptr;
			freopen_s(&stream, "CONOUT$", "w", stdout);
			freopen_s(&stream, "CONOUT$", "w", stderr);
		}
	}

	// Handle application-owned command modes before the GUI and renderer are initialised.
	bool TryHandleCommandLine(TCHAR const* command_line, int& exit_code)
	{
		auto cmd = pr::CmdLine("app " + std::string(command_line != nullptr ? command_line : ""));
		if (cmd.count("unittests") == 0)
			return false;

		auto class_filters = std::vector<std::string_view>{};
		for (auto const& value : cmd("unittests").values)
			class_filters.push_back(value);

		OpenUnitTestConsole();

		#if defined(_DEBUG)

		// Preserve test output for console-less callers that provide an explicit log path.
		auto unittest_log = std::ofstream{};
		if (auto const* log_path = std::getenv("PR_UNITTEST_LOG"); log_path != nullptr && *log_path != '\0')
		{
			unittest_log.open(log_path, std::ios::out | std::ios::trunc);
			if (unittest_log)
				pr::unittests::TestFramework::ostream = &unittest_log;
		}

		printf("Lost at Sea: Running unit tests...\n");

		// Set the process D3D12 diagnostics before any test creates a device, because tests run in parallel and the diagnostics cannot change
		// once a device exists. Stop at the first D3D12 error so GPU misuse is found where it happens.
		pr::compute::ConfigureD3D12Diagnostics(pr::compute::ED3D12Diagnostics::BreakOnErrors);
		exit_code = pr::unittests::RunAllTests({ .wordy = true, .filters = class_filters }) != 0 ? 1 : 0;

		#else

		fprintf(stderr, "Lost at Sea unit tests are available only in Debug builds.\n");
		exit_code = 2;

		#endif

		return true;
	}
}
