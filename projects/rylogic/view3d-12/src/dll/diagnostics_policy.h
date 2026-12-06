//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "view3d-12/src/dll/dll_forward.h"

namespace pr::rdr12
{
	// Read a startup-only diagnostics opt-in before creating an adapter, factory or device.
	// 'name' is an environment variable that must be unset, "0" (off) or "1" (on); any other value throws std::invalid_argument.
	inline bool ReadDiagnosticsEnvironment(char const* name)
	{
		// A two-character buffer accepts only one digit; longer and empty values are configuration errors.
		char value[2] = {};
		SetLastError(ERROR_SUCCESS);
		auto length = GetEnvironmentVariableA(name, value, _countof(value));
		if (length == 0 && GetLastError() == ERROR_ENVVAR_NOT_FOUND)
			return false;

		if (length == 1 && (value[0] == '0' || value[0] == '1'))
			return value[0] == '1';

		throw std::invalid_argument(std::format("{} must be unset, 0 (off), or 1 (on), before View3D initialisation", name));
	}
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::rdr12::tests
{
	// Environment selection is CPU-only and does not create or mutate a graphics device.
	// Serial because it changes the diagnostics variables for the whole process, and View3D initialisation in other tests reads them.
	PRUnitTest(DeviceDebugEnvironment, Quick | Serial)
	{
		// Restore the exact process value even when an assertion fails.
		struct Restore
		{
			char const* m_name;
			bool m_existed;
			std::string m_value;

			explicit Restore(char const* name)
				:m_name(name)
				,m_existed()
				,m_value()
			{
				// Preserve absence separately because an existing empty value is invalid but distinct from an unset variable.
				SetLastError(ERROR_SUCCESS);
				auto required = GetEnvironmentVariableA(m_name, nullptr, 0);
				m_existed = required != 0 || GetLastError() != ERROR_ENVVAR_NOT_FOUND;
				if (required == 0)
					return;

				m_value.resize(required);
				PR_EXPECT(GetEnvironmentVariableA(m_name, m_value.data(), required) == required - 1);
				m_value.resize(required - 1);
			}
			~Restore()
			{
				// The fixture owns this process-local override only for the duration of the test.
				SetEnvironmentVariableA(m_name, m_existed ? m_value.c_str() : nullptr);
			}
		};
		for (auto name : {"VIEW3D_DEVICE_DEBUG", "VIEW3D_DEVICE_REMOVED_DIAGNOSTICS"})
		{
			// Each variable accepts only unset, 0 and 1.
			Restore restore(name);
			PR_EXPECT(SetEnvironmentVariableA(name, nullptr) != FALSE);
			PR_EXPECT(!ReadDiagnosticsEnvironment(name));
			PR_EXPECT(SetEnvironmentVariableA(name, "0") != FALSE);
			PR_EXPECT(!ReadDiagnosticsEnvironment(name));
			PR_EXPECT(SetEnvironmentVariableA(name, "1") != FALSE);
			PR_EXPECT(ReadDiagnosticsEnvironment(name));
			for (auto value : {"", "2", "true", "01", " 1", "1 "})
			{
				// Reject misspelled options instead of silently running with a different diagnostic policy.
				PR_EXPECT(SetEnvironmentVariableA(name, value) != FALSE);
				PR_THROWS(ReadDiagnosticsEnvironment(name), std::invalid_argument);
			}
		}
	}
}
#endif