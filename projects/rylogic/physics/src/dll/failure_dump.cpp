//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#include "src/dll/failure_dump.h"

namespace pr::physics
{
	namespace
	{
		// Dump settings shared by every thread. The filter holds 'm_mutex' while writing, so simultaneous failures are dumped one at a time
		// and never exceed the configured limit.
		struct FailureDumpState
		{
			std::mutex m_mutex;
			std::filesystem::path m_directory;
			std::uint32_t m_remaining = 0;
		};

		// The single process-wide dump state.
		FailureDumpState& State()
		{
			// Function-local so it is constructed before the first configuration or failure, whichever comes first.
			static FailureDumpState state;
			return state;
		}

		// Write a dump of the process's private memory for the exception in 'info', then ask the system to keep searching for a handler.
		int FailureDumpFilter(EXCEPTION_POINTERS* info) noexcept
		{
			// The filter must never raise its own exception, so every failure here only means that no dump is written.
			try
			{
				// Consume one dump from the limit, or do nothing when dumps are disabled or used up.
				auto& state = State();
				std::lock_guard lock(state.m_mutex);
				if (state.m_remaining == 0)
					return EXCEPTION_CONTINUE_SEARCH;

				--state.m_remaining;

				// Name the file by UTC time, process, and thread so dumps from different runs and threads never collide.
				auto utc = SYSTEMTIME{};
				GetSystemTime(&utc);
				auto name = std::format(L"physics-failure-{:04}{:02}{:02}T{:02}{:02}{:02}.{:03}Z-{}-{}.dmp",
					utc.wYear, utc.wMonth, utc.wDay, utc.wHour, utc.wMinute, utc.wSecond, utc.wMilliseconds, GetCurrentProcessId(), GetCurrentThreadId());
				auto path = state.m_directory / name;

				// Write the dump. The exception record points into this process, so 'ClientPointers' is false.
				auto file = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
				if (file == INVALID_HANDLE_VALUE)
					return EXCEPTION_CONTINUE_SEARCH;

				auto exception_info = MINIDUMP_EXCEPTION_INFORMATION{
					.ThreadId = GetCurrentThreadId(),
					.ExceptionPointers = info,
					.ClientPointers = FALSE,
				};
				// Write all committed memory. Only the full-memory form stores memory with 64-bit file offsets; the smaller private-memory form uses 32-bit
				// offsets and fails with E_INVALIDARG once the process holds more than 4 GB, which GPU-heavy processes easily do. Pages that cannot be
				// read are skipped rather than failing the whole dump.
				auto type = static_cast<MINIDUMP_TYPE>(MiniDumpWithFullMemory | MiniDumpWithFullMemoryInfo | MiniDumpWithHandleData | MiniDumpWithThreadInfo | MiniDumpWithUnloadedModules | MiniDumpIgnoreInaccessibleMemory);
				auto written = MiniDumpWriteDump(GetCurrentProcess(), GetCurrentProcessId(), file, type, &exception_info, nullptr, nullptr);
				auto error = static_cast<unsigned>(GetLastError());
				CloseHandle(file);

				// Replace a partial dump with a note giving the reason, so a failed capture is visible instead of silently missing.
				if (!written)
				{
					DeleteFileW(path.c_str());
					auto note_path = std::filesystem::path(path).replace_extension(L".txt");
					auto note = CreateFileW(note_path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
					if (note != INVALID_HANDLE_VALUE)
					{
						auto text = std::format("MiniDumpWriteDump failed with 0x{:08X}\n", error);
						auto count = DWORD{};
						WriteFile(note, text.data(), static_cast<DWORD>(text.size()), &count, nullptr);
						CloseHandle(note);
					}
					return EXCEPTION_CONTINUE_SEARCH;
				}

				// Tell an attached debugger where the dump is.
				OutputDebugStringW(std::format(L"Physics failure dump written to {}\n", path.native()).c_str());
			}
			catch (...)
			{
			}
			return EXCEPTION_CONTINUE_SEARCH;
		}
	}

	// Set the dump directory and limit. See failure_dump.h.
	void FailureDumpConfigure(std::filesystem::path const& directory, std::uint32_t max_dumps)
	{
		// Create the directory now, so the filter does not need to create it while the failing thread is stopped.
		if (!directory.empty())
			std::filesystem::create_directories(directory);

		auto& state = State();
		std::lock_guard lock(state.m_mutex);
		state.m_directory = directory;
		state.m_remaining = directory.empty() ? 0 : max_dumps;
	}

	// Run 'fn' under the dump filter. See failure_dump.h.
	void RunWithFailureDump(void (*fn)(void* ctx), void* ctx)
	{
		// The filter runs in the system's first search pass, while the throwing frames still exist. It never handles the exception, so C++ handlers
		// in the caller still catch it. This function must not hold objects with destructors, because '__try' cannot share a frame with them.
		__try
		{
			fn(ctx);
		}
		__except (FailureDumpFilter(GetExceptionInformation()))
		{
		}
	}
}
