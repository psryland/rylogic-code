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
			HANDLE m_writing_event = nullptr;
		};

		// The single process-wide dump state.
		FailureDumpState& State()
		{
			// Function-local so it is constructed before the first configuration or failure, whichever comes first.
			static FailureDumpState state;
			return state;
		}

		// Holds an optional event set for as long as this object exists.
		struct ScopedEventSignal
		{
			HANDLE m_event;

			explicit ScopedEventSignal(HANDLE event) noexcept
				: m_event(event)
			{
				// Tell the observer a dump has started.
				if (m_event != nullptr)
					SetEvent(m_event);
			}
			~ScopedEventSignal()
			{
				// Tell the observer the dump has finished, whether or not it succeeded.
				if (m_event != nullptr)
					ResetEvent(m_event);
			}
			ScopedEventSignal(ScopedEventSignal const&) = delete;
			ScopedEventSignal& operator=(ScopedEventSignal const&) = delete;
		};

		// Tell MiniDumpWriteDump that its process handle is a process snapshot.
		BOOL CALLBACK SnapshotDumpCallback(void*, MINIDUMP_CALLBACK_INPUT* input, MINIDUMP_CALLBACK_OUTPUT* output)
		{
			// S_FALSE in reply to this query means "the handle is a snapshot"; every other callback is accepted unchanged.
			if (input->CallbackType == IsProcessSnapshotCallback)
				output->Status = S_FALSE;

			return TRUE;
		}

		// Replace a failed dump with a text note giving the reason, so a failed capture is visible instead of silently missing.
		void WriteFailureNote(std::filesystem::path const& dump_path, std::string_view reason, unsigned error)
		{
			// Best effort only: the filter is already failing, so a note that cannot be written is simply skipped.
			auto note_path = std::filesystem::path(dump_path).replace_extension(L".txt");
			auto note = CreateFileW(note_path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
			if (note == INVALID_HANDLE_VALUE)
				return;

			auto text = std::format("{} failed with 0x{:08X}\n", reason, error);
			auto count = DWORD{};
			WriteFile(note, text.data(), static_cast<DWORD>(text.size()), &count, nullptr);
			CloseHandle(note);
		}

		// Write a dump of the process's memory for the exception in 'info', then ask the system to keep searching for a handler.
		int FailureDumpFilter(EXCEPTION_POINTERS* info, ID3D12Device* device) noexcept
		{
			// The filter must never raise its own exception, so every failure here only means that no dump is written.
			try
			{
				// A removed device means the failure came from the GPU. Process memory does not explain it, and the device removal report is the evidence,
				// so skip the slow dump and keep the limit for a failure that a dump can explain.
				if (device != nullptr && device->GetDeviceRemovedReason() != S_OK)
					return EXCEPTION_CONTINUE_SEARCH;

				// Consume one dump from the limit, or do nothing when dumps are disabled or used up.
				auto& state = State();
				std::lock_guard lock(state.m_mutex);
				if (state.m_remaining == 0)
					return EXCEPTION_CONTINUE_SEARCH;

				--state.m_remaining;
				ScopedEventSignal writing(state.m_writing_event);

				// Name the file by UTC time, process, and thread so dumps from different runs and threads never collide.
				auto utc = SYSTEMTIME{};
				GetSystemTime(&utc);
				auto name = std::format(L"physics-failure-{:04}{:02}{:02}T{:02}{:02}{:02}.{:03}Z-{}-{}.dmp",
					utc.wYear, utc.wMonth, utc.wDay, utc.wHour, utc.wMinute, utc.wSecond, utc.wMilliseconds, GetCurrentProcessId(), GetCurrentThreadId());
				auto path = state.m_directory / name;

				// Write the dump from a copy-on-write snapshot of the process. Writing a large dump takes minutes, and dumping the live process
				// suspends every other thread for that whole time, so the process could not even show that a dump is in progress. The snapshot
				// pauses the threads only while it is taken. The snapshot shares this process's addresses, so the exception record pointers are
				// valid for it and 'ClientPointers' is false.
				auto file = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
				if (file == INVALID_HANDLE_VALUE)
					return EXCEPTION_CONTINUE_SEARCH;

				auto capture_flags = static_cast<PSS_CAPTURE_FLAGS>(
					PSS_CAPTURE_VA_CLONE | PSS_CAPTURE_HANDLES | PSS_CAPTURE_HANDLE_NAME_INFORMATION | PSS_CAPTURE_HANDLE_BASIC_INFORMATION |
					PSS_CAPTURE_HANDLE_TYPE_SPECIFIC_INFORMATION | PSS_CAPTURE_HANDLE_TRACE | PSS_CAPTURE_THREADS | PSS_CAPTURE_THREAD_CONTEXT |
					PSS_CAPTURE_THREAD_CONTEXT_EXTENDED | PSS_CREATE_BREAKAWAY | PSS_CREATE_BREAKAWAY_OPTIONAL | PSS_CREATE_USE_VM_ALLOCATIONS |
					PSS_CREATE_RELEASE_SECTION);
				auto snapshot = HPSS{};
				auto snapshot_error = PssCaptureSnapshot(GetCurrentProcess(), capture_flags, CONTEXT_ALL, &snapshot);
				if (snapshot_error != ERROR_SUCCESS)
				{
					CloseHandle(file);
					DeleteFileW(path.c_str());
					WriteFailureNote(path, "PssCaptureSnapshot", snapshot_error);
					return EXCEPTION_CONTINUE_SEARCH;
				}

				auto exception_info = MINIDUMP_EXCEPTION_INFORMATION{
					.ThreadId = GetCurrentThreadId(),
					.ExceptionPointers = info,
					.ClientPointers = FALSE,
				};
				auto callback = MINIDUMP_CALLBACK_INFORMATION{
					.CallbackRoutine = SnapshotDumpCallback,
					.CallbackParam = nullptr,
				};
				// Write all committed memory. Only the full-memory form stores memory with 64-bit file offsets; the smaller private-memory form uses 32-bit
				// offsets and fails with E_INVALIDARG once the process holds more than 4 GB, which GPU-heavy processes easily do. Pages that cannot be
				// read are skipped rather than failing the whole dump.
				auto type = static_cast<MINIDUMP_TYPE>(MiniDumpWithFullMemory | MiniDumpWithFullMemoryInfo | MiniDumpWithHandleData | MiniDumpWithThreadInfo | MiniDumpWithUnloadedModules | MiniDumpIgnoreInaccessibleMemory);
				auto written = MiniDumpWriteDump(reinterpret_cast<HANDLE>(snapshot), GetCurrentProcessId(), file, type, &exception_info, nullptr, &callback);
				auto error = static_cast<unsigned>(GetLastError());
				PssFreeSnapshot(GetCurrentProcess(), snapshot);
				CloseHandle(file);

				// Replace a partial dump with a note giving the reason.
				if (!written)
				{
					DeleteFileW(path.c_str());
					WriteFailureNote(path, "MiniDumpWriteDump", error);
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

	// Set the dump directory, limit and writing event. See failure_dump.h.
	void FailureDumpConfigure(std::filesystem::path const& directory, std::uint32_t max_dumps, HANDLE writing_event)
	{
		// Create the directory now, so the filter does not need to create it while the failing thread is stopped.
		if (!directory.empty())
			std::filesystem::create_directories(directory);

		// Keep a private duplicate of the event, so the caller may close its own handle at any time.
		auto event = HANDLE{};
		if (writing_event != nullptr && !DuplicateHandle(GetCurrentProcess(), writing_event, GetCurrentProcess(), &event, EVENT_MODIFY_STATE, FALSE, 0))
			throw std::system_error(static_cast<int>(GetLastError()), std::system_category(), "Failed to duplicate the failure dump writing event");

		// Replace the settings, releasing any previous event.
		auto& state = State();
		std::lock_guard lock(state.m_mutex);
		if (state.m_writing_event != nullptr)
			CloseHandle(state.m_writing_event);

		state.m_directory = directory;
		state.m_remaining = directory.empty() ? 0 : max_dumps;
		state.m_writing_event = event;
	}

	// Run 'fn' under the dump filter. See failure_dump.h.
	void RunWithFailureDump(void (*fn)(void* ctx), void* ctx, ID3D12Device* device)
	{
		// The filter runs in the system's first search pass, while the throwing frames still exist. It never handles the exception, so C++ handlers
		// in the caller still catch it. This function must not hold objects with destructors, because '__try' cannot share a frame with them.
		__try
		{
			fn(ctx);
		}
		__except (FailureDumpFilter(GetExceptionInformation(), device))
		{
		}
	}
}
