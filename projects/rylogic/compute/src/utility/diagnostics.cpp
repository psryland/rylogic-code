//*********************************************
// Compute
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
#include "pr/compute/utility/diagnostics.h"

namespace pr::compute
{
	namespace
	{
		// The process state word holds the diagnostics value in its low bits, plus these flags.
		constexpr uint32_t PendingBit = 1U << 30; // A thread is applying the diagnostics.
		constexpr uint32_t FixedBit = 1U << 31;   // The diagnostics are applied and can no longer change.
		constexpr uint32_t ValueMask = ~(PendingBit | FixedBit);

		// Return the diagnostics state word shared by every module in this process.
		std::atomic_ref<uint32_t> ProcessState()
		{
			// Each module that links this static library has its own copy of this code, so a static variable would give each module a separate state.
			// Instead the state lives in a shared memory section named after this process, so every copy in the process uses the same word.
			// A new section is zero filled, which means 'not configured'. The section and its view are kept for the life of the process.
			static auto* const word = []
			{
				auto const name = std::format(L"Local\\pr.compute.d3d12-diagnostics.{}", GetCurrentProcessId());
				auto mapping = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(uint32_t), name.c_str());
				if (mapping == nullptr)
					throw std::runtime_error(std::format("Failed to create the D3D12 diagnostics state (error {})", GetLastError()));

				auto view = MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(uint32_t));
				if (view == nullptr)
					throw std::runtime_error(std::format("Failed to map the D3D12 diagnostics state (error {})", GetLastError()));

				return static_cast<uint32_t*>(view);
			}();
			return std::atomic_ref<uint32_t>(*word);
		}

		// Wait until no thread is applying the diagnostics, then return the state word.
		uint32_t SettledState(std::atomic_ref<uint32_t> state)
		{
			// Applying the diagnostics happens once per process and is quick, so yielding is enough.
			auto current = state.load();
			for (; (current & PendingBit) != 0; current = state.load())
				std::this_thread::yield();

			return current;
		}

		// Return a readable name for a diagnostics value, listing each enabled feature.
		std::string Describe(uint32_t value)
		{
			// Name every feature bit, including the ones implied by stronger options, so that two values can be compared from the text.
			static constexpr std::pair<uint32_t, std::string_view> Features[] = {
				{1U << 0, "DeviceRemovedData"},
				{1U << 1, "DebugLayer"},
				{1U << 2, "GpuBasedValidation"},
				{1U << 3, "BreakOnErrors"},
			};
			auto name = std::string{};
			for (auto const& [bit, feature] : Features)
			{
				if ((value & bit) == 0)
					continue;

				name.append(name.empty() ? "" : "|").append(feature);
			}
			return name.empty() ? std::string("None") : name;
		}

		// Turn on the D3D12 features in 'diagnostics'. D3D12 applies them to the whole process.
		void ApplyDiagnostics(ED3D12Diagnostics diagnostics)
		{
			// Device removed data is best effort, because the OS can disable it.
			if (AllSet(diagnostics, ED3D12Diagnostics::DeviceRemovedData))
			{
				D3DPtr<ID3D12DeviceRemovedExtendedDataSettings1> settings;
				if (SUCCEEDED(D3D12GetDebugInterface(__uuidof(ID3D12DeviceRemovedExtendedDataSettings1), (void**)settings.address_of())))
				{
					settings->SetAutoBreadcrumbsEnablement(D3D12_DRED_ENABLEMENT_FORCED_ON);
					settings->SetPageFaultEnablement(D3D12_DRED_ENABLEMENT_FORCED_ON);
					settings->SetBreadcrumbContextEnablement(D3D12_DRED_ENABLEMENT_FORCED_ON);
				}
			}

			// The debug layer needs the 'Graphics Tools' Windows feature, so failing to get it is an error rather than silently running without validation.
			if (AllSet(diagnostics, ED3D12Diagnostics::DebugLayer))
			{
				D3DPtr<ID3D12Debug> debug;
				Check(D3D12GetDebugInterface(__uuidof(ID3D12Debug), (void**)debug.address_of()));
				debug->EnableDebugLayer();

				if (AllSet(diagnostics, ED3D12Diagnostics::GpuBasedValidation))
				{
					D3DPtr<ID3D12Debug1> debug1;
					Check(debug->QueryInterface<ID3D12Debug1>(debug1.address_of()));
					debug1->SetEnableGPUBasedValidation(TRUE);
				}
			}
		}
	}

	// Set the D3D12 diagnostics for this process.
	void ConfigureD3D12Diagnostics(ED3D12Diagnostics diagnostics)
	{
		// Claim the right to apply the diagnostics. Only the first request applies them; later requests must match it.
		// A failed earlier attempt leaves the state unset, so claiming is retried until the state is settled.
		auto state = ProcessState();
		auto const value = static_cast<uint32_t>(diagnostics);
		for (;;)
		{
			// Matching an applied value is allowed so that independent modules can each state what they need.
			// A failed claim means another thread claimed first, so wait for its result before comparing it with this request.
			auto current = SettledState(state);
			if (current == 0)
			{
				if (state.compare_exchange_strong(current, PendingBit | value))
					break;

				continue;
			}
			if (current == (FixedBit | value))
				return;

			throw std::runtime_error(std::format(
				"Cannot set the D3D12 diagnostics to {} because they are already {} for this process. "
				"Configure them once, before creating any D3D12 device.",
				Describe(value), Describe(current & ValueMask)
			));
		}

		// Apply the diagnostics before publishing them. On failure, release the claim so that waiting threads do not wait forever.
		try
		{
			ApplyDiagnostics(diagnostics);
		}
		catch (...)
		{
			state.store(0);
			throw;
		}
		state.store(FixedBit | value);
	}

	// Return the D3D12 diagnostics for this process.
	ED3D12Diagnostics D3D12Diagnostics()
	{
		// Fix the diagnostics as 'None' if nothing has configured them, so that they cannot change after the caller depends on them.
		auto state = ProcessState();
		for (;;)
		{
			auto current = SettledState(state);
			if (current != 0)
				return static_cast<ED3D12Diagnostics>(current & ValueMask);
			if (state.compare_exchange_strong(current, FixedBit))
				return ED3D12Diagnostics::None;
		}
	}

	// Create a D3D12 device that uses the process diagnostics.
	D3DPtr<ID3D12Device4> CreateD3D12Device(IUnknown* adapter, D3D_FEATURE_LEVEL feature_level)
	{
		// Fix the diagnostics first, because enabling the debug layer after this device exists would remove it.
		auto const diagnostics = D3D12Diagnostics();
		D3DPtr<ID3D12Device4> device;
		Check(D3D12CreateDevice(adapter, feature_level, __uuidof(ID3D12Device4), (void**)device.address_of()));

		// D3D12 shares one device per adapter in a process, so this break policy applies to every user of the device.
		// Without a debugger a break ends the process. Warnings are often harmless, so only stop on them when someone can continue.
		if (AllSet(diagnostics, ED3D12Diagnostics::BreakOnErrors))
		{
			D3DPtr<ID3D12InfoQueue> info;
			Check(device->QueryInterface<ID3D12InfoQueue>(info.address_of()));
			Check(info->SetBreakOnSeverity(D3D12_MESSAGE_SEVERITY_CORRUPTION, TRUE));
			Check(info->SetBreakOnSeverity(D3D12_MESSAGE_SEVERITY_ERROR, TRUE));
			Check(info->SetBreakOnSeverity(D3D12_MESSAGE_SEVERITY_WARNING, IsDebuggerPresent()));
		}
		return device;
	}
}
