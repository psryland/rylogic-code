#! "net10.0"
#nullable enable
using System.Diagnostics;
using System.Runtime.CompilerServices;

// Pin the peeled may2026 release commit, not a moving branch or tag.
const string revision = "4feb3e11a020f35b796fc769a74216a555d4f5ef";
var sdk_dir = Path.GetDirectoryName(ThisFile())!;
var source = Path.Combine(sdk_dir, "upstream");
var platforms = Args.Count == 0 ? new[] { "x64" } : Args.Distinct().ToArray();

// Reuse a complete checkout offline. A changed pin or interrupted first fetch must finish before configuring either architecture.
Directory.CreateDirectory(source);
if (!Directory.Exists(Path.Combine(source, ".git")))
	Run(source, "git", "init", "--quiet");

if (!File.Exists(Path.Combine(source, "DirectXTex", "DirectXTex.h")) || Run(source, "git", "rev-parse", "HEAD") != revision)
{
	// Fetch exactly one immutable revision; checkout reports conflicting local changes rather than discarding them.
	Run(source, "git", "fetch", "--depth=1", "https://github.com/microsoft/DirectXTex.git", revision);
	Run(source, "git", "checkout", "--detach", revision);
}

foreach (var platform in platforms)
{
	// The encoder has a C ABI and always uses the optimized DLL CRT, including when its caller is a Debug build.
	var arch = platform switch { "x64" => "x64", "x86" => "Win32", _ => throw new ArgumentOutOfRangeException(nameof(platform), platform, "Expected x64 or x86.") };
	var build = Path.Combine(sdk_dir, "build", platform);
	Run(sdk_dir, "cmake", "-S", source, "-B", build, "-G", "Visual Studio 18 2026", "-A", arch, "-T", "v145",
		"-DBUILD_SHARED_LIBS=OFF", "-DBUILD_TOOLS=OFF", "-DBUILD_SAMPLE=OFF", "-DBUILD_DX11=OFF", "-DBUILD_DX12=OFF", "-DBC_USE_OPENMP=ON",
		"-DCMAKE_REQUIRE_FIND_PACKAGE_OpenMP=TRUE", "-DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreadedDLL", "-DCMAKE_VS_GLOBALS=ImportDirectoryBuildProps=false;ImportDirectoryBuildTargets=false"
	);
	Run(sdk_dir, "cmake", "--build", build, "--config", "Release", "--target", "DirectXTex", "--parallel");
}

// Resolve SDK paths relative to this script, independent of the caller's working directory.
static string ThisFile([CallerFilePath] string path = "")
{
	// dotnet-script can run a cached assembly located outside the checkout.
	return path;
}

// Run an SDK bootstrap command, preserving its diagnostics and failing before consuming an incomplete output.
static string Run(string directory, string command, params string[] args)
{
	// Pass arguments separately so paths containing spaces remain one argument.
	var info = new ProcessStartInfo(command) { WorkingDirectory = directory, UseShellExecute = false, RedirectStandardOutput = true };
	foreach (var arg in args)
		info.ArgumentList.Add(arg);

	// Stderr stays on the console. Keep stdout available for checking the source revision.
	using var process = Process.Start(info) ?? throw new InvalidOperationException($"Could not start {command}.");
	var output = process.StandardOutput.ReadToEnd();
	process.WaitForExit();
	Console.Write(output);
	if (process.ExitCode != 0)
		throw new InvalidOperationException($"{command} {string.Join(" ", args)} failed with exit code {process.ExitCode}.");

	return output.Trim();
}
