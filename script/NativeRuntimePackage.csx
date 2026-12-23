#nullable enable

using System;
using System.ComponentModel;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text.RegularExpressions;
using System.Xml.Linq;
using IOPath = System.IO.Path;

// Stages and validates the exact runtime closure declared by native library projects.
public static class NativeRuntimePackage
{
	// The command line tools carried by the package so that a consuming repository can cook content without a
	// checkout of this one, and the runtime libraries those tools load from their own directory.
	public static readonly IReadOnlyList<string> PackagedToolNames = ["p3d"];
	public static readonly IReadOnlyList<string> PackagedToolLibraries = ["gltf.dll"];

	// App-local files imported by the offline encoder; these must not enter the game runtime closure.
	public static IReadOnlyList<string> EncoderFiles(string platform)
	{
		// x86 exception handling is included in vcruntime140.dll.
		return platform == "x64"
			? ["p3d-encoder.dll", "msvcp140.dll", "vcomp140.dll", "vcruntime140.dll", "vcruntime140_1.dll"]
			: ["p3d-encoder.dll", "msvcp140.dll", "vcomp140.dll", "vcruntime140.dll"];
	}

	// List tool-owned files shared by the completeness check, fingerprint and SDK staging.
	private static IEnumerable<string> ToolFiles(string workspace, string platform, string config)
	{
		// Native runtime dependencies are checked and staged from their own manifests, not the converter's build directory.
		foreach (var name in PackagedToolNames)
			yield return PackagedToolPath(workspace, name, platform, config);

		// The encoder and its legal notice ship only with the offline converter.
		var output = IOPath.GetDirectoryName(PackagedToolPath(workspace, "p3d", platform, config))!;
		foreach (var file in EncoderFiles(platform))
			yield return IOPath.Combine(output, file);

		yield return IOPath.Combine(workspace, "projects", "tools", "p3d", "DirectXTex-LICENSE.txt");
	}

	// The Blender add-ons carried by the package, as directories under 'projects/tools/blender'. They are platform
	// independent Python, so they are staged once under 'tools/blender' rather than per runtime identifier.
	public static readonly IReadOnlyList<string> PackagedBlenderAddons = ["rylogic-procedural-animation", "rylogic-physics", "rylogic-asset-generator"];

	private const string IncludeDisposition = "Include";
	private const string ExcludeDisposition = "Exclude";
	private const uint LoadLibrarySearchDllLoadDir = 0x00000100;
	private const uint LoadLibrarySearchDefaultDirs = 0x00001000;
	private static readonly Regex m_dependency_pattern = new(@"^\s+(?<name>[^\\/:*?""<>|\s]+\.dll)\s*$", RegexOptions.Compiled | RegexOptions.IgnoreCase | RegexOptions.Multiline);

	// Removes generated project manifests before an aggregate build so omitted projects cannot be hidden by stale state.
	public static void ClearManifests(string workspace, IEnumerable<string> platforms, IEnumerable<string> configs)
	{
		foreach (var platform in platforms)
		{
			foreach (var config in configs)
			{
				foreach (var manifest_dir in new[]
				{
					RuntimeManifestDirectory(workspace, platform, config),
					LinkManifestDirectory(workspace, platform, config),
				})
				{
					if (Directory.Exists(manifest_dir))
						Directory.Delete(manifest_dir, recursive: true);
				}
			}
		}
	}

	// Stages the complete Rylogic.Native payload and proves that its runtime closure is loadable.
	public static string Stage(string workspace, string platform, string config, string output_dir, bool require_all_projects, IEnumerable<string>? link_configs = null)
	{
		// Use one canonical runtime closure while retaining configuration-specific native link assets.
		var runtime_assets = CollectRuntimeAssets(workspace, platform, config, require_all_projects);
		if (runtime_assets.Count == 0)
			throw new InvalidOperationException($"No declared native runtime assets are available for {platform}|{config}.");

		// Recreate a package-private staging directory so unrelated deployed files cannot leak into the archive.
		var staging_dir = PrepareStagingDirectory(workspace, output_dir);
		StageHeaders(workspace, staging_dir);
		StageProps(workspace, staging_dir);
		var runtime_dir = StageRuntimeAssets(platform, staging_dir, runtime_assets);
		StageTools(workspace, platform, config, staging_dir, runtime_dir);

		// Import and static libraries must match the consuming configuration even though the
		// published runtime DLL closure is the canonical Release build.
		foreach (var link_config in (link_configs ?? [config]).Distinct(StringComparer.OrdinalIgnoreCase))
		{
			StageLinkAssets(workspace, platform, link_config, staging_dir, require_all_projects);
		}
		return staging_dir;
	}

	// Returns a hash of every input that contributes to a staged package for one configuration, so an unchanged closure can be detected without staging it.
	// Requires a complete manifest, link-asset, and tool set; extra_inputs are additional files (for example a package nuspec) that also shape the package.
	public static string InputFingerprint(string workspace, string platform, string config, IEnumerable<string> extra_inputs)
	{
		// Collect each input under a stable key so that renamed, added, or removed files change the fingerprint as well as edited ones.
		var inputs = new SortedDictionary<string, string>(StringComparer.OrdinalIgnoreCase);
		foreach (var runtime_asset in CollectRuntimeAssets(workspace, platform, config, require_all_projects: true))
			inputs[$"runtime/{runtime_asset.Key}"] = runtime_asset.Value;

		// Link assets and tools are packaged beside the runtime closure, so they are inputs too.
		var link_manifest_dir = LinkManifestDirectory(workspace, platform, config);
		foreach (var project in DiscoverLinkProjects(workspace).Where(x => x.Disposition == IncludeDisposition))
		{
			var manifest_path = IOPath.Combine(link_manifest_dir, $"{project.ProjectName}.txt");
			foreach (var source_path in File.ReadLines(manifest_path).Select(x => x.Trim()).Where(x => x.Length != 0))
				inputs[$"link/{IOPath.GetFileName(source_path)}"] = source_path;
		}
		foreach (var file in ToolFiles(workspace, platform, config))
			inputs[$"tools/{IOPath.GetFileName(file)}"] = file;
		foreach (var addon_file in BlenderAddonFiles(workspace))
			inputs[$"tools/blender/{addon_file.Key}"] = addon_file.Value;

		// Headers, the package props, and caller-supplied package definition files complete the payload.
		var header_dir = IOPath.Combine(workspace, "include", "pr");
		foreach (var header_path in Directory.EnumerateFiles(header_dir, "*", SearchOption.AllDirectories))
			inputs[$"include/{IOPath.GetRelativePath(header_dir, header_path).Replace('\\', '/')}"] = header_path;
		foreach (var shader_source in ShaderSources(workspace))
			inputs[$"shaders/{shader_source.Key}"] = shader_source.Value;

		inputs["props/Rylogic.Native.props"] = IOPath.Combine(workspace, "tooling", "Rylogic.Native.props");
		foreach (var extra_input in extra_inputs)
			inputs[$"extra/{IOPath.GetFileName(extra_input)}"] = extra_input;

		// Hash each key with its file content so the result depends only on what would be packaged, not on file timestamps.
		using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
		foreach (var input in inputs)
		{
			using var stream = File.OpenRead(input.Value);
			hash.AppendData(System.Text.Encoding.UTF8.GetBytes($"{input.Key}\n"));
			hash.AppendData(SHA256.HashData(stream));
		}
		return Convert.ToHexString(hash.GetHashAndReset());
	}

	// Reports whether every included native project has a usable manifest so a local package selector can advance safely.
	public static bool HasCompleteManifestSet(string workspace, string platform, string config, out IReadOnlyList<string> unavailable_inputs)
	{
		var unavailable = new List<string>();
		var manifest_dir = RuntimeManifestDirectory(workspace, platform, config);

		// Require each package-owned project to have declared at least one available DLL from its latest build.
		foreach (var project in DiscoverRuntimeProjects(workspace).Where(x => x.Disposition == IncludeDisposition))
		{
			var manifest_path = IOPath.Combine(manifest_dir, $"{project.ProjectName}.txt");
			if (!File.Exists(manifest_path))
			{
				unavailable.Add($"missing manifest: {project.ProjectPath}");
				continue;
			}

			var source_paths = File.ReadLines(manifest_path)
				.Select(x => x.Trim())
				.Where(x => x.Length != 0 && string.Equals(IOPath.GetExtension(x), ".dll", StringComparison.OrdinalIgnoreCase))
				.ToList();
			if (source_paths.Count == 0)
			{
				unavailable.Add($"manifest declares no DLLs: {manifest_path}");
				continue;
			}

			foreach (var source_path in source_paths.Where(x => !File.Exists(x)))
				unavailable.Add($"missing runtime asset: {source_path}");
		}

		unavailable_inputs = unavailable;
		return unavailable.Count == 0;
	}

	// Reports whether every supported native link asset is available for one configuration.
	public static bool HasCompleteLinkAssetSet(string workspace, string platform, string config, out IReadOnlyList<string> unavailable_inputs)
	{
		var unavailable = new List<string>();
		var manifest_dir = LinkManifestDirectory(workspace, platform, config);
		foreach (var project in DiscoverLinkProjects(workspace).Where(x => x.Disposition == IncludeDisposition))
		{
			var manifest_path = IOPath.Combine(manifest_dir, $"{project.ProjectName}.txt");
			if (!File.Exists(manifest_path))
			{
				unavailable.Add($"missing link manifest: {project.ProjectPath}");
				continue;
			}

			var source_paths = File.ReadLines(manifest_path).Select(x => x.Trim()).Where(x => x.Length != 0).ToList();
			if (source_paths.Count == 0)
			{
				unavailable.Add($"manifest declares no link assets: {manifest_path}");
				continue;
			}

			foreach (var source_path in source_paths.Where(x => !File.Exists(x)))
				unavailable.Add($"missing link asset: {source_path}");
		}

		unavailable_inputs = unavailable;
		return unavailable.Count == 0;
	}

	// True when every packaged tool has been built for one configuration. A package missing a tool is incomplete
	// in the same way as one missing a runtime library.
	public static bool HasCompleteToolSet(string workspace, string platform, string config, out IReadOnlyList<string> unavailable_tools)
	{
		var unavailable = new List<string>();
		foreach (var source_path in ToolFiles(workspace, platform, config))
		{
			// A partial tool closure must not advance the consumer's version selector.
			if (!File.Exists(source_path))
				unavailable.Add($"missing tool: {source_path}");
		}

		unavailable_tools = unavailable;
		return unavailable.Count == 0;
	}

	// Returns the built location of a packaged tool. Applications use the project-local output convention rather
	// than the shared 'obj' tree that libraries use.
	public static string PackagedToolPath(string workspace, string tool_name, string platform, string config)
	{
		return IOPath.Combine(workspace, "projects", "tools", tool_name, "obj", platform, config, $"{tool_name}.exe");
	}

	// Confirms that the generated package contains exactly the staged build/runtime/tool payload.
	public static void ValidatePackage(string package_path, string staging_dir)
	{
		// Compare the archive with the private stage before checking required stable-package surfaces.
		using var package = ZipFile.OpenRead(package_path);
		var expected = Directory.EnumerateFiles(staging_dir, "*", SearchOption.AllDirectories)
			.Select(x => IOPath.GetRelativePath(staging_dir, x).Replace('\\', '/'))
			.Where(x => !string.Equals(x, ".complete", StringComparison.OrdinalIgnoreCase))
			.ToHashSet(StringComparer.OrdinalIgnoreCase);
		var actual = package.Entries
			.Where(x => !x.FullName.EndsWith("/", StringComparison.Ordinal))
			.Select(x => x.FullName.Replace('\\', '/'))
			.Where(x => x.StartsWith("build/", StringComparison.OrdinalIgnoreCase) || x.StartsWith("runtimes/", StringComparison.OrdinalIgnoreCase) || x.StartsWith("tools/", StringComparison.OrdinalIgnoreCase))
			.ToHashSet(StringComparer.OrdinalIgnoreCase);

		if (!expected.SetEquals(actual))
		{
			var missing = expected.Except(actual, StringComparer.OrdinalIgnoreCase).OrderBy(x => x);
			var unexpected = actual.Except(expected, StringComparer.OrdinalIgnoreCase).OrderBy(x => x);
			throw new InvalidOperationException($"Rylogic.Native package inventory mismatch. Missing: [{string.Join(", ", missing)}]. Unexpected: [{string.Join(", ", unexpected)}].");
		}

		// Stable C++ consumers build both configurations and may not substitute one ABI for the other.
		foreach (var config in new[] { "Debug", "Release" })
		{
			var prefix = $"build/native/lib/x64/{config}/";
			if (!actual.Any(x => x.StartsWith(prefix, StringComparison.OrdinalIgnoreCase)))
				throw new InvalidOperationException($"Rylogic.Native package is missing required x64|{config} native link assets under '{prefix}'.");
		}
	}

	// Discovers production DLL projects and requires each one to make an explicit release-package decision.
	private static List<RuntimeProject> DiscoverRuntimeProjects(string workspace)
	{
		var project_paths = Directory.EnumerateFiles(IOPath.Combine(workspace, "projects", "rylogic"), "*.vcxproj", SearchOption.AllDirectories)
			.Concat([
				IOPath.Combine(workspace, "sdk", "sqlite3", "sqlite.vcxproj"),
				IOPath.Combine(workspace, "sdk", "scintilla", "scintilla.vcxproj"),
			])
			.Distinct(StringComparer.OrdinalIgnoreCase);
		var projects = new List<RuntimeProject>();

		foreach (var project_path in project_paths)
		{
			var project = XDocument.Load(project_path);
			var is_dynamic_library = project.Descendants().Any(x => x.Name.LocalName == "ConfigurationType" && x.Value.Trim() == "DynamicLibrary");
			if (!is_dynamic_library)
				continue;

			var project_name = IOPath.GetFileNameWithoutExtension(project_path);
			var disposition = project.Descendants().LastOrDefault(x => x.Name.LocalName == "RylogicNativeRuntimePackage")?.Value.Trim();
			var reason = project.Descendants().LastOrDefault(x => x.Name.LocalName == "RylogicNativeRuntimePackageReason")?.Value.Trim();
			if (disposition is not (IncludeDisposition or ExcludeDisposition))
				throw new InvalidOperationException($"Dynamic library project must declare RylogicNativeRuntimePackage as Include or Exclude: {project_path}");
			if (disposition == ExcludeDisposition && string.IsNullOrWhiteSpace(reason))
				throw new InvalidOperationException($"Excluded native runtime project must declare RylogicNativeRuntimePackageReason: {project_path}");

			projects.Add(new RuntimeProject(project_path, project_name, disposition));
		}

		return projects;
	}

	// Include import libraries declared by packaged DLL projects and any explicitly packaged static libraries.
	private static List<LinkProject> DiscoverLinkProjects(string workspace)
	{
		var project_paths = Directory.EnumerateFiles(IOPath.Combine(workspace, "projects", "rylogic"), "*.vcxproj", SearchOption.AllDirectories)
			.Concat(Directory.EnumerateFiles(IOPath.Combine(workspace, "sdk"), "*.vcxproj", SearchOption.AllDirectories))
			.Distinct(StringComparer.OrdinalIgnoreCase);
		var projects = new List<LinkProject>();

		foreach (var project_path in project_paths)
		{
			var project = XDocument.Load(project_path);
			var project_name = IOPath.GetFileNameWithoutExtension(project_path);
			var disposition = project.Descendants().LastOrDefault(x => x.Name.LocalName == "RylogicNativeLinkPackage")?.Value.Trim();
			if (string.IsNullOrWhiteSpace(disposition))
				disposition = project.Descendants().LastOrDefault(x => x.Name.LocalName == "RylogicNativeRuntimePackage")?.Value.Trim();
			if (string.IsNullOrWhiteSpace(disposition))
				continue;
			if (disposition is not (IncludeDisposition or ExcludeDisposition))
				throw new InvalidOperationException($"Native link project must declare RylogicNativeLinkPackage as Include or Exclude: {project_path}");

			projects.Add(new LinkProject(project_path, project_name, disposition));
		}

		return projects;
	}

	// Rejects linked non-system dependencies that are absent from the staged runtime set.
	private static void ValidateDependencies(string staging_dir)
	{
		Tools.SetupVcEnvironment();
		var staged_names = Directory.EnumerateFiles(staging_dir, "*.dll")
			.Select(IOPath.GetFileName)
			.ToHashSet(StringComparer.OrdinalIgnoreCase);
		var unresolved = new List<string>();

		foreach (var dll_path in Directory.EnumerateFiles(staging_dir, "*.dll").OrderBy(x => x))
		{
			var (_, output) = Tools.Run(["dumpbin.exe", "/dependents", dll_path]);
			foreach (Match match in m_dependency_pattern.Matches(output))
			{
				var dependency = match.Groups["name"].Value;
				if (staged_names.Contains(dependency) || IsSystemDependency(dependency))
					continue;

				unresolved.Add($"{IOPath.GetFileName(dll_path)} -> {dependency}");
			}
		}

		if (unresolved.Count != 0)
			throw new InvalidOperationException($"Rylogic.Native has unresolved runtime dependencies:{Environment.NewLine}{string.Join(Environment.NewLine, unresolved.Select(x => $"  {x}"))}");
	}

	// Loads every staged DLL using package-local dependency resolution to catch missing dynamic prerequisites.
	private static void SmokeLoad(string staging_dir)
	{
		foreach (var dll_path in Directory.EnumerateFiles(staging_dir, "*.dll").OrderBy(x => x))
		{
			var module = NativeMethods.LoadLibraryEx(dll_path, IntPtr.Zero, LoadLibrarySearchDllLoadDir | LoadLibrarySearchDefaultDirs);
			if (module == IntPtr.Zero)
				throw new Win32Exception(Marshal.GetLastWin32Error(), $"Failed to load packaged native runtime '{dll_path}'");

			if (!NativeMethods.FreeLibrary(module))
				throw new Win32Exception(Marshal.GetLastWin32Error(), $"Failed to unload packaged native runtime '{dll_path}'");
		}
	}

	// Treats Windows system libraries as host prerequisites rather than package payload.
	private static bool IsSystemDependency(string dependency)
	{
		if (dependency.StartsWith("api-ms-win-", StringComparison.OrdinalIgnoreCase) || dependency.StartsWith("ext-ms-win-", StringComparison.OrdinalIgnoreCase))
			return true;

		return File.Exists(IOPath.Combine(Environment.SystemDirectory, dependency));
	}

	// Collects DLL payloads from project-owned runtime manifests.
	private static Dictionary<string, string> CollectRuntimeAssets(string workspace, string platform, string config, bool require_all_projects)
	{
		var projects = DiscoverRuntimeProjects(workspace);
		var manifest_dir = RuntimeManifestDirectory(workspace, platform, config);
		var missing_projects = new List<string>();
		var source_files = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);

		foreach (var project in projects.Where(x => x.Disposition == IncludeDisposition))
		{
			var manifest_path = IOPath.Combine(manifest_dir, $"{project.ProjectName}.txt");
			if (!File.Exists(manifest_path))
			{
				missing_projects.Add(project.ProjectPath);
				continue;
			}

			foreach (var source_path in File.ReadLines(manifest_path).Select(x => x.Trim()).Where(x => x.Length != 0))
			{
				if (!string.Equals(IOPath.GetExtension(source_path), ".dll", StringComparison.OrdinalIgnoreCase))
					continue;
				if (!File.Exists(source_path))
				{
					if (require_all_projects)
						throw new FileNotFoundException($"Declared native runtime asset is missing: {source_path}", source_path);

					Console.WriteLine($"Skipping unavailable Debug runtime asset: {source_path}");
					continue;
				}

				var filename = IOPath.GetFileName(source_path);
				if (source_files.TryGetValue(filename, out var existing_path) && !FilesEqual(existing_path, source_path))
					throw new InvalidOperationException($"Native runtime assets collide at '{filename}': '{existing_path}' and '{source_path}'");

				source_files[filename] = source_path;
			}
		}

		if (require_all_projects && missing_projects.Count != 0)
			throw new InvalidOperationException($"Native runtime manifests are missing for:{Environment.NewLine}{string.Join(Environment.NewLine, missing_projects.Select(x => $"  {x}"))}{Environment.NewLine}Build AllNative before creating a Release package.");

		return source_files;
	}

	// Copies the public native header tree into the package layout expected by C++ consumers.
	private static void StageHeaders(string workspace, string staging_dir)
	{
		var source_dir = IOPath.Combine(workspace, "include", "pr");
		var target_dir = IOPath.Combine(staging_dir, "build", "native", "include", "pr");
		CopyDirectory(source_dir, target_dir);

		// Public shader headers such as forward_pixel.hlsli include the internal View3D HLSL sources by their 'view3d-12/src/shaders/hlsl' path.
		var shader_dir = IOPath.Combine(staging_dir, "build", "native", "include");
		foreach (var shader_source in ShaderSources(workspace))
		{
			// Recreate each source at its include-relative path.
			var target_path = IOPath.Combine(shader_dir, shader_source.Key);
			Directory.CreateDirectory(IOPath.GetDirectoryName(target_path) ?? throw new InvalidOperationException("Unable to determine the shader staging directory."));
			File.Copy(shader_source.Value, target_path, overwrite: true);
		}
	}

	// Returns the View3D HLSL sources that public shader headers include, keyed by their include-relative path ('view3d-12/src/shaders/hlsl/...').
	private static IEnumerable<KeyValuePair<string, string>> ShaderSources(string workspace)
	{
		// Take only shader sources; generated compiler outputs in the same tree are not part of the include contract.
		var include_root = IOPath.Combine(workspace, "projects", "rylogic");
		var source_dir = IOPath.Combine(include_root, "view3d-12", "src", "shaders", "hlsl");
		return Directory.EnumerateFiles(source_dir, "*", SearchOption.AllDirectories)
			.Where(x => IOPath.GetExtension(x) is ".hlsl" or ".hlsli")
			.Select(x => KeyValuePair.Create(IOPath.GetRelativePath(include_root, x).Replace('\\', '/'), x));
	}

	// Copies the package-root props file that exposes include/lib/runtime locations without auto-linking.
	private static void StageProps(string workspace, string staging_dir)
	{
		var source_path = IOPath.Combine(workspace, "tooling", "Rylogic.Native.props");
		var target_path = IOPath.Combine(staging_dir, "build", "Rylogic.Native.props");
		Directory.CreateDirectory(IOPath.GetDirectoryName(target_path) ?? throw new InvalidOperationException("Unable to determine the props staging directory."));
		File.Copy(source_path, target_path, overwrite: true);
	}

	// Copies runtime DLLs into their NuGet runtime folder and validates that the staged closure is loadable.
	private static string StageRuntimeAssets(string platform, string staging_dir, IReadOnlyDictionary<string, string> runtime_assets)
	{
		var runtime_dir = IOPath.Combine(staging_dir, "runtimes", $"win-{platform}", "native");
		Directory.CreateDirectory(runtime_dir);
		foreach (var runtime_asset in runtime_assets.OrderBy(x => x.Key, StringComparer.OrdinalIgnoreCase))
			File.Copy(runtime_asset.Value, IOPath.Combine(runtime_dir, runtime_asset.Key), overwrite: true);

		ValidateDependencies(runtime_dir);
		SmokeLoad(runtime_dir);
		return runtime_dir;
	}

	// Copies explicitly declared import and static libraries into the configuration-specific consumer lib folder.
	private static void StageLinkAssets(string workspace, string platform, string config, string staging_dir, bool require_all_projects)
	{
		var target_dir = IOPath.Combine(staging_dir, "build", "native", "lib", platform, config);
		Directory.CreateDirectory(target_dir);
		var manifest_dir = LinkManifestDirectory(workspace, platform, config);
		foreach (var project in DiscoverLinkProjects(workspace).Where(x => x.Disposition == IncludeDisposition))
		{
			var manifest_path = IOPath.Combine(manifest_dir, $"{project.ProjectName}.txt");
			if (!File.Exists(manifest_path))
			{
				if (require_all_projects)
					throw new InvalidOperationException($"Native link manifest is missing: {project.ProjectPath}");
				continue;
			}

			foreach (var source_path in File.ReadLines(manifest_path).Select(x => x.Trim()).Where(x => x.Length != 0))
			{
				if (!File.Exists(source_path))
				{
					if (require_all_projects)
						throw new FileNotFoundException($"Declared native link asset is missing: {source_path}", source_path);
					continue;
				}

				File.Copy(source_path, IOPath.Combine(target_dir, IOPath.GetFileName(source_path)), overwrite: true);
			}
		}
	}

	// Stages command line tools with the runtime libraries they load from their own directory.
	private static void StageTools(string workspace, string platform, string config, string staging_dir, string runtime_dir)
	{
		var target_dir = IOPath.Combine(staging_dir, "tools", $"win-{platform}");
		Directory.CreateDirectory(target_dir);
		foreach (var library in PackagedToolLibraries)
		{
			var source_path = IOPath.Combine(runtime_dir, library);
			if (!File.Exists(source_path))
				throw new FileNotFoundException($"Tool dependency is not present in the staged runtime closure: {library}", source_path);

			File.Copy(source_path, IOPath.Combine(target_dir, library), overwrite: true);
		}

		foreach (var source_path in ToolFiles(workspace, platform, config))
		{
			// Each SDK tool directory is independently usable, without the source tree or installed development tools.
			if (!File.Exists(source_path))
				throw new FileNotFoundException($"Packaged tool file is missing for {platform}|{config}: {source_path}", source_path);

			File.Copy(source_path, IOPath.Combine(target_dir, IOPath.GetFileName(source_path)), overwrite: true);
		}

		// Blender add-ons are shared by every platform, so they sit beside the platform tool folders.
		var blender_dir = IOPath.Combine(staging_dir, "tools", "blender");
		foreach (var addon_file in BlenderAddonFiles(workspace))
		{
			var target_path = IOPath.Combine(blender_dir, addon_file.Key);
			Directory.CreateDirectory(IOPath.GetDirectoryName(target_path) ?? throw new InvalidOperationException("Unable to determine the add-on staging directory."));
			File.Copy(addon_file.Value, target_path, overwrite: true);
		}
	}

	// Returns the source files of the packaged Blender add-ons, keyed by their path relative to 'projects/tools/blender'.
	private static IEnumerable<KeyValuePair<string, string>> BlenderAddonFiles(string workspace)
	{
		// Only Python sources and their JSON data files are packaged; byte-code caches written by a local Blender session are machine state.
		var addons_root = IOPath.Combine(workspace, "projects", "tools", "blender");
		foreach (var addon_name in PackagedBlenderAddons)
		{
			var addon_dir = IOPath.Combine(addons_root, addon_name);
			if (!Directory.Exists(addon_dir))
				throw new DirectoryNotFoundException($"Packaged Blender add-on is missing: {addon_dir}");

			var source_paths = Directory.EnumerateFiles(addon_dir, "*.py", SearchOption.AllDirectories).Concat(Directory.EnumerateFiles(addon_dir, "*.json", SearchOption.AllDirectories));
			foreach (var source_path in source_paths.OrderBy(x => x, StringComparer.OrdinalIgnoreCase))
				yield return KeyValuePair.Create(IOPath.GetRelativePath(addons_root, source_path).Replace('\\', '/'), source_path);
		}
	}

	// Recursively copies a directory tree into the staging layout.
	private static void CopyDirectory(string source_dir, string target_dir)
	{
		Directory.CreateDirectory(target_dir);
		foreach (var directory in Directory.EnumerateDirectories(source_dir, "*", SearchOption.AllDirectories))
			Directory.CreateDirectory(IOPath.Combine(target_dir, IOPath.GetRelativePath(source_dir, directory)));
		foreach (var file in Directory.EnumerateFiles(source_dir, "*", SearchOption.AllDirectories))
		{
			var relative = IOPath.GetRelativePath(source_dir, file);
			var destination = IOPath.Combine(target_dir, relative);
			Directory.CreateDirectory(IOPath.GetDirectoryName(destination) ?? throw new InvalidOperationException($"Unable to determine the destination directory for '{destination}'"));
			File.Copy(file, destination, overwrite: true);
		}
	}

	// Creates a clean staging directory only within the repository's generated NuGet area.
	private static string PrepareStagingDirectory(string workspace, string output_dir)
	{
		var allowed_root = IOPath.GetFullPath(IOPath.Combine(workspace, "obj", "nuget", "Rylogic.Native")) + IOPath.DirectorySeparatorChar;
		var staging_dir = IOPath.GetFullPath(output_dir);
		if (!staging_dir.StartsWith(allowed_root, StringComparison.OrdinalIgnoreCase))
			throw new InvalidOperationException($"Native package staging must remain under '{allowed_root}': {staging_dir}");

		if (Directory.Exists(staging_dir))
			Directory.Delete(staging_dir, recursive: true);

		Directory.CreateDirectory(staging_dir);
		return staging_dir;
	}

	// Returns the build-generated runtime-manifest directory for one native configuration.
	private static string RuntimeManifestDirectory(string workspace, string platform, string config)
	{
		return IOPath.Combine(workspace, "obj", "native-runtime-manifests", platform, config);
	}

	// Returns the build-generated native-link-manifest directory for one native configuration.
	private static string LinkManifestDirectory(string workspace, string platform, string config)
	{
		return IOPath.Combine(workspace, "obj", "native-link-manifests", platform, config);
	}

	// Compares duplicate-named artifacts without trusting timestamps.
	private static bool FilesEqual(string lhs, string rhs)
	{
		if (string.Equals(IOPath.GetFullPath(lhs), IOPath.GetFullPath(rhs), StringComparison.OrdinalIgnoreCase))
			return true;

		var lhs_info = new FileInfo(lhs);
		var rhs_info = new FileInfo(rhs);
		if (lhs_info.Length != rhs_info.Length)
			return false;

		using var lhs_stream = File.OpenRead(lhs);
		using var rhs_stream = File.OpenRead(rhs);
		return SHA256.HashData(lhs_stream).SequenceEqual(SHA256.HashData(rhs_stream));
	}

	// Captures the package decision for one production DLL project.
	private sealed record RuntimeProject(string ProjectPath, string ProjectName, string Disposition);

	// Captures the package decision for one explicit native link-asset project.
	private sealed record LinkProject(string ProjectPath, string ProjectName, string Disposition);

	// Provides the Windows loader operations used by package smoke validation.
	private static class NativeMethods
	{
		[DllImport("kernel32.dll", EntryPoint = "LoadLibraryExW", CharSet = CharSet.Unicode, SetLastError = true)]
		public static extern IntPtr LoadLibraryEx(string file_name, IntPtr file, uint flags);

		[DllImport("kernel32.dll", SetLastError = true)]
		[return: MarshalAs(UnmanagedType.Bool)]
		public static extern bool FreeLibrary(IntPtr module);
	}
}
