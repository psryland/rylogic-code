#! "net10.0"
#nullable enable
using System.IO.Compression;
using System.Net.Http;
using System.Runtime.CompilerServices;
using System.Security.Cryptography;

// Fetches a pinned ffmpeg build into 'bin\'. ffmpeg is a local authoring and testing tool only; it is never redistributed.
// The ffmpeg version is part of the audio render-cache key, so pin a release whose download is permanent (GyanD/codexffmpeg release tags are).
const string version = "9.1";
const string archive_name = $"ffmpeg-{version}-essentials_build";
const string url = $"https://github.com/GyanD/codexffmpeg/releases/download/{version}/{archive_name}.zip";
const string sha256 = "b9bbbb3acece000cbeec994f856649354e52c773807841e78908374b24d658fd";

var sdk_dir = Path.GetDirectoryName(ThisFile())!;
var bin_dir = Path.Combine(sdk_dir, "bin");
var exe_path = Path.Combine(bin_dir, "ffmpeg.exe");
var version_path = Path.Combine(bin_dir, "version.txt");

// Skip the download when the pinned version is already in place
if (File.Exists(exe_path) && File.Exists(version_path) && File.ReadAllText(version_path).Trim() == version)
{
	// Touch the exe so an MSBuild incremental check against this script sees an up-to-date output
	File.SetLastWriteTimeUtc(exe_path, DateTime.UtcNow);
	return;
}

// Download the archive, then verify its hash so a replaced or corrupted download is never used
var zip_path = Path.Combine(sdk_dir, $"{archive_name}.zip");
if (!File.Exists(zip_path) || Hash(zip_path) != sha256)
{
	// Stream to disk because the archive is over 100 MB
	Console.WriteLine($"Downloading {url}...");
	var http = new HttpClient { Timeout = TimeSpan.FromMinutes(30) };
	http.DefaultRequestHeaders.UserAgent.ParseAdd("rylogic-code-sdk");
	using (var response = await http.GetAsync(url, HttpCompletionOption.ResponseHeadersRead))
	using (var file = File.Create(zip_path))
	{
		response.EnsureSuccessStatusCode();
		await response.Content.CopyToAsync(file);
	}
	http.Dispose();

	var actual = Hash(zip_path);
	if (actual != sha256)
		throw new InvalidDataException($"{zip_path} has SHA256 {actual}, expected {sha256}.");
}

// Extract only the needed files into a staging folder, then swap it in so an interrupted extract never looks complete
var staging_dir = bin_dir + ".tmp";
if (Directory.Exists(staging_dir))
	Directory.Delete(staging_dir, recursive: true);

Directory.CreateDirectory(staging_dir);
using (var zip = ZipFile.OpenRead(zip_path))
{
	// Map archive entries to output names. The licence must travel with the binary.
	(string Entry, string Output)[] files = [
		($"{archive_name}/bin/ffmpeg.exe", "ffmpeg.exe"),
		($"{archive_name}/LICENSE", "LICENSE.txt"),
		($"{archive_name}/README.txt", "README.txt"),
	];
	foreach (var (entry_name, output) in files)
	{
		var entry = zip.GetEntry(entry_name) ?? throw new InvalidDataException($"{zip_path} does not contain {entry_name}.");
		entry.ExtractToFile(Path.Combine(staging_dir, output));
	}
}
File.WriteAllText(Path.Combine(staging_dir, "version.txt"), version);
File.SetLastWriteTimeUtc(Path.Combine(staging_dir, "ffmpeg.exe"), DateTime.UtcNow);

// Replace any previous version, and drop the large archive once extracted
if (Directory.Exists(bin_dir))
	Directory.Delete(bin_dir, recursive: true);

Directory.Move(staging_dir, bin_dir);
File.Delete(zip_path);
Console.WriteLine($"ffmpeg {version} -> {exe_path}");

// Lower-case hex SHA256 of a file
static string Hash(string path)
{
	// Stream the file so the large archive is not loaded into memory
	using var stream = File.OpenRead(path);
	return Convert.ToHexStringLower(SHA256.HashData(stream));
}

// Resolve SDK paths relative to this script, independent of the caller's working directory.
static string ThisFile([CallerFilePath] string path = "")
{
	// dotnet-script can run a cached assembly located outside the checkout.
	return path;
}
