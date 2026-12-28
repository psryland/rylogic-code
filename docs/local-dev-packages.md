# Local development packages

Debug builds of the managed Rylogic libraries consume the native libraries through the `Rylogic.Native` NuGet package, the same way external users do.
To let local native changes flow into managed Debug builds without a release, every Debug|x64 build publishes a local development version of
`Rylogic.Native` into a local feed and the NuGet cache. This document describes how that works and what a fresh machine needs.

Release packages are a separate process; see [`.github/nuget-release.md`](../.github/nuget-release.md).

## Fresh machine setup

1. Install Visual Studio 2026 with the C++ desktop workload, the .NET 10 SDK, and `dotnet-script` (`dotnet tool install -g dotnet-script`).
2. Clone the repository and run `dotnet-script ./script/Build.csx -project AllNative -build` to publish a local development version of
   `Rylogic.Native`.
3. Restore and build `Rylogic.sln` in `Debug|x64`.

No manual package steps are needed:

- `nuget.config` registers the local feeds `lib\packages`, `lib\packages\debug`, and `lib\packages\release`. Their folders are kept in git
  (`.gitkeep`) so restore never fails because a local source is missing.
- `nuget.config` also registers `MicrosoftProtectedNuGet`, a protected proxy of nuget.org, for third-party packages. Do not add `api.nuget.org`
  directly; machines that block it will fail to restore.
- Until the first native Debug build publishes a development version, managed projects restore the stable `Rylogic.Native` version
  (`$(RylogicLibraryVersion)`) from the feeds. After a version bump, that version is not on the feeds until it is released, so restoring
  the solution first fails. Build the native projects first, as in step 2. At run time, Debug builds still load the freshly built native DLLs
  from `lib\x64\Debug`.

## How a development version is published

```mermaid
flowchart LR
    A[Native projects<br/>audio, fbx, gltf, imgui, physics,<br/>scintilla, sqlite, view3d-12, view3d-ui, p3d] --> B[Rylogic.Native.Dev.vcxproj]
    B -->|inputs changed| C[Stage, pack, sync]
    C --> D[lib\packages\debug and NuGet cache]
    C --> E[lib\packages\local\versions\Rylogic.Native.props]
    E --> F[Managed Debug projects restore this version]
    B -->|inputs unchanged| G[Skip: up to date]
```

- **One publish point.** `tooling\nuget\Rylogic.Native.Dev.vcxproj` (in `Rylogic.sln` under `Rylogic`) is the only project that publishes
  `Rylogic.Native` during a build. It references every project that contributes to the package, so all of them have finished building before it
  stages anything. A validation target fails the build if a project sets `RylogicNativeRuntimePackage` or `RylogicNativeLinkPackage` to `Include`
  but is not referenced by the aggregator.
- **Staging.** `script\StageNativeRuntimePackage.csx` copies the runtime DLLs, link libraries, tools, headers, and `tooling\Rylogic.Native.props` into
  a version-private folder under `obj\nuget\Rylogic.Native\x64\Debug\`. Each native project writes a runtime manifest when it builds; if any
  manifest or output is missing, the script reports what is missing and nothing is published.
- **Skip unchanged inputs.** The script hashes the content of every input and compares it with `obj\nuget\Rylogic.Native\x64\Debug\published.txt`
  (fingerprint, then version). When nothing changed and the published version is still in the NuGet cache, it prints
  `Rylogic.Native <version> is up to date.` and the build does not create a new version.
- **Versioning.** Each publish is `$(RylogicLibraryVersion)-dev.<UTC yyyyMMddHHmmssfff>`. NuGet treats a cached version as immutable, so changed
  content always needs a new version number.
- **Pointer.** `PublishLocalPackageVersion` writes the new version to `lib\packages\local\versions\Rylogic.Native.props` (and the central
  `lib\packages\local\packages\rylogic.native.props`). `Directory.Build.props` imports it for Debug `.csproj` builds as `$(RylogicNativePackageVersion)`.
  The pointer only moves forward, under a cross-process mutex.
- **Cache retention.** After the pointer advances, older owned development versions are removed from the NuGet cache, keeping the new version
  and the one it replaced. Managed projects in the same build restored against the replaced version before the publish, so it must stay available.
  Several checkouts can share one NuGet cache, so each publish registers its pointer file in `<cache>\rylogic.native\.local-pointers.txt`, and
  cleanup keeps every version that a registered pointer still names. A checkout registers when it publishes, so after clearing the cache (or
  before a checkout's first publish with this rule) its version is protected only once it publishes again.
  Versions that are in use (for example a DLL loaded by a running process) are left alone and removed by a later publish.

Building a single native project in Visual Studio does not refresh the package. Build `Rylogic.Native.Dev` (or the solution) to publish.

## Cooking material textures

The SDK's `tools\win-x64\p3d.exe` ships with an optimized CPU encoder, its app-local VC/OpenMP libraries and the DirectXTex MIT notice.
They are offline tools, not game runtime dependencies. `Build.csx` prepares DirectXTex from pinned upstream source for each p3d platform.
For a direct Visual Studio/MSBuild build, run `dotnet-script sdk\directxtex\_get.csx -- x64` first (use `x86` for Win32).
The script uses Git, CMake with the VS 2026 generator, and v145 to build only the optimized static CPU/OpenMP library, also used by Debug cooks.

- Set `P3D_COMPRESS_MATERIAL_MAPS=1` **for the converter process** to cook model PNG/JPEG images to single-level DDS. Diffuse and emissive
  use BC7 sRGB with up to four codes RMS across RGB. Opaque views ignore source alpha; mask and blend views require every alpha code to
  match. Model normals use BC5 XY: both stock PBR paths reconstruct positive Z. At unit scale each level must average at most 2° of error,
  with at least 99% of texels within 10°. This does not apply to detail slope or height maps that use additional components.
  Opaque colour and normal bitmaps are filtered up to the next multiple of four on each axis as needed before screening. A failed quality
  check or incompatible layout writes uncompressed DDS at the original size, preserving single-channel grayscale and high-bit-depth data.
  Packed scalar lanes use BC4/BC5 with the P3D view's original lane order and white-component flags. `P3D_PACK_LINEAR_MAPS=1` alone still
  selects lossless material packing. Existing DDS inputs keep their levels and can reuse the original DDS on rejection.
- Set `P3D_TEXTURE_CACHE` to a writable directory to reuse encoded backings and rejection decisions across model conversions. Entries are
  content- and recipe-addressed. The `dxtex211-v4` recipe separates opaque and alpha-bearing uses of the same source; identical output bytes
  still share a backing. Existing entries do not need to be deleted. Ordinary local and UNC cache paths support long filenames, including the temporary suffix used before publishing.
  It is safe to remove the directory between runs. This cache is not part of the shipped game assets.
- For a single uncompressed linear `B8G8R8A8_UNORM` level with straight alpha, run `p3d -CookTexture bgra <WIC-image> <output.dds>`.
- For standalone assets with mips, run `p3d -CookTexture mask|normal|colour <WIC-image|input.dds> <output.dds> [roughness-WIC]`. `mask` uses **red**
  (not luminance); `normal` preserves linear XYZ without reconstructing or normalizing Z. `colour` uses sRGB RGB and straight linear A.
  A same-size roughness bitmap can supply the alpha channel for a WIC colour input. Supported sources are 8-bit RGB(A) bitmaps or compatible
  uncompressed 2D DDS; a mask/roughness source can also be 8-bit grayscale. WIC bitmaps get a full chain (box filtering for power-of-two
  dimensions); every DDS level is retained rather than regenerated. Model conversion does not add levels to material bitmaps.
- Standalone compression and model scalar maps require exact alpha, at most 16 codes peak error and 3 codes RMS per stored
  RGB/data component, and for standalone XYZ normals at most 3° direction error at each texel. A quality failure or non-block-aligned base
  size writes an uncompressed DDS with the same levels. Both standalone outcomes succeed;
  decoding, unsupported input and I/O errors fail. Use `View3d.Texture.FromMemory(dds, options)` to upload the result without restating its layout.

## Opting out

Set `RylogicGeneratePackageOnBuild=false` to skip local package publishing, for example in `Directory.Build.user.props` (see
`Directory.Build.user.props.template`) or with `Build.csx -nopack`. Managed Debug builds then keep using the last published version.

## Troubleshooting

- **`NETSDK1064: Package Rylogic.Native, version 2.x.y-dev.N was not found`**: the restored version is no longer in the NuGet cache. Build
  `Rylogic.Native.Dev` (Debug|x64) to publish a fresh version, then restore again.
- **The aggregator reports an incomplete closure**: build the listed projects, or the whole solution, in Debug|x64.
- **The aggregator republishes on every build**: some input is rewritten with different bytes on each build. Compare file hashes before and
  after a no-change build to find it, and make the producing target incremental (`Inputs`/`Outputs`) rather than suppressing the publish.

## Rules for changing the build

These rules keep parallel (`/m`) and Visual Studio builds race-free:

- Never publish or delete shared outputs (packages, caches, version pointers, files under `lib\`) from per-project targets. Publish from a single
  project that depends on every producer.
- Never delete an artifact that a restore earlier in the same build may have resolved. Keep at least the previous version.
- Make publish steps idempotent: compare a content hash of the inputs and skip when unchanged. Keep version pointers monotonic.
- Custom targets that produce files must declare `Inputs` and `Outputs` so an unchanged build does not rewrite them.
- To add a project to `Rylogic.Native`, set its packaging property to `Include` and add a `ProjectReference` to `Rylogic.Native.Dev.vcxproj`.
- Verify build changes with two consecutive `/m` builds of `Rylogic.sln`: the first must succeed, and the second must report the package as up to date.
