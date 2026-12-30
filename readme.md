# Rylogic Code

This repository contains the Rylogic Ltd libraries, desktop applications, and development tools.
It is public so that the source for released Rylogic projects is available, alongside experiments
and work in progress. The code is actively developed and frequently refactored; not every project
is a finished product or maintained to the same level.

## Where to start

- **C++ libraries:** [include/pr](include/pr) contains the public headers for utilities, maths,
  geometry, collision, GPU compute, physics, audio, and the DirectX 12 renderer.
- **.NET libraries:** [projects/rylogic](projects/rylogic) contains assemblies such as
  `Rylogic.Core`, `Rylogic.Windows`, `Rylogic.Gui.WPF`, `Rylogic.D3D12`, `Rylogic.Gfx`,
  `Rylogic.Audio`, and `Rylogic.Physics`, together with the native library projects.
- **Applications:** [LDraw](projects/apps/LDraw) is the 3D visualisation application;
  [RyLogViewer](projects/apps/RyLogViewer) is the log viewer. Other applications and experiments
  live in [projects/apps](projects/apps).
- **Editor extensions:** [typescript/projects](typescript/projects) includes the VS Code
  text-aligner and LDraw script tooling.
- **Python:** [py-rylogic](projects/rylogic/py-rylogic) contains the Python bindings.

## Project structure

```text
rylogic-code
|-- include/pr         Public C++ headers and interfaces
|-- projects
|   |-- rylogic        Native libraries and .NET assemblies
|   |-- apps           Desktop applications and experiments
|   |-- tests          Test runners, testbeds, and sample applications
|   |-- tools          Command-line tools and development utilities
|-- typescript
|   |-- projects       TypeScript projects and VS Code extensions
|   |-- rylogic        Shared TypeScript code
|-- script             Build, setup, packaging, and deployment scripts
|-- tooling
|   |-- props          Shared MSBuild property sheets
|   |-- targets        Shared MSBuild targets
|   |-- tasks          Build-task implementations
|   |-- nuget          NuGet packaging projects and templates
|-- docs               Development guides and subsystem plans
|-- sdk                Third-party libraries and dependency-fetch scripts
|-- tools              Supporting binaries and utilities
|-- miscellaneous      How-tos, templates, licences, and other resources
|-- obj                Generated build intermediates and logs
|-- lib                Built libraries and local package feeds
|-- bin                Application outputs
|-- Rylogic.sln        Repository-wide Visual Studio solution
```

C++ consumers should add `include` to their include path. Rylogic headers use paths relative
to that directory, for example `#include "pr/math/math.h"`. Native implementations and their
project files live under `projects/rylogic`.

## Building

The main build targets Windows. Install Visual Studio 2026 with the C++ desktop workload
(MSBuild and the v145 toolset), a Windows 10 SDK, the .NET 10 SDK, and PowerShell.
Managed libraries generally target `net10.0-windows` and .NET Framework 4.8.1 (`net481`).

From the repository root:

1. Run `pwsh -File .\script\Setup.ps1` to check the .NET SDK and install or update `dotnet-script`.
2. Review `script\UserVars.csx` and use `script\UserVars.json` for local build-path customisation
   where needed.
3. Build with `dotnet-script .\script\Build.csx -project All -platform x64 -config Debug -build`,
   or open `Rylogic.sln` in Visual Studio.

The build script builds native projects before managed projects. SDK dependencies are fetched
automatically on the first build; individual native projects also fetch their required SDKs
when missing. The optional AI stack (Vulkan and llama.cpp) additionally requires CMake on PATH.
For a fresh Visual Studio setup, build the native projects first so managed Debug restores can
use their local packages; see [local development packages](docs/local-dev-packages.md).

To build a smaller selection or list the available project names:

```powershell
dotnet-script .\script\Build.csx -project LDraw -platform x64 -config Debug -build
dotnet-script .\script\Build.csx -project
```

For faster local Visual Studio builds, copy `Directory.Build.user.props.template` to
`Directory.Build.user.props` and review its opt-in settings. Build logs are written under
`obj\build`; the `native.errors.log` and `managed.errors.log` files isolate failures.

## Further documentation

- [Local development packages](docs/local-dev-packages.md): native/.NET development builds and package flow.
- [NuGet releases](.github/nuget-release.md): release packaging and publishing.
- [PIX instrumentation and capture modes](docs/pix-instrumentation.md): renderer, compute, and physics diagnostics.
- [Subsystem plans](docs): design and implementation notes for audio, physics, and particles.

Detailed setup, diagnostics, and subsystem internals belong in `docs` or the associated project
folder; this README is the starting point for navigating the repository.

## License

See the [repository licence](miscellaneous/licenses/license.txt) and any project-specific or
third-party licence notices.
