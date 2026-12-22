. (Join-Path $PSScriptRoot '..\Select-CIProjects.ps1')

# Create a small solution with project references, solution-only edges, and a packaging aggregate.
function New-CIFixture([string]$Root)
{
	$definitions = @(
		@{ Name = 'core'; References = @() },
		@{ Name = 'app'; References = @('core', 'other') },
		@{ Name = 'consumer'; References = @(); SolutionDependencies = @('app') },
		@{ Name = 'other'; References = @() },
		@{ Name = 'other_app'; References = @('other') },
		@{ Name = 'p3d'; References = @() },
		@{ Name = 'code_sync'; References = @() },
		@{ Name = 'linked'; References = @(); Source = '$(RylogicRoot)projects\core\shared.cpp' },
		@{ Name = 'aggregate'; References = @('core', 'app', 'consumer', 'other', 'linked') }
	)
	$paths = @{}
	$ids = @{}
	foreach ($definition in $definitions)
	{
		$name = $definition.Name
		$paths[$name] = "projects\$name\$name.vcxproj"
		if ($name -eq 'aggregate')
		{
			$paths[$name] = 'tooling\nuget\Rylogic.Native.Dev.vcxproj'
		}
		if ($name -eq 'p3d')
		{
			$paths[$name] = 'projects\tools\p3d\p3d.vcxproj'
		}
		if ($name -eq 'code_sync')
		{
			$paths[$name] = 'projects\tools\code_sync\code_sync.vcxproj'
		}
		$ids[$name] = '{' + [guid]::NewGuid().ToString().ToUpperInvariant() + '}'
	}
	$solution = @('Microsoft Visual Studio Solution File, Format Version 12.00')
	foreach ($definition in $definitions)
	{
		$name = $definition.Name
		$path = Join-Path $Root $paths[$name]
		[IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($path)) | Out-Null
		$references = @($definition.References | ForEach-Object { '<ProjectReference Include="$(RylogicRoot)' + $paths[$_] + '" />' })
		$source = ''
		if ($definition.Source)
		{
			$source = '<ClCompile Include="' + $definition.Source + '" />'
		}
		"<Project><ItemGroup>$($references -join '')$source</ItemGroup></Project>" | Set-Content -LiteralPath $path
		$solution += 'Project("{8BC9CEB8-8B4A-11D0-8D11-00A0C91BC942}") = "' + $name + '", "' + $paths[$name] + '", "' + $ids[$name] + '"'
		if ($definition.SolutionDependencies)
		{
			$solution += "`tProjectSection(ProjectDependencies) = postProject"
			foreach ($dependency in $definition.SolutionDependencies)
			{
				$solution += "`t`t$($ids[$dependency]) = $($ids[$dependency])"
			}
			$solution += "`tEndProjectSection"
		}
		$solution += 'EndProject'
	}
	$solution -join "`r`n" | Set-Content -LiteralPath (Join-Path $Root 'Rylogic.sln')
}

# Fail immediately with a case-specific message; no external test framework is needed on CI runners.
function Assert-CI($Condition, [string]$Message)
{
	if (!$Condition)
	{
		throw $Message
	}
}

# Verify implicit CodeSync consumers retain full builds without widening documentation-only changes.
function Test-CodeSyncSelection([string]$Solution)
{
	# Both sides of a rename must preserve the shared tool's implicit consumers.
	foreach ($change in @(
		@{ filename = 'projects/tools/code_sync/src/main.cpp' },
		@{ filename = 'projects/core/moved.cpp'; previous_filename = 'projects/tools/code_sync/src/main.cpp'; status = 'renamed' },
		@{ filename = 'projects/tools/code_sync/src/main.cpp'; previous_filename = 'projects/core/moved.cpp'; status = 'renamed' }
	))
	{
		# Full selection must include unrelated projects and the packaging validation root.
		$selection = Get-CISelection $Solution @($change)
		Assert-CI ($selection.Mode -eq 'Full' -and $selection.Reason -like 'Shared or build input: projects\tools\code_sync\*') 'CodeSync changes must be classified as shared build inputs.'
		Assert-CI ($selection.Projects.Count -eq 9 -and $selection.Projects -contains 'tooling\nuget\Rylogic.Native.Dev.vcxproj') 'CodeSync changes must retain every original build root.'
	}

	# Documentation under the shared tool keeps the existing no-build behavior.
	$selection = Get-CISelection $Solution @(@{ filename = 'projects/tools/code_sync/README.md' })
	Assert-CI ($selection.Mode -eq 'Affected' -and !$selection.Projects.Count) 'CodeSync documentation alone should not require a build.'
}

# Keep comparison tests offline and record the actual immutable endpoint requested.
function gh
{
	$global:ci_selector_test_arguments = $args -join ' '
	Set-Variable -Name LASTEXITCODE -Value $global:ci_selector_test_exit -Scope 1
	return $global:ci_selector_test_response
}

$root = Join-Path ([IO.Path]::GetTempPath()) "rylogic-ci-tests-$([guid]::NewGuid())"
$saved_environment = @{}
foreach ($name in @('GITHUB_EVENT_NAME', 'GITHUB_EVENT_PATH', 'GITHUB_OUTPUT'))
{
	$saved_environment[$name] = [Environment]::GetEnvironmentVariable($name)
}
try
{
	New-CIFixture $root
	$solution = Join-Path $root 'Rylogic.sln'
	Test-CodeSyncSelection $solution

	# Consumer closure must precede prerequisite closure, or unrelated consumers of common prerequisites get selected.
	$selection = Get-CISelection $solution @(@{ filename = 'projects/core/main.cpp' })
	Assert-CI ($selection.Mode -eq 'Affected') 'Expected affected selection.'
	Assert-CI (($selection.Projects -join ',') -eq 'projects\app\app.vcxproj,projects\consumer\consumer.vcxproj,projects\core\core.vcxproj,projects\other\other.vcxproj') 'Incorrect dependency or consumer closure.'
	$selection = Get-CISelection $solution @(@{ filename = 'projects/core/shared.cpp' })
	Assert-CI ($selection.Projects -contains 'projects\linked\linked.vcxproj') 'Linked-source consumer was omitted.'
	Assert-CI ($selection.Projects -notcontains 'projects\other_app\other_app.vcxproj') 'Unchanged prerequisite expanded unrelated consumers.'

	# Renames select both ownership roots, and removed files do not need to exist.
	$selection = Get-CISelection $solution @(
		@{ filename = 'projects/other_app/new.cpp'; previous_filename = 'projects/core/old.cpp'; status = 'renamed' },
		@{ filename = 'projects/linked/deleted.cpp'; status = 'removed' }
	)
	Assert-CI ($selection.Projects -contains 'projects\core\core.vcxproj') 'Old rename owner was omitted.'
	Assert-CI ($selection.Projects -contains 'projects\other_app\other_app.vcxproj') 'New rename owner was omitted.'
	Assert-CI ($selection.Projects -contains 'projects\linked\linked.vcxproj') 'Deleted-file owner was omitted.'

	# Broad or unknown inputs must retain every original root, including the packaging validation aggregate.
	foreach ($file in @('include/pr/maths/v4.h', 'projects/core/local.h', 'projects/core/compute.hlsl', 'tooling/props/root.props', 'unknown/file.cpp', 'projects/core/shared.xaml'))
	{
		$selection = Get-CISelection $solution @(@{ filename = $file })
		Assert-CI ($selection.Mode -eq 'Full') "Expected full selection for $file."
		Assert-CI ($selection.Projects.Count -eq 9) "Full selection omitted projects for $file."
	}
	$selection = Get-CISelection $solution @() 'Non-PR run'
	Assert-CI ($selection.Mode -eq 'Full' -and $selection.Projects.Count -eq 9) 'Main must retain the full solution.'
	$selection = Get-CISelection $solution @(@{ filename = 'docs/example.md' })
	Assert-CI ($selection.Mode -eq 'Affected' -and !$selection.Projects.Count) 'Documentation-only selection should be empty.'
	$selection = Get-CISelection $solution @(@{ filename = 'projects/tools/p3d/tests/test_texture_cook.py' })
	Assert-CI (($selection.Projects -join ',') -eq 'projects\tools\p3d\p3d.vcxproj') 'Texture tests must select their native executable.'

	# Unsupported graph metadata must not silently narrow coverage.
	'<Project><ItemGroup><ProjectReference Include="..\missing\missing.vcxproj" /></ItemGroup></Project>' | Set-Content (Join-Path $root 'projects\app\app.vcxproj')
	$selection = Get-CISelection $solution @(@{ filename = 'projects/core/main.cpp' })
	Assert-CI ($selection.Mode -eq 'Full' -and $selection.Reason -like 'Reference outside CI solution:*') 'Missing project reference did not require a full build.'
	New-CIFixture $root
	'<Project><ItemGroup><ClCompile Include="$(SharedSources)\*.cpp" /></ItemGroup></Project>' | Set-Content (Join-Path $root 'projects\linked\linked.vcxproj')
	$selection = Get-CISelection $solution @(@{ filename = 'projects/core/main.cpp' })
	Assert-CI ($selection.Mode -eq 'Full' -and $selection.Reason -like 'Unevaluated source item*') 'Unknown source ownership did not require a full build.'

	# Immutable revisions prevent newer PR updates from changing this run's selection.
	$event = @{ pull_request = @{ base = @{ sha = 'base-revision' }; head = @{ sha = 'head-revision' } } }
	$global:ci_selector_test_exit = 0
	$global:ci_selector_test_response = '{"files":[{"filename":"projects/core/first.cpp"},{"filename":"projects/other/second.cpp"}]}'
	$result = Get-CIChanges $event
	Assert-CI ($result.Files.Count -eq 2 -and !$result.FullReason) 'Complete comparison lost files.'
	Assert-CI ($global:ci_selector_test_arguments -match 'base-revision\.\.\.head-revision\?per_page=1') 'Comparison did not use both immutable PR revisions.'
	$global:ci_selector_test_response = @{ files = @(1..300 | ForEach-Object { @{ filename = "projects/core/$_.cpp" } }) } | ConvertTo-Json -Depth 4 -Compress
	Assert-CI ((Get-CIChanges $event).FullReason -like '*300-file limit*') 'Possibly truncated comparison narrowed coverage.'
	$global:ci_selector_test_response = '{}'
	Assert-CI ((Get-CIChanges $event).FullReason -like '*missing files*') 'Missing comparison files narrowed coverage.'
	$global:ci_selector_test_exit = 1
	$failed = $false
	try
	{
		Get-CIChanges $event
	}
	catch
	{
		$failed = $true
	}
	Assert-CI $failed 'A failed API request must fail the check.'

	# Exercise the real entry point, generated solution filter, and workflow outputs without making network calls.
	New-CIFixture $root
	$global:ci_selector_test_exit = 0
	$global:ci_selector_test_response = '{"files":[{"filename":"projects/core/main.cpp"}]}'
	$env:GITHUB_EVENT_NAME = 'pull_request'
	$env:GITHUB_EVENT_PATH = Join-Path $root 'event.json'
	$env:GITHUB_OUTPUT = Join-Path $root 'outputs.txt'
	$event | ConvertTo-Json -Depth 4 | Set-Content $env:GITHUB_EVENT_PATH
	$filter = Join-Path $root 'obj\selected.slnf'
	& (Join-Path $PSScriptRoot '..\Select-CIProjects.ps1') -Solution $solution -Output $filter
	$manifest = Get-Content $filter -Raw | ConvertFrom-Json
	Assert-CI ($manifest.solution.projects.Count -eq 4) 'Generated filter selected incorrect roots.'
	Assert-CI ($manifest.solution.path -eq '..\Rylogic.sln') 'Generated filter references the wrong solution.'
	$outputs = Get-Content $env:GITHUB_OUTPUT
	Assert-CI ($outputs -contains 'should-build=true' -and $outputs -contains 'texture-tests=false') 'Incorrect selective workflow outputs.'
	$env:GITHUB_EVENT_NAME = 'push'
	& (Join-Path $PSScriptRoot '..\Select-CIProjects.ps1') -Solution $solution -Output $filter
	$outputs = Get-Content $env:GITHUB_OUTPUT
	Assert-CI ($outputs -contains "solution=$solution" -and $outputs -contains 'selection=Full' -and $outputs -contains 'texture-tests=true') 'Main workflow must build the original solution and retain texture checks.'
	$global:LASTEXITCODE = 0
	Write-Host 'Affected-project selection checks passed.'
}
finally
{
	foreach ($name in $saved_environment.Keys)
	{
		[Environment]::SetEnvironmentVariable($name, $saved_environment[$name])
	}
	Remove-Variable -Name ci_selector_test_arguments,ci_selector_test_exit,ci_selector_test_response -Scope Global -ErrorAction SilentlyContinue
	Remove-Item -LiteralPath $root -Recurse -Force
}
