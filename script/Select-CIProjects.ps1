# Select PR build roots from a pruned CI solution. Main and uncertain inputs retain the full solution.
# Shared native headers/shaders, SDKs, build infrastructure, and unmapped inputs deliberately require full builds.
param(
	[string]$Solution = 'Rylogic.sln',
	[string]$Output = 'obj\ci\selected.slnf'
)

$ErrorActionPreference = 'Stop'

# Find all reachable projects using the supplied dependency or consumer edges.
function Expand-CIProjects($Seeds, $Edges)
{
	$seen = @{}
	$pending = [Collections.Generic.Queue[string]]::new()
	foreach ($seed in $Seeds)
	{
		$pending.Enqueue($seed)
	}
	while ($pending.Count)
	{
		$project = $pending.Dequeue()
		if ($seen.ContainsKey($project))
		{
			continue
		}
		$seen[$project] = $true
		foreach ($next in $Edges[$project])
		{
			$pending.Enqueue($next)
		}
	}
	return @($seen.Keys)
}

# Select owners, their transitive consumers, then prerequisites; FullReason bypasses selective builds.
function Get-CISelection([string]$Solution, [object[]]$Changes, [string]$FullReason)
{
	$solution_path = [IO.Path]::GetFullPath($Solution)
	$root = [IO.Path]::GetDirectoryName($solution_path)
	$text = Get-Content -LiteralPath $solution_path -Raw
	$blocks = [regex]::Matches($text, '(?ms)^Project\("[^"]+"\) = "[^"]+", "(?<path>[^"]+\.(?:vcxproj|csproj))", "(?<id>[^"]+)"\r?\n(?<body>.*?)^EndProject[^\S\n]*$')
	if (!$blocks.Count)
	{
		throw "No build projects found in $Solution."
	}
	$projects = @{}
	$ids = @{}
	foreach ($block in $blocks)
	{
		$path = $block.Groups['path'].Value.Replace('/', '\')
		$projects[$path] = $block
		$ids[$block.Groups['id'].Value] = $path
	}
	$all_projects = @($projects.Keys | Sort-Object)
	if ($FullReason)
	{
		return [pscustomobject]@{ Mode = 'Full'; Reason = $FullReason; Projects = $all_projects }
	}

	# Both sides of a rename matter. Deleted files need not exist in the checked-out tree.
	$paths = @($Changes | ForEach-Object {
		$_.filename.Replace('/', '\')
		if ($_.previous_filename)
		{
			$_.previous_filename.Replace('/', '\')
		}
	} | Sort-Object -Unique)
	foreach ($path in $paths)
	{
		if ($path -match '\.(md|rst)$')
		{
			continue
		}
		# CodeSync runs implicitly before other projects compile, outside the project-reference graph.
		if ($path -match '^(include|sdk|tooling|script|\.github|projects\\tools\\code_sync)\\' -or
			$path -notmatch '\\' -or
			$path -match '\.(h|hpp|hxx|inl|hlsl|hlsli|props|targets|csproj|vcxproj|sln|config|csx)$')
		{
			return [pscustomobject]@{ Mode = 'Full'; Reason = "Shared or build input: $path"; Projects = $all_projects }
		}
	}

	# The packaging aggregate is a validation root, not a consumer: its references would select every native library.
	$projects.Remove('tooling\nuget\Rylogic.Native.Dev.vcxproj')
	$dependencies = @{}
	$consumers = @{}
	$linked_sources = @{}
	foreach ($path in $projects.Keys)
	{
		$dependencies[$path] = @()
		$consumers[$path] = @()
	}
	foreach ($path in $projects.Keys)
	{
		$project_path = Join-Path $root $path
		[xml]$xml = Get-Content -LiteralPath $project_path -Raw
		foreach ($reference in $xml.SelectNodes("//*[local-name()='ProjectReference'][@Include]"))
		{
			$include = $reference.Include.Replace('$(RylogicRoot)', "$root\").Replace('$(ProjectDir)', "$([IO.Path]::GetDirectoryName($project_path))\")
			if ($include -match '\$\(|[*?;]')
			{
				return [pscustomobject]@{ Mode = 'Full'; Reason = "Unevaluated reference in $path"; Projects = $all_projects }
			}
			$absolute = [IO.Path]::GetFullPath([IO.Path]::Combine([IO.Path]::GetDirectoryName($project_path), $include))
			$dependency = [IO.Path]::GetRelativePath($root, $absolute).Replace('/', '\')
			if (!$projects.ContainsKey($dependency))
			{
				return [pscustomobject]@{ Mode = 'Full'; Reason = "Reference outside CI solution: $dependency"; Projects = $all_projects }
			}
			$dependencies[$path] += $dependency
		}
		# Explicit linked sources can belong to a different project directory from their consumers.
		foreach ($source in $xml.SelectNodes("//*[local-name()='Compile' or local-name()='ClCompile'][@Include]"))
		{
			$include = $source.Include.Replace('$(RylogicRoot)', "$root\").Replace('$(SDKPath)', "$root\sdk\").Replace('$(ProjectDir)', "$([IO.Path]::GetDirectoryName($project_path))\")
			if ($include -match '\$\(|[*?;]')
			{
				return [pscustomobject]@{ Mode = 'Full'; Reason = "Unevaluated source item in $path"; Projects = $all_projects }
			}
			$absolute = [IO.Path]::GetFullPath([IO.Path]::Combine([IO.Path]::GetDirectoryName($project_path), $include))
			$relative = [IO.Path]::GetRelativePath($root, $absolute).Replace('/', '\')
			$linked_sources[$relative] = @($linked_sources[$relative]) + @($path)
		}
		foreach ($match in [regex]::Matches($projects[$path].Groups['body'].Value, '(?m)^\s*(\{[^}]+\})\s*=\s*\1'))
		{
			$dependency = $ids[$match.Groups[1].Value]
			if (!$dependency -or !$projects.ContainsKey($dependency))
			{
				return [pscustomobject]@{ Mode = 'Full'; Reason = "Unresolved solution dependency in $path"; Projects = $all_projects }
			}
			$dependencies[$path] += $dependency
		}
		foreach ($dependency in $dependencies[$path] | Sort-Object -Unique)
		{
			$consumers[$dependency] += $path
		}
	}

	# Directory ownership includes sibling library/DLL projects and nested project roots conservatively.
	$seeds = @()
	foreach ($path in $paths)
	{
		if ($path -match '\.(md|rst)$')
		{
			continue
		}
		if ($path -notmatch '\.(c|cpp|cs)$' -and $path -notmatch '^projects\\tools\\p3d\\tests\\.*\.py$')
		{
			return [pscustomobject]@{ Mode = 'Full'; Reason = "Unmapped build input: $path"; Projects = $all_projects }
		}
		$owners = @($linked_sources[$path] | Where-Object { $_ }) + @($projects.Keys | Where-Object {
			$directory = [IO.Path]::GetDirectoryName($_) + '\'
			$path.StartsWith($directory, [StringComparison]::OrdinalIgnoreCase)
		})
		if (!$owners.Count)
		{
			return [pscustomobject]@{ Mode = 'Full'; Reason = "Unmapped input: $path"; Projects = $all_projects }
		}
		$seeds += $owners
	}
	$affected = @(Expand-CIProjects $seeds $consumers)
	$selected = @(Expand-CIProjects $affected $dependencies | Sort-Object)
	return [pscustomobject]@{ Mode = 'Affected'; Reason = 'Changed project owners, consumers, and prerequisites'; Projects = $selected }
}

# Compare immutable PR revisions on GitHub, avoiding full-history checkouts and races with newer PR commits.
function Get-CIChanges($Event)
{
	$base_sha = $Event.pull_request.base.sha
	$head_sha = $Event.pull_request.head.sha
	$response = & gh api "repos/$env:GITHUB_REPOSITORY/compare/${base_sha}...${head_sha}?per_page=1" --jq '{files: .files}'
	if ($LASTEXITCODE -ne 0)
	{
		throw "Could not read the PR revision comparison (exit $LASTEXITCODE)."
	}
	$comparison = ($response -join "`n") | ConvertFrom-Json
	# GitHub returns at most 300 files for a comparison. Never narrow coverage from a potentially truncated list.
	if ($null -eq $comparison.files -or @($comparison.files).Count -ge 300)
	{
		return [pscustomobject]@{ Files = @(); FullReason = 'GitHub comparison is missing files or reached its 300-file limit' }
	}
	return [pscustomobject]@{ Files = @($comparison.files); FullReason = '' }
}

if ($MyInvocation.InvocationName -ne '.')
{
	$changes = @()
	$full_reason = 'Non-PR run'
	if ($env:GITHUB_EVENT_NAME -eq 'pull_request')
	{
		$event = Get-Content -LiteralPath $env:GITHUB_EVENT_PATH -Raw | ConvertFrom-Json
		$comparison = Get-CIChanges $event
		$changes = $comparison.Files
		$full_reason = $comparison.FullReason
	}
	$selection = Get-CISelection -Solution $Solution -Changes $changes -FullReason $full_reason
	$build_solution = $Solution
	if ($selection.Mode -eq 'Affected' -and $selection.Projects.Count)
	{
		$output_path = [IO.Path]::GetFullPath($Output)
		[IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($output_path)) | Out-Null
		@{ solution = @{
			path = [IO.Path]::GetRelativePath([IO.Path]::GetDirectoryName($output_path), [IO.Path]::GetFullPath($Solution))
			projects = @($selection.Projects)
		} } | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $output_path
		$build_solution = $Output
	}
	Write-Host "$($selection.Mode): $($selection.Reason)"
	$selection.Projects | ForEach-Object { Write-Host "  $_" }
	if ($env:GITHUB_OUTPUT)
	{
		"solution=$build_solution" >> $env:GITHUB_OUTPUT
		"should-build=$($selection.Projects.Count -gt 0)".ToLowerInvariant() >> $env:GITHUB_OUTPUT
		"selection=$($selection.Mode)" >> $env:GITHUB_OUTPUT
		"texture-tests=$($selection.Projects -contains 'projects\tools\p3d\p3d.vcxproj')".ToLowerInvariant() >> $env:GITHUB_OUTPUT
	}
}
