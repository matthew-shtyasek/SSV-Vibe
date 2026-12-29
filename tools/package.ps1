# Makes the zip of a development build of SSV: the modules built with build.ps1 and the data of the repository, in the layout of the SSV
# release (extract it in the folder of Orbiter 2024, overwriting existing files, as the installation of SSV says).
#
# The Mission Editor is not built here (it is a separate .NET project): to use it, keep the one of the official release of SSV.
#
# With -HstEx <folder of the unpacked add-on "HST(EX) for Orbiter2016"> the files of the add-on that the Hubble of SSV (SSV_HST) needs and that
# are not in the repository (the configurations and modules of its parts, the rest of the meshes and textures) are added, and the package is
# checked: every mesh and module that the configurations of HST_EX name must be in it. -Docs adds files to Doc\SSV-Vibe.
#
# -Private <folder> adds private content (the LDEF and the mission STS-32) with the same layout as the folder of the game; -Public leaves out the LDEF and the mission STS-32 (for GitHub).
#
# Usage: .\package.ps1 -Version v1.17-dev.1 [-Out dist] [-HstEx <folder>] [-Private <folder>] [-Public] [-Docs <file>,<file>]
param(
	[Parameter(Mandatory = $true)][string]$Version,
	[string]$Out = 'dist',
	[string]$HstEx = '',
	[string[]]$Docs = @(),
	[string]$Private = '',
	[switch]$Public
)

$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$repo = (Resolve-Path (Join-Path $here '..')).Path
if (-not (Test-Path (Join-Path $repo 'Modules\SSV_OV.dll'))) { throw 'SSV_OV.dll not found: run build.ps1 first' }

$name = "SSV-$Version"
$outdir = Join-Path $repo $Out
$stage = Join-Path $outdir $name
if (Test-Path $stage) { Remove-Item -Recurse -Force $stage }
New-Item -ItemType Directory -Force $stage | Out-Null

& python (Join-Path $repo "tools/check-distribution.py") $repo
if ($LASTEXITCODE -ne 0) { throw "Distribution source verification failed" }

foreach ($d in 'Config', 'Meshes', 'Missions', 'Scenarios', 'Sound', 'Textures', 'Install', 'Doc')
{
	$src = Join-Path $repo $d
	if (Test-Path $src)
	{
		robocopy $src (Join-Path $stage $d) /E /R:1 /W:1 /NFL /NDL /NJH /NJS /NP | Out-Null
		if ($LASTEXITCODE -ge 8) { throw "robocopy of $d failed" }
	}
}
Expand-Archive -LiteralPath (Join-Path $repo 'tools/fdf-pages.zip') -DestinationPath (Join-Path $stage 'Textures/SSV/FDF') -Force
$modules = Join-Path $stage 'Modules'
New-Item -ItemType Directory -Force $modules | Out-Null
Copy-Item (Join-Path $repo 'Modules\SSV_*.dll') $modules -Force
if (Test-Path (Join-Path $repo 'Modules\Plugin\SSV_*.dll'))
{
	$pluginModules = Join-Path $modules 'Plugin'
	New-Item -ItemType Directory -Force $pluginModules | Out-Null
	Copy-Item (Join-Path $repo 'Modules\Plugin\SSV_*.dll') $pluginModules -Force
}
# the program that makes the debrief of a run when the scenario is left (build-report-exe.ps1 builds it)
$reportExe = Join-Path $repo 'build\flight-report\flight-report.exe'
if (Test-Path $reportExe)
{
	$reportDir = Join-Path $stage 'Utils\SSV_FlightReport'
	New-Item -ItemType Directory -Force $reportDir | Out-Null
	Copy-Item $reportExe $reportDir -Force
}
elseif ($Public) { throw 'flight-report.exe not found: run tools/build-report-exe.ps1 first' }
else { Write-Warning 'flight-report.exe not found (tools/build-report-exe.ps1): the package has no debrief of the flights' }
foreach ($f in 'README.md', 'DEV_BUILD.md', 'DEV_BUILD_RU.md', 'SSV Release Notes.txt', 'SSV-LICENSE.txt')
{
	$p = Join-Path $repo $f
	if (Test-Path $p) { Copy-Item $p $stage -Force }
}

# private content (the LDEF and the mission STS-32: the same relative paths as in the folder of the game) is added as it is
if ($Private -ne '')
{
	robocopy $Private $stage /E /R:1 /W:1 /NFL /NDL /NJH /NJS /NP | Out-Null
	if ($LASTEXITCODE -ge 8) { throw 'robocopy of the private content failed' }
}

# the package of a user has all the content (the Hubble with the files of the HST(EX), the LDEF, the missions STS-31 and STS-32), as the folder of the game of the user; with -Public (for GitHub)
# the LDEF and the mission STS-32 (no license) are found by the names of the files and left out, and the folders that stay empty are removed. The Hubble goes with the permission of the authors of
# the HST(EX) (credits in Doc\Space Shuttle Vessel\CREDITS.tex)
if ($Public)
{
	$thirdPartyPattern = 'STS-32|LDEF'
	$leftOut = @(Get-ChildItem $stage -Recurse -File | Where-Object { $_.FullName.Substring($stage.Length) -match $thirdPartyPattern })
	$leftOut | Remove-Item -Force
	Get-ChildItem $stage -Recurse -Directory | Sort-Object { $_.FullName.Length } -Descending | Where-Object { -not (Get-ChildItem $_.FullName -Force) } | Remove-Item -Force
	Write-Host "third-party files left out of the package: $($leftOut.Count)"
}

# the controller files of the user are not part of the repository, the examples are
Get-ChildItem (Join-Path $stage 'Config\SSV\Controllers') -Filter 'Joystick*.cfg' -ErrorAction SilentlyContinue | Remove-Item -Force
Remove-Item (Join-Path $stage 'Config\SSV\Controllers\DetectedDevices.txt') -Force -ErrorAction SilentlyContinue

if ($HstEx -ne '')
{
	# the files of the add-on that are not in the package yet (the ones of SSV, like hst_ssv_fittings.msh, are not overwritten)
	foreach ($d in 'Config\Vessels\HST_EX', 'Modules\HST_EX', 'Meshes\HST_EX', 'Textures\HST_EX', 'Sound', 'Doc\HST_EX')
	{
		$src = Join-Path $HstEx $d
		if (Test-Path $src)
		{
			robocopy $src (Join-Path $stage $d) /E /XC /XN /XO /R:1 /W:1 /NFL /NDL /NJH /NJS /NP | Out-Null
			if ($LASTEXITCODE -ge 8) { throw "robocopy of $d of the HST(EX) failed" }
		}
	}

	# check: the vessels of the parts name a module and a mesh
	$missing = @()
	foreach ($cfg in Get-ChildItem (Join-Path $stage 'Config\Vessels\HST_EX') -Filter '*.cfg')
	{
		foreach ($line in Get-Content $cfg.FullName)
		{
			if ($line -match '^\s*Module\s*=\s*([^;\s]+)') { if (-not (Test-Path (Join-Path $stage ('Modules\' + ($Matches[1] -replace '/', '\') + '.dll')))) { $missing += "$($cfg.Name): module $($Matches[1])" } }
			if ($line -match '^\s*MeshName\s*=\s*([^;\s]+)') { if (-not (Test-Path (Join-Path $stage ('Meshes\' + ($Matches[1] -replace '/', '\') + '.msh')))) { $missing += "$($cfg.Name): mesh $($Matches[1])" } }
		}
	}
	# the meshes that SSV_HST loads
	$srcHst = Join-Path $repo 'Orbitersdk\Space Shuttle Vessel\HST\SSV_HST.cpp'
	foreach ($m in (Select-String -Path $srcHst -Pattern 'AddMesh\("([^"]+)"\)' -AllMatches | ForEach-Object { $_.Matches } | ForEach-Object { $_.Groups[1].Value } | Sort-Object -Unique))
	{
		if (-not (Test-Path (Join-Path $stage ('Meshes\' + ($m -replace '/', '\') + '.msh')))) { $missing += "SSV_HST.cpp: mesh $m" }
	}
	if ($missing.Count -gt 0) { throw ("The package lacks files of the HST(EX):`n" + ($missing -join "`n")) }
	Write-Host 'HST(EX): modules, meshes and configurations of the parts checked'
}
if ($Docs.Count -gt 0)
{
	$docdir = Join-Path $stage 'Doc\SSV-Vibe'
	New-Item -ItemType Directory -Force $docdir | Out-Null
	foreach ($f in $Docs) { Copy-Item $f $docdir -Force }
}

if ($Public)
{
	if (Test-Path (Join-Path $repo 'Missions/SSV/STS-31.json'))
	{
		foreach ($required in 'Modules/SSV_HST.dll', 'Config/Vessels/SSV_HST.cfg', 'Meshes/HST_EX/hst_ssv_fittings.msh', 'Missions/SSV/STS-31.json')
		{
			if (-not (Test-Path (Join-Path $stage $required) -PathType Leaf)) { throw "Public package lacks $required" }
		}
		if ($HstEx -eq '') { throw 'The public HST package requires the licensed HST(EX) dependencies (-HstEx)' }
	}
	$forbidden = Get-ChildItem $stage -Recurse -File | Where-Object { $_.FullName.Substring($stage.Length) -match 'STS[-_ ]?32|LDEF' }
	if ($forbidden) { throw 'Public package contains local-only LDEF or STS-32 material' }
}

$commit = ''
try { $commit = (& git -C $repo rev-parse --short HEAD) } catch { }
@(
	"Space Shuttle Vessel, development build $Version",
	"Commit: $commit",
	"Built: $((Get-Date).ToUniversalTime().ToString('yyyy-MM-dd HH:mm')) UTC",
	'',
	'Extract this folder in the folder of Orbiter 2024 (x86), overwriting existing files. See DEV_BUILD.md (English) or DEV_BUILD_RU.md (Russian).'
) | Set-Content (Join-Path $stage 'VERSION.txt')

$zip = Join-Path $outdir "$name.zip"
if (Test-Path $zip) { Remove-Item -Force $zip }
& python (Join-Path $repo "tools/check-distribution.py") $stage
if ($LASTEXITCODE -ne 0) { throw "Package content verification failed" }
# the zip with the separator / in the names (the Compress-Archive of Windows PowerShell 5.1 writes \, and other programs extract such a zip wrongly)
Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem
$fs = [IO.File]::Open($zip, [IO.FileMode]::Create)
$arc = New-Object IO.Compression.ZipArchive($fs, [IO.Compression.ZipArchiveMode]::Create)
foreach ($f in (Get-ChildItem $stage -Recurse -File))
{
	$rel = $f.FullName.Substring($stage.Length + 1) -replace '\\', '/'
	[void][IO.Compression.ZipFileExtensions]::CreateEntryFromFile($arc, $f.FullName, $rel, [IO.Compression.CompressionLevel]::Optimal)
}
$arc.Dispose()
$fs.Dispose()
& python (Join-Path $repo "tools/check-distribution.py") $zip
if ($LASTEXITCODE -ne 0) { throw "Archive content verification failed" }
Write-Host "$zip ($([math]::Round((Get-Item $zip).Length / 1MB, 1)) MB)"
