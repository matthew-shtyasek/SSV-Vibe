[CmdletBinding()]
param(
	[string]$Orbiter = $env:SSV_ORBITER,
	[string]$Fdo = $env:SSV_FDO,
	[ValidateRange(1, 128)][int]$Threads = [Math]::Max(1, [Environment]::ProcessorCount - 1),
	[ValidateRange(1, 128)][int]$Workers = [Math]::Max(1, [Math]::Min(4, [Environment]::ProcessorCount - 1)),
	[switch]$Clean,
	[switch]$SkipTests,
	[string]$Toolset = 'v145',
	[string]$WinSdk = '10.0.22621.0'
)

$ErrorActionPreference = 'Stop'
if (-not $Orbiter) { $Orbiter = Join-Path $PSScriptRoot '..\Orbiter2024' }
if (-not $Fdo) { $Fdo = Join-Path $PSScriptRoot '..\FDO' }
if (-not (Test-Path -LiteralPath (Join-Path $Orbiter 'Orbiter_ng.exe') -PathType Leaf)) {
	throw "Orbiter 2024 not found at '$Orbiter'. Set -Orbiter or SSV_ORBITER."
}
if (-not (Test-Path -LiteralPath (Join-Path $Fdo 'Orbitersdk\samples\ShuttleFDOMFD\ShuttleFDOMFD.vcxproj') -PathType Leaf)) {
	throw "Shuttle FDO MFD checkout not found at '$Fdo'. Set -Fdo or SSV_FDO."
}
$Orbiter = (Resolve-Path -LiteralPath $Orbiter).ProviderPath
$Fdo = (Resolve-Path -LiteralPath $Fdo).ProviderPath
$tools = Join-Path $PSScriptRoot 'tools'
$sdkInclude = Join-Path $Orbiter 'Orbitersdk\include'
$null = Get-Command python -ErrorAction Stop

function Assert-OrbiterClosed {
	if (Get-Process -Name Orbiter, Orbiter_ng -ErrorAction SilentlyContinue) {
		throw 'Close Orbiter and its launchpad before installing.'
	}
}

Write-Host '== BUILD SSV + FDO'
$global:LASTEXITCODE = 0
& (Join-Path $tools 'build.ps1') -Orbiter $Orbiter -Fdo $Fdo -Threads $Threads -Toolset $Toolset -WinSdk $WinSdk -Clean:$Clean
if ($LASTEXITCODE -ne 0) { throw 'SSV or FDO build failed. Installation cancelled.' }

Write-Host '== BUILD FLIGHT REPORT + SELF-TEST'
$global:LASTEXITCODE = 0
& (Join-Path $tools 'build-report-exe.ps1') -Clean:$Clean
if ($LASTEXITCODE -ne 0) { throw 'Flight report build or self-test failed. Installation cancelled.' }

if (-not $SkipTests) {
	Write-Host '== FULL CHECKS + ASAN'
	$global:LASTEXITCODE = 0
	& (Join-Path $tools 'check-all.ps1') -Tests -Asan -SdkInclude $sdkInclude -Workers $Workers -Clean:$Clean
	if ($LASTEXITCODE -ne 0) { throw 'Checks failed. Installation cancelled.' }
} else {
	Write-Host '== FULL CHECKS + ASAN SKIPPED (-SkipTests): use only after Normal and ASan checks already passed for these modules'
}

Write-Host '== CHECK ORBITER IS CLOSED'
Assert-OrbiterClosed

# Use the same layout as assemble.ps1, with no writes to the live installation.
$runId = (Get-Date -Format 'yyyyMMdd-HHmmss') + '-' + [Guid]::NewGuid().ToString('N').Substring(0, 8)
$run = Join-Path $PSScriptRoot "build\install-$runId"
$stage = Join-Path $run 'stage'
$backup = Join-Path $run 'backup'
& (Join-Path $tools 'assemble.ps1') -Orbiter $stage -Fdo $Fdo -Stage
foreach ($required in 'Modules\SSV_OV.dll', 'Modules\Plugin\SSV_Keyboard.dll', 'Modules\Plugin\SSV_MDU.dll', 'Modules\Plugin\ShuttleFDOMFD.dll', 'Utils\SSV_FlightReport\flight-report.exe') {
	if (-not (Test-Path -LiteralPath (Join-Path $stage $required) -PathType Leaf)) {
		throw "Staged installation is missing $required"
	}
}

Write-Host "== BACKUP $backup"
New-Item -ItemType Directory -Path $backup | Out-Null
$manifest = @(Get-ChildItem -LiteralPath $stage -File -Recurse -Force | ForEach-Object {
	$relative = $_.FullName.Substring($stage.Length + 1)
	$destination = Join-Path $Orbiter $relative
	if (Test-Path -LiteralPath $destination -PathType Container) {
		throw "Cannot overwrite directory with a file: $destination"
	}
	$existed = Test-Path -LiteralPath $destination -PathType Leaf
	if ($existed) {
		$saved = Join-Path $backup $relative
		New-Item -ItemType Directory -Path (Split-Path -Parent $saved) -Force | Out-Null
		Copy-Item -LiteralPath $destination -Destination $saved -Force
	}
	[pscustomobject]@{
		Path = $relative
		Existed = $existed
		SHA256 = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash
	}
})
$manifestPath = Join-Path $run 'manifest.csv'
$manifest | Export-Csv -LiteralPath $manifestPath -NoTypeInformation -Encoding UTF8

Write-Host "== INSTALL $Orbiter"
Assert-OrbiterClosed
try {
	foreach ($entry in $manifest) {
		$destination = Join-Path $Orbiter $entry.Path
		New-Item -ItemType Directory -Path (Split-Path -Parent $destination) -Force | Out-Null
		Copy-Item -LiteralPath (Join-Path $stage $entry.Path) -Destination $destination -Force
	}

	Write-Host '== VERIFY SHA256'
	foreach ($entry in $manifest) {
		$installed = Join-Path $Orbiter $entry.Path
		if ((Get-FileHash -LiteralPath $installed -Algorithm SHA256).Hash -ne $entry.SHA256) {
			throw "SHA256 mismatch: $installed"
		}
	}
}
catch {
	throw "Installation did not complete: $($_.Exception.Message) Backup: $backup. Manifest: $manifestPath."
}
Write-Host "Verified $($manifest.Count) installed files. Backup: $backup"
Write-Host "SHA256 manifest: $manifestPath"
$global:LASTEXITCODE = 0
