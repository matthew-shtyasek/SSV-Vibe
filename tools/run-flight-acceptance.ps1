# Run a batch in an existing Orbiter 2024 installation with the current SSV modules.
param(
	[Parameter(Mandatory = $true)][string]$Orbiter,
	[string]$Output = '',
	[string[]]$Case = @(),
	[double]$FixedStep = 0,
	[switch]$Headless,
	[switch]$FastVisual,
	[int]$Timeout = 5400
)

$ErrorActionPreference = 'Stop'
if (Get-Process -Name 'orbiter', 'orbiter_ng' -ErrorAction SilentlyContinue) { throw 'Close existing Orbiter sessions before starting the batch.' }
$repo = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$orbiterPath = (Resolve-Path -LiteralPath $Orbiter).Path
if (!$Output) { $Output = Join-Path $repo ('build/flight-acceptance-' + (Get-Date -Format yyyyMMdd-HHmmss)) }
$installed = Join-Path $orbiterPath 'Modules/SSV_OV.dll'
$built = Join-Path $repo 'Modules/SSV_OV.dll'
if (!(Test-Path -LiteralPath $installed)) { throw 'SSV is absent from the Orbiter installation.' }
if ((Test-Path -LiteralPath $built) -and ((Get-FileHash -LiteralPath $built).Hash -ne (Get-FileHash -LiteralPath $installed).Hash)) {
	throw 'Installed SSV_OV.dll differs from the module built in this checkout. Install the candidate before testing.'
}
$runnerArgs = @('--orbiter', $orbiterPath, '--output', $Output, '--timeout', "$Timeout")
if ($FixedStep -gt 0) { $runnerArgs += @('--fixed-step', $FixedStep.ToString([Globalization.CultureInfo]::InvariantCulture)) }
if ($Headless) { $runnerArgs += '--headless' }
if ($FastVisual) { $runnerArgs += '--fast-visual' }
foreach ($name in $Case) { $runnerArgs += @('--case', $name) }
& python (Join-Path $PSScriptRoot 'flight-acceptance.py') @runnerArgs
exit $LASTEXITCODE
