# Runs the checks of the code that have to pass before a commit and before a report of the work: the data, the list of the subsystems of the test stand, the encoding, the style
# of the changed lines (line endings, trailing whitespace, indentation) and the descriptions of the files. With -Tests the two sets of the tests as well (-Asan: under the AddressSanitizer).
# Usage: .\tools\check-all.ps1 [-Tests] [-Asan] [-SdkInclude <path to Orbitersdk\include>]
param(
	[switch]$Tests,
	[switch]$Asan,
	[string]$SdkInclude = 'H:\!SSV\Orbiter2024\Orbitersdk\include',
	[ValidateRange(1, 128)][int]$Workers = [Math]::Max(1, [Math]::Min(4, [Environment]::ProcessorCount - 1)),
	[switch]$Sequential,
	[switch]$Clean
)

$ErrorActionPreference = 'Continue'
$root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$failed = @()

function Step( [string]$name, [scriptblock]$run )
{
	Write-Host "== $name"
	& $run
	if ($LASTEXITCODE -ne 0) { $script:failed += $name }
}

Push-Location $root
try
{
	Step 'check-data.py (meshes, group indices, scenarios)' { python tools/check-data.py }
	Step 'gen-harness-vessel.py --check (subsystems of the test stand)' { python tools/gen-harness-vessel.py --check }
	Step 'check-encoding.py (Windows-1252 files that can be converted)' { python tools/check-encoding.py }
	Step 'check-style.py (line endings, trailing whitespace, indentation of the changed lines)' { python tools/check-style.py }
	Step 'gen-code-reference.py --check (descriptions of the files, to read)' { python tools/gen-code-reference.py --check | Select-Object -Last 1 }
	if ($Tests)
	{
		$testArgs = @{ SdkInclude = $SdkInclude; Workers = $Workers; Sequential = $Sequential; Clean = $Clean; Asan = $Asan }
		Step 'run_tests.ps1 (math and harness)' {
			try { & (Join-Path $root 'Orbitersdk\Space Shuttle Vessel\tests\run_tests.ps1') @testArgs; if (-not $?) { $global:LASTEXITCODE = 1 } }
			catch { Write-Host $_; $global:LASTEXITCODE = 1 }
		}
	}
}
finally
{
	Pop-Location
}

if ($failed.Count -gt 0)
{
	Write-Host ''
	Write-Host 'FAILED:' -ForegroundColor Red
	$failed | ForEach-Object { Write-Host "  $_" -ForegroundColor Red }
	exit 1
}
Write-Host ''
Write-Host 'All checks passed.' -ForegroundColor Green
