# Builds the program of the debrief of the flights (flight-report.py) as one exe that needs no Python: build\flight-report\flight-report.exe.
# The game starts it when the scenario is left (Utils\SSV_FlightReport\flight-report.exe of the Orbiter folder, put there by assemble.ps1 and package.ps1).
#
# Needs: Python 3 and PyInstaller (python -m pip install pyinstaller). The script uses only the standard library of Python.
# Usage: .\build-report-exe.ps1 [-Python python]
param(
	[string]$Python = 'python'
)

# PyInstaller writes its messages to the error stream: the exit codes are what is checked
$ErrorActionPreference = 'Continue'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$repo = (Resolve-Path (Join-Path $here '..')).Path
$out = Join-Path $repo 'build\flight-report'
$work = Join-Path $out 'work'

& $Python -m PyInstaller --version | Out-Null
if ($LASTEXITCODE -ne 0) { throw 'PyInstaller is not installed: python -m pip install pyinstaller' }

# the script has its own test: it must pass before it is made an exe
& $Python (Join-Path $here 'flight-report.py') --self-test
if ($LASTEXITCODE -ne 0) { throw 'the self test of flight-report.py failed' }

New-Item -ItemType Directory -Force $out | Out-Null
& $Python -m PyInstaller --onefile --noconfirm --clean --name flight-report --distpath $out --workpath $work --specpath $work (Join-Path $here 'flight-report.py')
if ($LASTEXITCODE -ne 0) { throw 'PyInstaller failed' }

$exe = Join-Path $out 'flight-report.exe'
if (-not (Test-Path $exe)) { throw 'flight-report.exe was not made' }
& $exe --self-test
if ($LASTEXITCODE -ne 0) { throw 'the self test of flight-report.exe failed' }
Write-Host ("flight-report.exe: {0:N1} MB" -f ((Get-Item $exe).Length / 1MB))
