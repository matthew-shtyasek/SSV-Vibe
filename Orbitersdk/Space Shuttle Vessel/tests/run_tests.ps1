# Builds and runs the tests. Needs the Visual Studio build tools (C++, x86) and the Orbiter SDK include folder.
# Usage: .\run_tests.ps1 [-SdkInclude <path to Orbitersdk\include>] [-Suite math|harness|all] [-Filter <part of the name of the tests>] [-Asan]
#  -Suite: math = the pure models (rms_math_tests.cpp); harness = the subsystems with their real sources and a fake of Orbiter (harness\); all = both (default)
#  -Filter: only the tests whose name contains the text (<program>.exe --list gives the names); a program with no such test is not run
#  -Asan: with the AddressSanitizer (reads and writes out of the arrays, use after free); slower
# The warnings of level 4 of our code of the tests are errors (the headers of the SDK are external, their warnings are not shown). The real sources of the
# subsystems that the harness compiles are built with level 3 (as in the module).
param(
	[string]$SdkInclude = '',
	[ValidateSet('all', 'math', 'harness')][string]$Suite = 'all',
	[string]$Filter = '',
	[switch]$Asan
)

$ErrorActionPreference = 'Stop'
if ($SdkInclude -eq '') { $SdkInclude = Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) '..\..\include' }
$vcvars = Get-ChildItem -Path "${env:ProgramFiles(x86)}\Microsoft Visual Studio\*\*\VC\Auxiliary\Build\vcvars32.bat", "${env:ProgramFiles}\Microsoft Visual Studio\*\*\VC\Auxiliary\Build\vcvars32.bat" -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $vcvars) { throw 'vcvars32.bat not found: install the Visual Studio build tools (C++)' }
if (-not (Test-Path (Join-Path $SdkInclude 'OrbiterAPI.h'))) { throw "OrbiterAPI.h not found in $SdkInclude (use -SdkInclude)" }

$msvc = Get-ChildItem (Join-Path $vcvars.Directory.Parent.Parent.FullName 'Tools\MSVC') | Sort-Object Name | Select-Object -Last 1
$asanDir = Join-Path $msvc.FullName 'bin\Hostx86\x86'
$out = Join-Path $env:TEMP ($(if ($Asan) { 'ssv_tests_asan' } else { 'ssv_tests' }))
New-Item -ItemType Directory -Force $out | Out-Null
$vessel = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path# the folder "Space Shuttle Vessel"
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..\..')).Path
$sdkRoot = (Resolve-Path (Join-Path $SdkInclude '..')).Path
$common = "/nologo /EHsc /std:c++17 /DWIN32 /Gy /external:I`"$SdkInclude`" /external:W0"
if ($Asan) { $common += ' /Zi /fsanitize=address' }

# MathSSV.cpp has functions that call Orbiter (not needed by the tests of the math): their symbols stay unresolved. Only these: a new one means that the code under test
# calls Orbiter, and the test would crash when it gets there
$mathUnresolved = @('oapiGetRotationMatrix', 'oapiGlobalToLocal', 'oapiGetPlanetPeriod', 'oapiGetPlanetObliquityMatrix', 'GetGlobalPos', 'GetRelativePos', 'GetRelativeVel')

# The harness: the real sources of the subsystems with a fake of the Orbiter functions (harness\OrbiterFake.cpp, AtlantisFake.cpp). The classes of the SDK are exported
# (OAPI_IMPLEMENTATION), so the calls are direct; the Orbiter functions and the virtual methods that the code reaches in the test have to be in the fake. The linker
# reports the rest (with /FORCE they stay unresolved, and the build of the harness lists them here): the virtual methods of the SDK classes (never called by the
# tests) and these functions of code that the tests of the harness do not run (cameras of the viewer, thrusters of the vessel). A new one is an error.
$harnessUnresolved = @(
	'oapiCameraSetAperture', 'oapiCameraSetCockpitDir', 'oapiMeshGroupEx', 'oapiCreateSurfaceEx', 'oapiDestroySurface', 'oapiBlt',
	'GetMeshTemplate', 'SetCameraDefaultDirection', 'SetCameraMovement', 'SetCameraOffset', 'SetCameraRotationRange',
	# the systems that the electrical power system calls only if they exist (not in the stand: PRSD, the cabin lighting, the RCS feed)
	'ConsumeReactants', 'HasReactants', 'GetMeanFloodLevel', 'MovingValves'
)
# The real sources of the vessel, all of them but the vessel itself (Atlantis.cpp: AtlantisFake.cpp has the part of it that the systems use), the settings MFD and the panels
# (OVc: the cockpit), and the library of the vessel (SSVlib\src) and cJSON.
$vesselExcluded = @('OV\Atlantis.cpp', 'OV\SettingsMFD.cpp', 'OV\HandControllers.cpp')
$harnessSources = @()
foreach ($folder in @('OV', 'OV\comm', 'OV\dps', 'OV\eps', 'OV\eva_docking', 'OV\gnc', 'OV\mission', 'OV\mps', 'OV\oms', 'SSVlib\src'))
{
	$recurse = ($folder -eq 'OV\dps')
	$harnessSources += @(Get-ChildItem -Path (Join-Path $vessel $folder) -Filter '*.cpp' -Recurse:$recurse | ForEach-Object { $_.FullName.Substring( $vessel.Length + 1 ) })
}
$harnessSources = @($harnessSources | Where-Object { $vesselExcluded -notcontains $_ } | Select-Object -Unique)
$harnessCSources = @('cJSON\src\cJSON.c')
$harnessOwn = @('harness\harness_tests.cpp', 'harness\Shuttle.cpp', 'harness\OrbiterFake.cpp', 'harness\AtlantisFake.cpp', 'harness\VesselFake.cpp')

# The programs: name, the folder of the objects, the commands of the batch that build it (the compiler needs the environment of vcvars32)
function New-BuildBatch( [string]$name, [string[]]$lines )
{
	$bat = Join-Path $out "build_$name.bat"
	(@( '@echo off', "call `"$($vcvars.FullName)`" >nul 2>&1" ) + $lines) | Set-Content -Path $bat -Encoding ASCII
	return $bat
}

function Get-Programs
{
	$programs = @()
	if ($Suite -ne 'harness')
	{
		$exe = Join-Path $out 'rms_math_tests.exe'
		$log = Join-Path $out 'link_math.txt'
		$flags = "$common /W4 /WX"
		if ($Asan) { $flags += " /Fd`"$out\rms_math_tests.pdb`"" }
		$bat = New-BuildBatch 'math' @(
			"cl $flags /Fo`"$out\rms_math_tests.obj`" /Fe`"$exe`" /I`"$vessel\SSVlib\include`" `"$PSScriptRoot\rms_math_tests.cpp`" /link /FORCE:UNRESOLVED /IGNORE:4088 > `"$log`" 2>&1",
			'exit /b 0'
		)
		$programs += @{ Name = 'rms_math_tests'; Exe = $exe; Log = $log; Bat = $bat; Kind = 'imp'; Allowed = $mathUnresolved }
	}
	if ($Suite -ne 'math')
	{
		$exe = Join-Path $out 'harness_tests.exe'
		$log = Join-Path $out 'link_harness.txt'
		$obj = Join-Path $out 'harness'
		New-Item -ItemType Directory -Force $obj | Out-Null
		$inc = "/I`"$SdkInclude`" /I`"$sdkRoot\XRSound`" /I`"$vessel\SSVlib\include`" /I`"$vessel\cJSON\inc`" /I`"$vessel\OV`" /external:I`"$sdkRoot\XRSound`" /external:I`"$vessel\SSVlib\include`" /external:I`"$vessel\cJSON\inc`" /external:I`"$vessel\OV`""
		$def = "$common /DOAPI_IMPLEMENTATION /MP $inc"
		# the lists of files go in response files (the command line of cmd has 8191 characters); cl does not expand the wildcards of the objects
		$srcs = "@`"$out\harness_sources.rsp`""
		$own = "@`"$out\harness_own.rsp`""
		$objs = "@`"$out\harness_objects.rsp`""
		Set-Content -Path "$out\harness_sources.rsp" -Value (($harnessSources + $harnessCSources) | ForEach-Object { "`"$vessel\$_`"" }) -Encoding ASCII
		Set-Content -Path "$out\harness_own.rsp" -Value ($harnessOwn | ForEach-Object { "`"$PSScriptRoot\$_`"" }) -Encoding ASCII
		Set-Content -Path "$out\harness_objects.rsp" -Value (($harnessSources + $harnessCSources + $harnessOwn) | ForEach-Object { "`"$obj\$([IO.Path]::GetFileNameWithoutExtension( $_ )).obj`"" }) -Encoding ASCII
		$pdb = if ($Asan) { "/Fd`"$out\harness_tests.pdb`"" } else { '' }
		$bat = New-BuildBatch 'harness' @(
			# the sources of the subsystems (as in the module: level 3 of the warnings), then our files of the harness (level 4, errors)
			"cl $def /W3 /c /Fo`"$obj\\`" $pdb $srcs > `"$log`" 2>&1",
			"if errorlevel 1 exit /b 1",
			"cl $def /W4 /WX /c /Fo`"$obj\\`" $pdb $own >> `"$log`" 2>&1",
			"if errorlevel 1 exit /b 1",
			"cl $common /Fe`"$exe`" $pdb $objs /link /FORCE:UNRESOLVED /IGNORE:4088 >> `"$log`" 2>&1",
			'exit /b 0'
		)
		$programs += @{ Name = 'harness_tests'; Exe = $exe; Log = $log; Bat = $bat; Kind = 'mangled'; Allowed = $harnessUnresolved }
	}
	return $programs
}

# the unresolved symbols of the log of the linker that the program may not have
function Get-UnexpectedUnresolved( $program, $log )
{
	$names = @()
	foreach ($l in $log)
	{
		if ($program.Kind -eq 'imp')
		{
			foreach ($m in [regex]::Matches( $l, '__imp_\?(\w+)@' )) { $names += $m.Groups[1].Value }
		}
		elseif ($l -match 'LNK2001|LNK2019')
		{
			# the decorated name of the missing symbol, after its quoted description (it does not depend on the language of the linker); the virtual methods ("@@U" public, "@@M" protected) are not called
			if ($l -match '" \((\?[^)\s]+)\)')
			{
				$mangled = $Matches[1]
				# (the virtual methods of Atlantis that Orbiter calls, clbk..., are not called either; the others are called by the subsystems and have to be in AtlantisFake.cpp)
				if (($mangled -match '@@[UM][A-Z]') -and (($mangled -notmatch '@Atlantis@@') -or ($mangled -match '^\?clbk'))) { continue }
				if ($mangled -match '^\?\??\d*(\w+?)@') { $names += $Matches[1] }
			}
		}
	}
	return $names | Sort-Object -Unique | Where-Object { $program.Allowed -notcontains $_ }
}

$exitCode = 0
$ran = 0
foreach ($p in (Get-Programs))
{
	if (Test-Path $p.Exe) { Remove-Item $p.Exe }
	Write-Host "== $($p.Name): build"
	& $p.Bat
	$log = Get-Content $p.Log -Encoding UTF8 -ErrorAction SilentlyContinue
	$errors = $log | Where-Object { ($_ -match ' error C\d+') -or ($_ -match ' warning C\d+') -or ($_ -match 'fatal error') }
	if ($errors) { $errors | ForEach-Object { Write-Host $_ }; throw "build of $($p.Name) failed" }
	$unexpected = Get-UnexpectedUnresolved $p $log
	if ($unexpected) { throw "$($p.Name) uses Orbiter functions that are not available without Orbiter (add them to the fake, or to the allowed ones if no test reaches them): $($unexpected -join ', ')" }
	if (-not (Test-Path $p.Exe)) { $log | Select-Object -Last 20 | ForEach-Object { Write-Host $_ }; throw "build of $($p.Name) failed" }

	# the runtime of the AddressSanitizer is next to the compiler
	$env:PATH = "$asanDir;" + $env:PATH
	if ($Filter -ne '')
	{
		$names = & $p.Exe --list
		if (-not ($names | Where-Object { $_ -like "*$Filter*" })) { Write-Host "== $($p.Name): no test matches the filter"; continue }
	}
	$runArgs = @( $root )
	if ($Filter -ne '') { $runArgs += @( '--filter', $Filter ) }
	Write-Host "== $($p.Name): run"
	# (through cmd, so that the report of the AddressSanitizer on the error stream is shown as it is)
	$cmdLine = '"' + $p.Exe + '" ' + (($runArgs | ForEach-Object { '"' + $_ + '"' }) -join ' ') + ' 2>&1'
	cmd.exe /c "`"$cmdLine`""
	if ($LASTEXITCODE -ne 0) { $exitCode = 1 }
	$ran++
}
if ($ran -eq 0) { Write-Host "no test matches the filter \"$Filter\""; exit 1 }
exit $exitCode
