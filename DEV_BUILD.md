# Space Shuttle Vessel 1.17-dev.5 (pre-release)

Changes since **1.17-dev.4**, for Orbiter 2024 x86.

## Electrical power and propellant systems

- A three-fuel-cell electrical network with DC main and essential buses, AC inverters, distribution losses, contactors, protection, load shedding, and temperature- and reactant-dependent fuel cell operation.
- Functional R1 controls (83 of 97), F9 electrical meters, O2 stack temperature, power-dependent MDMs, MDUs, cabin lighting, annunciation and hydraulic circulation pumps. Electrical loads vary with flight phase and equipment operation. Overload, fuel cell failure, bus and inverter states are logged and saved in scenarios, including the 60-second POWERDOWN REQUIRED warning.
- Functional OMS/RCS feed valves and interconnects on O7/O8, valve travel and talkbacks, individual propellant availability, crossfeed consumption alarm and the PROPELLANT settings page.

## Flight control and dynamics

- Improved primary and vernier RCS selection and minimum-impulse prediction. More stable attitude and rate hold with time acceleration and lower excess vernier firings in LVLH hold.
- Smoothed OMS TVC under long simulation steps and extended physical control during time acceleration. Expanded OMS targeting, ignition, guidance and cutoff telemetry; actual launch time and vehicle identity can be exported to Shuttle FDO MFD.
- Corrected ET separation timing relative to thrust onset, valve delays and the ten-jet nominal −Z configuration. Coordinated TransitionDAP rotation and translation, with current mass properties and failed-jet handling. Added independent orbiter/tank relative-state telemetry and corrected detached tank venting pressure references and gas mass bookkeeping.
- ADI REF reference attitude persistence and improved handling of attitude displays and the GPC communication first-strike recovery.

## RMS, payload and cockpit

- Motor torque and load-dependent RMS inertia, braking and joint failure modeling. Port RMS emergency jettison controls on A14.
- Improved rendezvous navigation with a REL NAV filter and Ku antenna acquisition/tracking.
- Payload bay door clearance checks for the arm, radiators and Ku antenna; electrical loads for the payload mechanisms.
- Lower aft wall panels A11–A15 in the virtual cockpit, with corrected proportions and access. Some controls are represented visually only.
- Hubble (SSV_HST) and STS-31 scenarios with licensed HST(EX) resources. Credits to Donamy, Felix24 and BrianJ are included.

## Diagnostics, reliability and tools

- Automatic HTML/PDF flight debrief on exit, run IDs and resumed-flight logs. Expanded navigation, RCS valve, electrical, attitude, OMS and separation telemetry.
- Reduced redundant CG-related graphics work and synchronous logging. Optional StepProfile for subsystem, frame and graphics timings (off by default).
- Refined APU shutdown and training scenario behavior, instrument needle response, and GMT/MET switching.
- Tracked one-command source build, full checks with AddressSanitizer, backup, installation and SHA-256 verification. GitHub CI builds and tests the distribution.

## Known limitations

- Fourteen R1 controls and some aft panel functions are not connected. Detailed GPC power/fault detection, payload power and powerdown groups remain incomplete. Some electrical and thermal parameters are estimates.
- The mission-specific STS-101 DRIFT_TIME I-load has not been established. Late ET venting/thermal behavior is approximate; exact historical conditions of the tank and MPS dump are unavailable.
- The earlier intermittent x10 stall and the graphics-memory CTD after scenario switches were not traced to a confirmed root cause. The final flight did not reproduce the large stalls, and the owner reports that the APU/HYD scenario succeeded after restarting Orbiter.
- EPS warning persistence passed automated tests; the owner waived the repeat in-game check. The Mission Editor and the separately developed Shuttle FDO MFD are external tools.

## Final acceptance

The owner verified the SSV, FDO and Flight Report builds, ASan, **70 math tests (187,559 checks)** and **120 harness tests (30,909 checks)** with zero failures. SHA-256 verification passed for all 2,023 installed files on the acceptance PC.

STS-101 run `82B0260AF3E8` completed successfully. ET separation used 55.23 kg RCS by MM104 with guidance ΔV 4.004 ft/s. Large stalls and the jerk after OMS Assist did not recur.

## Installation

Extract the release ZIP into Orbiter 2024 x86, allowing file replacement. The flight report executable is in `Utils/SSV_FlightReport`. The archive contains the SSV modules, game resources, Hubble dependencies, scenarios and both release notes.

## Build and install from Git

From the checkout root, run:

```powershell
.\build-and-check.ps1 -Orbiter 'H:\!SSV\Orbiter2024' -Fdo 'H:\!SSV\FDO'
```

Set `SSV_ORBITER` and `SSV_FDO` for machine-specific paths. Explicit arguments take precedence. With neither set, the script looks for sibling directories named `Orbiter2024` and `FDO`. When changing SDKs, check that existing junctions under both projects' `Orbitersdk` directories point to the intended SDK.

Requirements are Orbiter 2024 x86 with its SDK and XRSound headers, a separate [Shuttle FDO MFD](https://github.com/indy91/Shuttle-FDO-MFD) checkout, Visual Studio Build Tools with x86 C++, ATL, a Windows SDK and AddressSanitizer support, plus Python 3 and PyInstaller (`python -m pip install pyinstaller`). For VS 2022 pass `-Toolset v143`, and select an installed `-WinSdk` if needed. No machine-local SSV script or config is required. The licensed HST(EX) dependencies are provided with SSV.

For a single-branch clone, if the code reference check cannot find its baseline, run `git fetch origin trunk:refs/remotes/origin/trunk`.

The script builds SSV, FDO and flight-report, runs both report self-tests and `check-all.ps1 -Tests -Asan`, then requires Orbiter to be closed before installing. Each run keeps its staged files, previous versions of overwritten files and a SHA-256 manifest under `build\install-*`. Every copied file is verified. For rollback, close Orbiter, restore the contents of `backup` and remove files introduced by that run, marked `Existed=False` in `manifest.csv`. The backup and manifest are also available after a copy or hash verification failure.

Russian version: [DEV_BUILD_RU.md](DEV_BUILD_RU.md).
