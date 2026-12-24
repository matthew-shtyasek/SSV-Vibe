# SSV 1.17-dev.5 (pre-release): what changed since dev.4

Development version based on SSV v1.16 (Orbiter 2024). It is made for testing, not a release. **Most of what is new was not validated in a long run of the simulator: please report problems as an issue with the scenario, what you did, `Orbiter.log` and the folder of the run from `SSV_FlightLogs`.**

Install: extract the zip in the Orbiter 2024 folder, overwriting existing files. The program of the flight report is `Utils\SSV_FlightReport\flight-report.exe` (without it the game writes a line to `Orbiter.log` and makes no report).

## Build and install from Git

From the checkout root, run:

```powershell
.\build-and-check.ps1 -Orbiter 'H:\!SSV\Orbiter2024' -Fdo 'H:\!SSV\FDO'
```

Set `SSV_ORBITER` and `SSV_FDO` for machine-specific paths. Explicit arguments take precedence. With neither set, the script looks for sibling directories named `Orbiter2024` and `FDO`. When changing SDKs, check that existing junctions under both projects' `Orbitersdk` directories point to the intended SDK.

Requirements are Orbiter 2024 x86 with its SDK and XRSound headers, a separate [Shuttle FDO MFD](https://github.com/indy91/Shuttle-FDO-MFD) checkout, Visual Studio Build Tools with x86 C++, ATL, a Windows SDK and AddressSanitizer support, plus Python 3 and PyInstaller (`python -m pip install pyinstaller`). For VS 2022 pass `-Toolset v143`, and select an installed `-WinSdk` if needed. No machine-local SSV script or config is required. Install the external HST(EX) game assets separately for STS-31.

For a single-branch clone, if the code reference check cannot find its baseline, run `git fetch origin trunk:refs/remotes/origin/trunk`.

The script builds SSV, FDO and flight-report, runs both report self-tests and `check-all.ps1 -Tests -Asan`, then requires Orbiter to be closed before installing. Each run keeps its staged files, previous versions of overwritten files and a SHA-256 manifest under `build\install-*`. Every copied file is verified. For rollback, close Orbiter, restore the contents of `backup` and remove files introduced by that run, marked `Existed=False` in `manifest.csv`. The backup and manifest are also available after a copy or hash verification failure.

## Electrical power system (EPS), panel R1
- **A network as in the real vehicle:** three fuel cells with the voltage-current curve of the manual, main buses MNA, MNB, MNC, essential buses ESS 1BC, 2CA, 3AB, bus ties (a pair is closed when both MN BUS TIE switches are on), loads with RPC and fuse protection and brownout (the electronics drop out and restart), nine inverters with the sensors of the AC buses (over voltage, under voltage, overload). Every load has its feeder and an inrush current. The solution does not depend on the time acceleration.
- **Panel R1:** the FUEL CELL levers (START is held for 3.5 s; the reactant valves must be open and the PRSD tanks not empty), FC/MAIN BUS, MN BUS TIE, INV PWR, INV/AC BUS, AC BUS SNSR, ESS BUS SOURCE, the AC CONTR breakers, FUEL CELL REAC valves, tank heaters and talkbacks. 83 of the 97 controls work; 14 (CONTROL BUS PWR MN A, B, C and the PAYLOAD power switches) do not feed anything yet.
- **Fuel cells:** the stack warms up to 204 F (READY FOR LOAD follows the temperature), use of the hydrogen and oxygen of the PRSD tanks, failures: the H2 pump (flooding, shutdown within 7 minutes) and the coolant pump (overheating within 6 minutes); random failures with the option `EPSRandomFailures` (to train), tolerances of the parts by seed (option `EPSTolerances`, page REALISM).
- **Instruments:** panel F9 (three meters: AC, DC, current; selectors S1 and S2), the stack temperature meter on O2, C&W lights MAIN BUS UNDERVOLT, AC VOLTAGE, AC OVERLOAD, FUEL CELL REAC and FUEL CELL PUMP.
- **Loads** from NASA documents (JSC-12561 and others): the GPCs by the mode of the switches of O6 (RUN, STBY, HALT), 17 MDMs, the MMUs, the APUs, the circulation pumps of the hydraulics, the lights (by the brightness), the motors of the OMS and RCS valves, the navigation instruments by phase (IMU, ADTA, RGA and others), the arm (electronics and joint motors by their work), the payload latches, the bay floodlights. **Loads by the phase of the mission:** up to 26.7 kW at lift-off; the event `POWERDOWN REQUIRED` when the load is over 18 kW with two cells running (flight rule).
- **What depends on the power:** the hydraulic circulation pump (its speed follows the voltage), the cabin lights (by the number of live AC phases), the 17 MDMs by their two main buses (as in the schematics of the Systems Handbook), the 11 MDUs go dark with the loss of their main bus, the ACA lights follow the bus of their BUS SELECT switch, the C&W is powered by ESS 1BC and 2CA.
- Log `*_eps_*.log` (events, buses, cells, AC, loads, distribution losses), the state is saved in the scenario (FC, CONNECTIONS, TIES, INVERTERS).

## OMS and RCS propellant (panels O7 and O8)
- 50 valve switches (travel of 1.5 s), the OMS to RCS interconnect and the RCS to RCS crossfeed as in the procedure JSC 10588, a jet without propellant does not work, the use of the OMS propellant by the RCS gauged with a class 3 alarm above 1000 lb, the page PROPELLANT of the SSV Settings MFD, the talkbacks OP/CL (barber pole while the valve travels), the MASTER RCS CROSSFEED as a lever that is pulled. Saved in the scenario (`OMS_RCS_INTERCONNECT`).

## Orbit DAP and RCS
- **OMS burn with time acceleration:** the loop of the engine gimbal no longer swings with long steps (at x10 the pitch rate swung by 0.1 deg/s, at x30 the vessel turned by 100 deg in the test stand); the gimbal moves the vessel honestly up to x500, the rails only from x500.
- **Vernier propellant in the LVLH hold** cut by more than a factor of 10 (5 to 6 lb per hour before, 0.3 to 0.45 lb in the test stand; about 330 firings an hour before, 30 to 50): the error of the attitude is corrected at a constant rate, not at the rate that fell with the error, which the jets followed with a pulse every 0.3 s.
- **Record for the Shuttle FDO MFD:** at the ignition of the boosters (T-0) the vessel writes the real time of liftoff and its name into `Config\MFD\ShuttleFDOMFD\<mission>.txt` (the lines `LAUNCHDATE0..4` and `SHUTTLE`; the target and the maneuvers of the file stay) and into `Config\SSV\LaunchTime.txt`; the FDO loads the file with its load key.
- **GPC to MDM communication:** the first strike of an MDM is cleared by a good answer (two single losses of the power of an MDM with a pause between no longer give a false I/O ERROR).
- **Clocks:** the displays and the messages of the GPC show the GMT until the boosters are ignited and the MET after.
- **Electrical system:** line losses closer to the real ones (a drop of 1.4 V on a feeder at its design current instead of 0.4; losses of 3.4 percent of the energy of the loads, the real ones are about 5).
- **Jet chatter:** the moment of the primary jets from the geometry, the rate band not finer than the impulse of the shortest firing, a prediction of the impulse that is left: a maneuver does not burn hundreds of kilograms (621 kg in one maneuver in a flight of Discovery); at 20 and 120 frames per second chatter at the end of a maneuver is still possible.
- **LVLH hold** with time acceleration (x100) and in PRI fixed; **PULSE holds the rate, not the attitude**, also on the rails (x300 and more); the hand controller in PULSE after a soft stop no longer accelerates the vessel for seconds.
- A maneuver type that was not initialized in the DAP is fixed (it broke the log before the first maneuver). The DAP log has the modes of rotation (`STATE`), `RHC`, `TRACE`, and the full angle and axis of the error (`ang`, `ax`) to study turns of 180 deg.

## RMS and rendezvous
- **Inertia of the joints:** the rate of a joint is limited by the torque of its motor over the inertia of the links and the payload (with the Hubble the acceleration takes seconds); auto brakes and joint failures (runaway, tachometer failure, dead motor; option `RMSRandomFailures`, scenario key `JOINT_FAULT`); protection and inrush currents of the drives.
- **Emergency jettison of the arm:** the new panel A14 (PYRO PORT RMS: ARM, SHLDR, RETENTION LATCHES, RMS LATCHES) by the PDRS documents (the guillotine first, then the separation); a live main bus is needed.
- **Rendezvous:** the navigation filter of the REL NAV (Kalman): the onboard target vector is loaded with an error (option `RelNavTargetError`) and refined by the Ku radar measurements; the Ku antenna in the GPC mode goes to the given angles, searches the target in a spiral and tracks it (SPEC 201: items 11-13, 16, 17).

## Flight logs and the flight report
- **Report on exit** (option `FlightReportOnExit`, on by default): one report in the style of a NASA technical debrief (timeline, consumables, energy, numbered off-nominal situations with probable causes, comparison with real figures, plots of the descent, pages of the payload, docking and the HST) in the folder of the run (`SSV_FlightLogs\<run code>\`) as html and pdf; every playthrough of a mission has its own code, and rollbacks and loads in the middle of a flight are handled.
- Logs: DAP, hydraulics (`_hyd_`, `RESP`), rotation (`_rot_`), electrics (`_eps_`), flight (`nav`: NAV, GUID, TOUCHDOWN, STOP), RCS (`rcs`), payload and arm (`PAYLOAD`, `ARM`, `DOCK`). Option `FlightDataLog` (on by default).

## Other
- **Electrics and C&W:** the main C&W is powered by the buses ESS 1BC and 2CA, not by the main ones (the loss of MNA no longer lights the whole panel F7). In the scenarios of the package **ESS BUS SOURCE FC 1, 2, 3 are ON**; check these switches in your old scenarios.
- **APU and scenarios:** the speed of a running APU in the scenarios is 100%; training scenarios: an explosion of the APU 3 by a 20 s timer (key `Explode`) with a leak of the fluid of the system 3, a fire of the APU 3 on the final.
- **Loading and controllers:** the controllers are listed in the background with a cache (`Config\SSV\Controllers\DeviceCache.txt`): start and exit are faster.
- **Checks of the code:** a test stand of the subsystems without Orbiter (99 tests under the AddressSanitizer), checks of the data, the encoding (24 files converted to UTF-8) and the style (`tools\check-all.ps1`).

## Known limitations
- An MDM without power is silent with no messages of the computers; the power of the GPCs, IPL, IDPs, ODS, the boosters and the external tank is not modeled in the EPS yet (dev.6).
- 14 controls of the panel R1 (CONTROL BUS PWR, payload power) do not feed anything; the payload is not powered from the vehicle; the powerdown groups A, B and C cannot be switched.
- Part of the values of the electrical system are estimates without documents (resistance of the feeders, the behavior of the electronics at a voltage drop); the losses in the lines are smaller than the real ones.
- The use of the vernier RCS propellant in the LVLH hold is 0.3 to 0.45 lb per hour in the test stand (the planning figure 0.7 includes the disturbances of the flight that the stand does not have).
- Tanks (pressure, temperature, gauging), thermodynamics, life support and the thermal model of the entry are not implemented.
- Not validated in the game: everything above (the check lists of the project list what to test).

Russian version: [DEV_BUILD_RU.md](DEV_BUILD_RU.md).
