# Space Shuttle Vessel 1.17-dev.5.1 (pre-release)

Changes since **1.17-dev.5**, for Orbiter 2024 x86.

## Flight dynamics and upstream integration
- Integrated applicable original SSV v1.18 changes through 2176cf0, preserving fork systems. Corrected aerodynamic tables, sideslip angle units and yaw coefficient scaling; updated IUS targeting and event timer precision.
- Adapted aft cockpit panels A11–A15, EDO variants and mesh normals, CCTV monitor brightness and saved controls with EPS loads, C&W acceleration behavior, HUD declutter and frame-safe cockpit actions. Improved Mission Editor configuration, I-load filtering and IUS calculations in source.
- Corrected MM105 LVLH reference angular velocity and prediction of combined vernier jet impulses using actual mass properties and time acceleration. Physical acceptance measured maximum LVLH errors of 1.64°, 2.246° and 1.48° at ×1, ×10 and ×100 respectively.
- Immediate analog RHC movement, exclusive physical-axis assignments for RHC/THC/RPTA, independent translation axes and preserved keyboard control.

## Checklist MFD
- Integrated airqualityanthony’s SSV-Checklist (based on Project Apollo NASSP), with ten mission workbooks, ordinary and external MFDs, shared progress, scenario persistence, advisory scheduling and nested/deferred procedures.
- Mission-specific prelaunch, insertion, OMS, safing and orbital procedures; actual subsystem indications, early OMS maneuver preparation, manual verification, AUTO acknowledgment of supported controls and accepted DPS commands, sequential key highlighting and consistent colors. Completed procedures and obsolete offers are suppressed. Improved BIFF8 parsing and marker resource lifetime.
- Includes Markdown/PDF checklists and the Checklist MFD guide. User missions select applicable RMS/docking operations from their configuration.

## Reports and verification
- Corrected ascent event detection, stage timing, measured OMS burn counts and propellant reconciliation in Flight Report; improved telemetry and targeted profiling of HUD, checklist, save and exit operations. Optimized incremental builds, isolated parallel tests and verified release artifacts.

## Known limitations
- Some R1 and aft-panel controls, thermal behavior, GPC diagnostics and payload functions remain incomplete. MPS dump duration/consumption and historical APU/HYD shutdown sequence require further investigation. RMS guillotine electrical isolation and detached arm joint pose require work.
- Vernier visual jet positions and excessive firing/consumption at time acceleration remain open. Ascent corridor displays are static. RMS controller animations and full CCTV camera/monitor color and contrast processing are pending.
- Historical FDF coverage is limited for some missions; certain specialized RMS/IUS/APDS operations remain manual. STS-101 DRIFT_TIME and exact late ET/MPS historical conditions remain uncertain. Intermittent exit delays and D3D9 scenario-change errors were investigated but their complete causes are unconfirmed.
- Mission Editor and Shuttle FDO MFD remain separate tools. Third-party license terms, including GeneralVehicle in CT/OTS, are documented; the project root license is unchanged.

## Installation and credits
Extract the ZIP into Orbiter 2024 x86 with file replacement. Flight Report is in `Utils/SSV_FlightReport`. Verify the SHA-256 sidecar. Includes Hubble dependencies and STS-31, within HST(EX) redistribution permission. LDEF/STS-32 are excluded. Credits to GLS-SSV, jalexb88, airqualityanthony, Project Apollo NASSP, Donamy, Felix24 and BrianJ; see included credits and licenses.
