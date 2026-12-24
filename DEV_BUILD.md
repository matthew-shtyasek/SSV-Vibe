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

## Flight reports, reliability and performance

- Automatic HTML/PDF flight debrief on exit and continued logging when a flight is resumed. Expanded navigation, RCS valve, electrical, attitude, OMS and separation telemetry.
- Reduced graphics work during centre-of-gravity updates and reduced synchronous logging.
- Refined APU shutdown and training scenario behavior, instrument needle response, and GMT/MET switching.

## Known limitations

- Fourteen R1 controls and some aft panel functions are not connected. Detailed GPC power/fault detection, payload power and powerdown groups remain incomplete. Some electrical and thermal parameters are estimates.
- The mission-specific STS-101 DRIFT_TIME I-load has not been established. Late ET venting/thermal behavior is approximate; exact historical conditions of the tank and MPS dump are unavailable.
- Intermittent stalls at ×10 and graphics-memory errors after repeated scenario changes have been observed. Their root causes remain unconfirmed.
- The Mission Editor and Shuttle FDO MFD remain separate tools.

## Installation

Extract the release ZIP into Orbiter 2024 x86, allowing file replacement. The flight report executable is in `Utils/SSV_FlightReport`. The distribution includes Hubble dependencies and STS-31 scenarios.
