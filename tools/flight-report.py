"""Flight report: a technical debrief of a simulated run, made from the flight logs of SSV (Discovery_*.log, _rot_, _hyd_, _eps_) and, if given, the scenarios before and after.
The report is in English, laid out as a technical debrief (cover page, mission brief, sequence of events with timecodes, vehicle performance by system with the charts that matter,
anomaly summary, comparison with reference data, a section of the detailed charts, appendices). There is one report: what is not in the body is in the detailed charts and the appendices. The output is one self-contained html page (the charts are inline svg) and, with --pdf, a pdf made by Edge.

Usage:
  python flight-report.py --list [--logs DIR]                     the runs that are in the folder
  python flight-report.py [--logs DIR] [--vessel NAME] [--session STAMP|latest] [--mission STS-31] [--before A.scn] [--after B.scn] [--out DIR] [--pdf]

A run is the set of logs that were opened together (the rotation, hydraulics and power logs begin within two minutes of each other, the log of the orbit DAP begins when the
DAP is first used); STAMP is the beginning of the date and time of the files (20261110_2245). The mission is the one given with --mission, else the MISSION line of the
scenario given with --after or --before, else the one of the last saved scenario (Scenarios\\(Current state).scn), marked as assumed.
The real numbers of the comparison table have their sources in COMPARE; the ones with [E] are estimates and not published values.
"""
import argparse, bisect, collections, datetime, html, io, json, math, os, re, shutil, subprocess, sys, tempfile, time, types

HERE = os.path.dirname(os.path.abspath(__file__))
ORBITER = os.path.normpath(os.path.join(HERE, '..', '..', 'Orbiter2024'))
DEFAULT_LOGS = os.path.join(ORBITER, 'SSV_FlightLogs')
EDGE = r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe'

KG2LB = 2.2046226
KM2NMI = 0.539957
FT_PER_M = 3.280839895
KT_PER_MS = 1.943844
NMI_M = 1852.0
RHO0 = 1.225  # [kg/m3] sea level density, for the equivalent airspeed
ASCENT_LOAD_LIMIT_G = 3.0  # the Shuttle limits the ascent acceleration to 3 g (throttling before MECO)
ENTRY_LOAD_LIMIT_G = 2.5  # the normal load factor limit of the Shuttle on entry
ENTRY_MM_STAGES = (3, 6)  # the major modes 3xx and 6xx are the deorbit, entry and the return to the launch site
SITE_MAX_DISTANCE_M = 100000.0  # a touchdown this near a known site is on that site
# landing sites of the Shuttle: (name, latitude, longitude) [deg], to the precision of a few km
SITES = [('Kennedy Space Center, Shuttle Landing Facility', 28.62, -80.69), ('Edwards AFB, Rogers Dry Lake', 34.91, -117.89), ('White Sands Space Harbor', 32.94, -106.42),
         ('Vandenberg AFB', 34.73, -120.58), ('Moron AB, Spain', 37.17, -5.62), ('Zaragoza AB, Spain', 41.67, -1.04), ('Istres, France', 43.52, 4.92),
         ('Banjul, Gambia', 13.34, -16.65), ('Ben Guerir, Morocco', 32.15, -7.88), ('Gander, Canada', 48.94, -54.57)]
G0 = 9.80665
SESSION_GAP_S = 120.0  # the primary logs of a run begin within this time
OMS_ISP_S = 313.0  # [s] of the OMS engine (the vacuum specific impulse), for the velocity that a loss of mass gives
OMS_FLOW_KG_S = 8.7  # [kg/s] one OMS engine
PRIMARY_JET_FLOW_KG_S = 1.4  # [kg/s] one primary RCS jet
SEGMENT_MIN_FLOW_KG_S = 0.5  # a loss of mass faster than this may be a burn or a dump
SEGMENT_MIN_KG = 10.0  # the mass in the log is whole kilograms: a smaller loss is a rounding
ARM_SAMPLE_S = 10.0  # the arm writes its joints this often while it moves
ASCENT_MIN_DURATION_S = 120.0  # a loss of mass that fast for a shorter time is a payload let go (a step), not the ascent
ASCENT_MIN_FLOW_KG_S = 100.0  # the boosters and the main engines (an OMS engine is 8.7 kg/s)
OMS_DETECT_MIN_FLOW_KG_S = 7.0  # four primary jets pushing one way are 5.6 kg/s: more than this for a long time is an OMS engine
OMS_DETECT_MIN_S = 20.0
ON_PAD_MASS_KG = 1.5e6  # a vehicle heavier than this has the tank and the boosters
RATE_ANOMALY_DEG_S = 1.0  # a rotation rate above this is not a normal hold or maneuver
FC_COOLANT_LIMIT_F = 204.0  # [F] the coolant loop of the cells holds the stack here at 7 kW (EPSModel.h FC_STACK_F)
FC_DESIGN_LIMIT_F = 264.0  # [F] the design temperature of a cell: the stack and 60 F, what a lost coolant pump heats it by in 6 minutes (EPSModel.h FC_STACK_LIMIT_F); a cell above 7 kW runs hotter than the loop holds, and the rules of 10 kW for an hour and 12 kW for 15 minutes keep it under this
FC_DESIGN_MARGIN_F = 5.0  # [F] a stack this near to the design temperature is an anomaly
TOUCHDOWN_SINK_LIMIT_FT_S = 9.6  # the main gear sink rate limit (JSC-23266 appendix B); the nominal sink rate is 2 to 3 ft/s
TOUCHDOWN_GS_LIMIT_KT = 225.0  # the highest certified groundspeed at touchdown (JSC-23266 appendix B)
TOUCHDOWN_PITCH_LIMIT_DEG = 14.6  # the highest pitch angle at touchdown, tail clearance (JSC-23266 appendix B)
TOUCHDOWN_X_RANGE_FT = (1000.0, 4000.0)  # the aim point is 2500 ft down the runway; 1000 ft is the high-energy case and 4000 ft the low-energy one (JSC-23266 5.7)
TOUCHDOWN_MIN_KEAS = ((200000.0, 185.0), (220000.0, 195.0), (1e9, 205.0))  # the lowest touchdown speed at 1000 ft by the weight, lb to KEAS (JSC-23266 appendix B)
TOUCHDOWN_SPEED_EXCESS_KEAS = 15.0  # a touchdown this much over the speed of its weight is called fast [E]
TOUCHDOWN_Y_LIMIT_FT = 50.0  # a touchdown further from the centerline is called off-center [E]
# Known individual landing strips in the SSV runway database (length, width in ft).
# NASA ALT, KSC SLF and White Sands HAER; EDWARDSAFBI13-100 tables 4.1/4.4.
LANDING_STRIPS_FT = {
    'KSC15': (15000, 300), 'KSC33': (15000, 300),
    'EDW04': (14013, 300), 'EDW22': (15013, 300),
    'EDW05': (15000, 300), 'EDW23': (15000, 300),
    'EDW15': (16300, 300), 'EDW33': (16300, 300),
    'EDW17': (15000, 300), 'EDW35': (15000, 300),
    'EDW18': (15000, 300), 'EDW36': (15000, 300),
    'NOR05': (15000, 300), 'NOR17': (15000, 300), 'NOR23': (15000, 300), 'NOR35': (15000, 300),
}
LANDING_CAUSES = {'td_sink': ('speed', 'pitch', 'range', 'wind'), 'td_speed': ('speed', 'wind'), 'td_pitch': ('pitch', 'speed'), 'td_range': ('speed', 'range', 'wind'), 'td_lateral': ('lateral', 'wind')}  # the causes that are checked for a landing anomaly
CAUSE_LOOKBACK_S = 120.0  # the log is searched this far back from an anomaly for what led to it
LARGE_LOAD_STEP_KW = 2.0  # a rise of the electrical load of this much within the lookback is a large load switched on [E]
TIME_ACC_RISK = 10.0  # at this time acceleration or more the attitude control runs with large steps [E]
DOCK_PAGE_WINDOW_S = 1800.0  # a burn of the run this near to a reference burn of the real flight is the same burn
RHC_NEAR_S = 5.0  # a hand controller input this near to an event is its probable cause
FC_POWER_NO_LIMIT_KW = 7.0  # a fuel cell may give this power without a time limit; 12 kW for 15 minutes; 10 kW for an hour (SSV PLAN 12.6, the fuel cell document)
FC_POWER_15MIN_KW, FC_POWER_15MIN_S = 12.0, 900.0
FC_POWER_1H_KW, FC_POWER_1H_S = 10.0, 3600.0
PAYLOAD_STEP_MIN_KG = 500.0  # an instant change of the mass of the vehicle (a payload let go or taken) at least this
PAYLOAD_SAME_S = 30.0  # a step of the mass this near to a payload operation of the latches is that operation
PAYLOAD_STEP_MAX_S = 12.0  # ... between two samples of the rotation log this far apart
ASCENT_STEP_MARGIN_S = 60.0  # the separations of the boosters and of the tank are not payloads
MAIN_BUS_MIN_V = 24.0  # [V] below this the main bus is in trouble (it is 0 V when the bus is not powered)
BUS_POWERED_V = 5.0
MIN_TABLE_SECONDS = 60.0  # the modes of the DAP shorter than this go to the line "other"
HOLD_ERR_DEG = 2.0  # an interval of the DAP log with the error and the rate under these at both ends is a hold of the attitude
HOLD_RATE_DEG_S = 0.05
HOLD_MIN_S = 600.0  # a hold shorter than this is not compared with the real one
FC_SAMPLE_S = 10.0  # the lines FC of the power log
TIER1_SYSTEMS = ('IFA', 'LOAD', 'MM', 'OMS', 'ASCENT', 'ENTRY', 'LANDING', 'PAYLOAD', 'DOCK')  # always in the sequence of events
TIER2_SYSTEMS = ('APU', 'C/W', 'EPS')  # the key events of these are in the standard report (the crew switching and the DAP changes are in the full one)
NEAR_ANOMALY_S = 60.0  # a DAP change or a crew action this near to a row of tier 1 is shown in the standard report
MESSAGES_STANDARD_MAX = 15
CLUSTER_S = 5.0  # events of one system this close are one row of the summary
ALARM_CLUSTER_S = 2.0  # annunciations that begin this close are one anomaly
CAUSE_WINDOW_S = 10.0  # a crew action this long before a fault is named as its probable cause
ATMOSPHERE_GAP_S = 120.0  # the lines of the aerosurface log that are this apart are two flights in the air
MODE_ROW_MIN_S = 60.0  # a change of the DAP mode this soon after the last one is not a row of the summary
CHART_MAX_POINTS = 500
CHATTER_GAP_S = 5.0  # events of one kind that are closer than this (mission time) belong to one burst
CHATTER_MIN = 4  # a burst of at least so many events is one line of the log of the events: a limit cycle of the simulation (an alarm that is on and off at every step) writes thousands
EVENTS_PLACEHOLDER = '@@EVENTS_FILE@@'  # the name of the document with the complete log of the events, known when the files are written
PDF_WAIT_S = 30  # how long to wait for Edge to write the pdf

# (real value, unit, what, source); the ones with [E] are estimates
COMPARE = {
    'vern_lvlh': (0.7, 'lb/hr', 'Vernier RCS, LVLH attitude hold (Y-POP) at 100 nmi', 'NTRS 19770011252 (JSC 1977), Table II'),
    'vern_inrtl': (3.6, 'lb/hr', 'Vernier RCS, inertial attitude hold (Y-POP) at 100 nmi', 'NTRS 19770011252 (JSC 1977), Table II'),
    'vern_inrtl_worst': (11.9, 'lb/hr', 'Vernier RCS, inertial hold of an arbitrary attitude (reference range 3.6 lb/hr in Y-POP to 11.9 lb/hr in Z-POP)', 'NTRS 19770011252 (JSC 1977), Table II'),
    'fc_o2': (0.74, 'lb/kWh', 'Fuel cell oxygen per kWh', 'SSV PLAN 16.6a [E]: 8:1 by mass with the hydrogen, 1.48 V per cell'),
    'fc_h2': (0.093, 'lb/kWh', 'Fuel cell hydrogen per kWh', 'SSV PLAN 16.6a [E]'),
    'sts116_vern_firing': (14099.56 / 10522.0, 's', 'Mean vernier firing, whole mission (STS-116)', 'STS-116 mission report (ibiblio)'),
    'sts116_pri_firing': (1032.76 / 3275.0, 's', 'Mean primary jet firing, whole mission (STS-116)', 'STS-116 mission report (ibiblio)'),
}

# brief descriptions of the missions that SSV has (facts of the real flights; the ones never flown say so)
MISSIONS = collections.OrderedDict([
    ('STS-1', dict(vehicle='Columbia (OV-102)', dates='12-14 April 1981', crew='John W. Young, Robert L. Crippen', payload='None (first orbital flight test)',
                   brief='First orbital flight of the Space Shuttle. A 54-hour, 36-orbit flight test of Columbia: ascent, on-orbit systems checkout, payload bay door operation, entry and an unpowered landing at Edwards AFB.')),
    ('STS-3', dict(vehicle='Columbia (OV-102)', dates='22-30 March 1982', crew='Jack R. Lousma, C. Gordon Fullerton', payload='OSS-1 pallet',
                   brief='Third orbital flight test. Thermal soak tests of the orbiter, operation of the remote manipulator system with the OSS-1 science pallet, and the only Shuttle landing at White Sands, New Mexico.')),
    ('STS-8', dict(vehicle='Challenger (OV-099)', dates='30 August - 5 September 1983', crew='Richard H. Truly, Daniel C. Brandenstein, Dale A. Gardner, Guion S. Bluford, William E. Thornton', payload='INSAT-1B',
                   brief='First night launch and first night landing of the Shuttle. Deployment of the Indian communications satellite INSAT-1B and tests of the remote manipulator system with a payload flight test article.')),
    ('STS-26R', dict(vehicle='Discovery (OV-103)', dates='29 September - 3 October 1988', crew='Frederick H. Hauck, Richard O. Covey, John M. Lounge, George D. Nelson, David C. Hilmers', payload='TDRS-C',
                     brief='Return to flight after the loss of Challenger. Deployment of the tracking and data relay satellite TDRS-C with its inertial upper stage, with the redesigned solid rocket boosters and a new crew escape system.')),
    ('STS-31', dict(vehicle='Discovery (OV-103)', dates='24-29 April 1990', crew='Loren J. Shriver, Charles F. Bolden, Steven A. Hawley, Bruce McCandless II, Kathryn D. Sullivan', payload='Hubble Space Telescope (HST)',
                    brief='Deployment of the Hubble Space Telescope with the remote manipulator system from an orbit of about 330 nmi, one of the highest flown by a Shuttle. The scenario exercises the arm and long attitude holds with a heavy payload in the bay.')),
    ('STS-32', dict(vehicle='Columbia (OV-102)', dates='9-20 January 1990', crew='Daniel C. Brandenstein, James D. Wetherbee, Bonnie J. Dunbar, Marsha S. Ivins, G. David Low', payload='Syncom IV-F5, Long Duration Exposure Facility (LDEF)',
                    brief='Deployment of the Syncom IV-F5 communications satellite and retrieval of the Long Duration Exposure Facility with the remote manipulator system after almost six years in orbit (the LDEF is the payload the SSV scenario uses).')),
    ('STS-76', dict(vehicle='Atlantis (OV-104)', dates='22-31 March 1996', crew='Kevin P. Chilton, Richard A. Searfoss, Ronald M. Sega, Michael R. Clifford, Linda M. Godwin, Shannon W. Lucid', payload='SPACEHAB, docking module for Mir',
                    brief='Third Shuttle-Mir docking mission. Rendezvous and docking with the Russian space station Mir, transfer of Shannon Lucid to Mir for her long-duration stay, and the first US spacewalk around a docked station.')),
    ('STS-101', dict(vehicle='Atlantis (OV-104)', dates='19-29 May 2000', crew='James D. Halsell Jr., Scott J. Horowitz, Mary E. Weber, Jeffrey N. Williams, James S. Voss, Susan J. Helms, Yury V. Usachev', payload='SPACEHAB logistics, ISS outfitting',
                     brief='International Space Station assembly flight 2A.2a. Docking with the station before the arrival of the Russian service module, repairs and outfitting, and a reboost of the station.')),
    ('STS-107', dict(vehicle='Columbia (OV-102)', dates='16 January - 1 February 2003', crew='Rick D. Husband, William C. McCool, Michael P. Anderson, Kalpana Chawla, David M. Brown, Laurel B. Clark, Ilan Ramon', payload='SPACEHAB Research Double Module',
                     brief='A 16-day science mission of Columbia with a round-the-clock research program. The orbiter was lost during entry on 1 February 2003; the scenario trains the entry and the crew response.')),
    ('STS-126', dict(vehicle='Endeavour (OV-105)', dates='14-30 November 2008', crew='Christopher J. Ferguson, Eric A. Boe, Donald R. Pettit, Stephen G. Bowen, Heidemarie M. Stefanyshyn-Piper, R. Shane Kimbrough, Sandra H. Magnus', payload='Leonardo MPLM',
                     brief='International Space Station assembly flight ULF2. Delivery of the Leonardo logistics module and equipment to expand the station crew from three to six.')),
    ('STS-61G', dict(vehicle='Atlantis (OV-104)', dates='planned May 1986, never flown', crew='David M. Walker, Ronald J. Grabe, Norman E. Thagard, James D. A. van Hoften', payload='Galileo / Centaur G-Prime',
                     brief='Planned Shuttle-Centaur mission to launch the Galileo Jupiter probe with a liquid-fuel upper stage. Cancelled after the loss of Challenger; the scenario flies it as it was planned.')),
    ('STS-81I', dict(vehicle='Atlantis (OV-104)', dates='planned April 1988, never flown', crew='not assigned in the scenario', payload='Magellan / Centaur G',
                     brief='Planned Shuttle-Centaur launch of the Magellan Venus radar mapper. The program was cancelled after the loss of Challenger (Magellan flew in 1989 on STS-30 with a solid upper stage).')),
    ('STS-62A', dict(vehicle='Discovery (OV-103)', dates='planned 1986, never flown', crew='not assigned in the scenario', payload='classified payload (Vandenberg)',
                     brief='The first planned Shuttle launch from Space Launch Complex 6 at Vandenberg AFB into a polar orbit. Cancelled after the loss of Challenger.')),
    ('STS-62B', dict(vehicle='Discovery (OV-103)', dates='hypothetical', crew='not assigned in the scenario', payload='none',
                     brief='A hypothetical launch from Vandenberg to a 150 x 150 nmi, 98 degree orbit, made for SSV.')),
    ('STS-62C', dict(vehicle='Discovery (OV-103)', dates='hypothetical', crew='not assigned in the scenario', payload='none',
                     brief='A hypothetical flight with the 38/28 entry profile and a 100 x 100 nmi insertion orbit, made for SSV.')),
])

RUN_DIR_RE = re.compile(r'^[0-9A-Fa-f]{12}$')  # the folder of a run: its identifier (FlightLog.h)
RUN_LOG_RE = re.compile(r'^(?P<vessel>.+)_(?P<kind>dap|eps|hyd|rot|nav|rcs|oms)\.log$')
TIME_RE = re.compile(r'^(?P<tag>\S+)\s+(?:id=\d+\s+)?(?P<key>simt|t)=(?P<val>-?\d+(?:\.\d+)?)')
MET_RUNNING_S = 0.5  # the MET of a line above this is running (before the liftoff the MET is 0)
ROLLBACK_TOLERANCE_S = 5.0  # a load that begins this much before the end of the previous part (the line END) is a rollback
ROLLBACK_TOLERANCE_NO_END_S = 45.0  # the same when the game ended without the line END (a crash): the last line of the log is up to this far from the end
# what the report looks for in the log for a mission: (the objective, 'release' = the payload is let go, 'capture' = a payload is taken in)
OBJECTIVES = {
    'STS-31': [('Deploy the Hubble Space Telescope', 'release')],
    'STS-32': [('Retrieve the Long Duration Exposure Facility', 'capture')],
    'STS-26R': [('Deploy the TDRS-C satellite', 'release')],
    'STS-8': [('Deploy the INSAT-1B satellite', 'release')],
    'STS-61G': [('Deploy Galileo with its Centaur', 'release')],
    'STS-81I': [('Deploy Magellan with its Centaur', 'release')],
}
# the steps of a mission with a payload: (step, who, the reference of the real flight, what the log can tell: 'bay' = the latches of the bay let the payload go, 'grapple' / 'release' = the arm,
# None = not in the logs of SSV (the add-on of the payload, the ground)). The reference MET is in seconds; sources: STS-31 press kit (PK), mission report (MR), docs\HST_deploy_research_RU.md.
MISSION_PAGES = {
    'STS-31': dict(title='Hubble Space Telescope deployment', payload='HST', steps=[
        ('Payload bay doors open; HST outgasses for several hours', 'crew', 'PK p.22', None, None),
        ('HST main power on from the aft flight deck, with the permission of the ground', 'crew', 'PK p.22', None, None),
        ('HST internal power on and the orbiter power off (morning of the second day)', 'crew', 'PK p.24', None, None),
        ('Umbilical disconnected (orbit 16)', 'crew / ground', 'PK p.5', None, None),
        ('HST grappled with the arm, latches opened, lifted out of the bay', 'crew (RMS)', 'PK p.24; MR', 'grapple', None),
        ('Solar arrays unfurled (the second array stuck, three attempts)', 'ground', 'PK p.24; MR', None, None),
        ('High gain antennas deployed', 'ground', 'PK p.24', None, None),
        ('HST released by the arm', 'crew (RMS)', 'MR: 19:37:51 GMT on 25 April 1990 = MET 001/07:04:00', 'release', 31 * 3600 + 4 * 60),
        ('Two RCS separation maneuvers; the orbiter stays near for about two days', 'crew', 'PK p.24; MR', None, None),
        ('Aperture door opened after the release (orbit 39, third day)', 'ground', 'PK p.24', None, None)]),
}
# the steps of the docking of a mission (sources: the mission reports of STS-76, STS-101 and STS-126 on the ibiblio Shuttle library): (step, who, reference text, what the log can tell, reference MET in seconds).
# kind: 'burn' = the nearest OMS burn of the run, 'ring-out', 'capture', 'hard-mate', 'undock' = the lines DOCK of the log, None = not in the logs of SSV.
DOCKING_PAGES = {
    'STS-76': dict(title='Docking with Mir', target='Mir', steps=[
        ('NC1 rendezvous burn (OMS-3, 42.8 s, 69 ft/s)', 'crew', 'MR: MET 000/03:42:25.8', 'burn', 3 * 3600 + 42 * 60 + 25.8),
        ('NC2 rendezvous burn (OMS-4, 9.8 s, 8 ft/s)', 'crew', 'MR: MET 000/15:36:00.2', 'burn', 15 * 3600 + 36 * 60 + 0.2),
        ('NC3 rendezvous burn (OMS-5, 57.2 s, 93 ft/s)', 'crew', 'MR: MET 001/01:11:22.8', 'burn', 86400 + 3600 + 11 * 60 + 22.8),
        ('Docking system powered, guide ring extended to the ready-to-dock position', 'crew', 'MR: MET 001/01:32', 'ring-out', 86400 + 3600 + 32 * 60),
        ('NC4 rendezvous burn (OMS-6, 85.4 s, 141 ft/s)', 'crew', 'MR: MET 001/14:03:33.6', 'burn', 86400 + 14 * 3600 + 3 * 60 + 33.6),
        ('Terminal initiation burn TI (OMS-7, 11 s, 9 ft/s)', 'crew', 'MR: MET 001/15:38:34.2', 'burn', 86400 + 15 * 3600 + 38 * 60 + 34.2),
        ('Docking system powered for the docking; Ku-band radar tracks Mir to 330 ft', 'crew', 'MR: MET 001/17:41 and 001/17:37', None, None),
        ('Docking to Mir', 'crew', 'MR: MET 001/18:37:05.9', 'capture', 86400 + 18 * 3600 + 37 * 60 + 5.9),
        ('Hatch opened after the pressure equalization', 'crew', 'MR: MET 001/20:18', None, None),
        ('Hooks opened and undocking complete (hook drive about 2.5 min)', 'crew', 'MR: MET 006/16:54:59.4', 'undock', 6 * 86400 + 16 * 3600 + 54 * 60 + 59.4),
        ('Low-Z separation and the final separation burn with two thrusters (12.5 s)', 'crew', 'MR: MET 006/16:55 and 006/17:55', None, None)]),
    'STS-101': dict(title='Docking with the International Space Station', target='ISS', steps=[
        ('NC2 rendezvous burn (left engine valve problem: the right engine is used afterwards)', 'crew', 'MR: MET 000/15:38:14', 'burn', 15 * 3600 + 38 * 60 + 14),
        ('Docking to the ISS', 'crew', 'MR: MET 001/18:32:59', 'capture', 86400 + 18 * 3600 + 32 * 60 + 59),
        ('ISS assembly power converters activated (APCU 1 and 2)', 'crew', 'MR: MET 001/21:17', None, None),
        ('ISS reboost maneuvers with the RCS (the third at MET 006/13:21:28, 26 primary pulses)', 'crew', 'MR: MET 006/13:21:28', None, None),
        ('Undocking from the ISS; separation with a low-Z pulse nine seconds later', 'crew', 'MR: MET 007/12:51:28', 'undock', 7 * 86400 + 12 * 3600 + 51 * 60 + 28)]),
    'STS-126': dict(title='Docking with the International Space Station', target='ISS', steps=[
        ('NC2 rendezvous burn (right engine, 10.4 s, 7.5 ft/s)', 'crew', 'MR: MET 000/16:58:58.8', 'burn', 16 * 3600 + 58 * 60 + 58.8),
        ('Docking ring extended (dual motor, 76 percent)', 'crew', 'MR: MET 001/02:30:32', 'ring-out', 86400 + 2 * 3600 + 30 * 60 + 32),
        ('NH nominal height burn (OMS-5, 81.2 s, 125.8 ft/s)', 'crew', 'MR: MET 001/16:08:23.6', 'burn', 86400 + 16 * 3600 + 8 * 60 + 23.6),
        ('NC4 rendezvous burn (OMS-6, 60.4 s, 94.3 ft/s)', 'crew', 'MR: MET 001/16:48:14.8', 'burn', 86400 + 16 * 3600 + 48 * 60 + 14.8),
        ('Terminal initiation burn TI (OMS-7, 13 s, 9.9 ft/s)', 'crew', 'MR: MET 001/18:31:09.2', 'burn', 86400 + 18 * 3600 + 31 * 60 + 9.2),
        ('R-bar pitch maneuver for the station photographs (peak rate 0.7 deg/s)', 'crew', 'MR: MET 001/20:12:23', None, None),
        ('Docking system activated', 'crew', 'MR: MET 001/20:38:57', None, None),
        ('Capture of the ISS (soft dock); the damping of the motion takes about 38 min', 'crew', 'MR: MET 001/21:05:38', 'capture', 86400 + 21 * 3600 + 5 * 60 + 38),
        ('Ring retraction, hooks closed, final ring extension: the docking is complete', 'crew', 'MR: MET 001/21:50:12', 'hard-mate', 86400 + 21 * 3600 + 50 * 60 + 12),
        ('Undocking command; the hooks are driven open in 2 min 7 s', 'crew', 'MR: MET 013/13:49:41', None, None),
        ('Separation from the ISS', 'crew', 'MR: MET 013/13:51:46', 'undock', 13 * 86400 + 13 * 3600 + 51 * 60 + 46)]),
}
FILE_RE = re.compile(r'^(?P<vessel>.+?)_(?:(?P<kind>eps|hyd|rot)_)?(?P<d>\d{8})_(?P<t>\d{6})\.log$')
OV_NAMES = {'Columbia': 'OV-102', 'Challenger': 'OV-099', 'Discovery': 'OV-103', 'Atlantis': 'OV-104', 'Endeavour': 'OV-105'}

# colours of the checklists of SSV
NAVY, STEEL, PALE, MIST, LINE, INK = '#0b3d6b', '#8aa6c1', '#dde8f3', '#f3f6fa', '#c3cfdb', '#1a1f2b'
AMBER, RED, GREEN, TEAL = '#c77d00', '#b3261e', '#1f7a4d', '#1d7a8c'


# ---- parsing helpers

def kv(line):
    """The fields key=value of a line of the log (the lists with commas stay as a text)."""
    out = {}
    for tok in line.split():
        if '=' in tok:
            k, v = tok.split('=', 1)
            out[k] = v
    return out


def num(d, k, default=0.0):
    try:
        return float(d.get(k, default))
    except ValueError:
        return default


def nums(d, k, n=3):
    try:
        v = [float(x) for x in d[k].split(',')]
    except (KeyError, ValueError):
        v = []
    return v + [0.0] * (n - len(v))


def hms(t):
    t = int(round(t))
    sign = '-' if t < 0 else ''
    t = abs(t)
    return '%s%02d:%02d:%02d' % (sign, t // 3600, (t % 3600) // 60, t % 60)


def met_str(t):
    """MET as DDD/HH:MM:SS (a minus sign before launch)."""
    sign = '-' if t < 0 else ''
    t = abs(int(round(t)))
    return '%s%03d/%02d:%02d:%02d' % (sign, t // 86400, (t % 86400) // 3600, (t % 3600) // 60, t % 60)


def distance_m(lat1, lon1, lat2, lon2, radius=6371000.0):
    """The great-circle distance [m] between two points [deg]."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * radius * math.asin(min(1.0, math.sqrt(a)))


def keas(q_pa):
    """The equivalent airspeed [kt] of a dynamic pressure [Pa]."""
    return math.sqrt(max(q_pa, 0.0) * 2.0 / RHO0) * KT_PER_MS


def site_name(lat, lon):
    best = min(SITES, key=lambda site: distance_m(lat, lon, site[1], site[2]))
    d = distance_m(lat, lon, best[1], best[2])
    return (best[0], d) if d <= SITE_MAX_DISTANCE_M else ('no known landing site (%.2f, %.2f)' % (lat, lon), d)


def esc(x):
    return html.escape(str(x), quote=True)


def scan(folder):
    """{vessel: [run]}; a run = {'id', 'start': datetime, 'mtime', 'files': {kind: path}, 'legacy'}. The runs of a game that has the identifiers are the folders
    <logs>/<RUN_ID>/<vessel>_<kind>.log; the flat files <vessel>_<kind>_<date>_<time>.log of the older builds are one run each, grouped by the time that they were made."""
    result = collections.defaultdict(list)
    for name in sorted(os.listdir(folder)):
        path = os.path.join(folder, name)
        if os.path.isdir(path) and RUN_DIR_RE.match(name):
            per_vessel = collections.defaultdict(dict)
            for fn in sorted(os.listdir(path)):
                m = RUN_LOG_RE.match(fn)
                if m:
                    per_vessel[m.group('vessel')][m.group('kind')] = os.path.join(path, fn)
            for vessel, files in per_vessel.items():
                born = min(os.path.getctime(f) for f in files.values())
                result[vessel].append({'id': name.upper(), 'start': datetime.datetime.fromtimestamp(born), 'mtime': max(os.path.getmtime(f) for f in files.values()), 'files': files, 'legacy': False})
    found = collections.defaultdict(list)
    for name in sorted(os.listdir(folder)):
        m = FILE_RE.match(name)
        if not m:
            continue
        when = datetime.datetime.strptime(m.group('d') + m.group('t'), '%Y%m%d%H%M%S')
        found[m.group('vessel')].append((when, m.group('kind') or 'dap', os.path.join(folder, name)))
    for vessel, files in found.items():
        files.sort()
        sessions = []
        for when, kind, path in files:
            if kind == 'dap':
                continue
            # a log of a kind that the run already has begins another run
            if sessions and (when - sessions[-1]['last']).total_seconds() <= SESSION_GAP_S and kind not in sessions[-1]['files']:
                sessions[-1]['files'][kind] = path
                sessions[-1]['last'] = when
            else:
                sessions.append({'start': when, 'last': when, 'files': {kind: path}})
        for when, kind, path in files:
            if kind != 'dap':
                continue
            owner = None
            for sess in sessions:
                if sess['start'] <= when:
                    owner = sess  # the last run that began before this log
            if owner is not None and 'dap' not in owner['files']:
                owner['files']['dap'] = path
            else:
                sessions.append({'start': when, 'last': when, 'files': {'dap': path}})
        for sess in sessions:
            sess['id'] = sess['start'].strftime('%Y%m%d_%H%M%S')
            sess['legacy'] = True
            sess['mtime'] = max(os.path.getmtime(f) for f in sess['files'].values())
            result[vessel].append(sess)
    for runs in result.values():
        runs.sort(key=lambda r: r['mtime'])
    return result


def part_offsets(path):
    """For each part of a log (from a line BEGIN): the MET minus the time of the simulation, from the last line that carries both.
    The MET does not run before the liftoff (it is 0 in the lines of the pad), so the BEGIN of a part that begins on the pad has no MET that can be used; the lines after the liftoff have it."""
    offsets = []
    with io.open(path, encoding='utf-8', errors='replace') as f:
        for ln in f:
            if ln.startswith('BEGIN '):
                offsets.append(None)
            elif offsets and not ln.startswith('#'):
                a, b = re.search(r'simt=(-?[0-9.]+)', ln), re.search(r'met=(-?[0-9.]+)', ln)
                if a and b and float(b.group(1)) > MET_RUNNING_S:
                    offsets[-1] = float(b.group(1)) - float(a.group(1))
    return offsets


def load_log(path):
    """The lines of a log (without the comments) with the time of every line changed to the mission elapsed time, and what the log says about the parts of the run.

    A log of a run holds a part for every load of the scenario: it begins with the line BEGIN (the electrical power log has lines LOAD of its own: loads) (the time of the simulation and the MET of that moment: the time of the
    simulation begins again at every load) and ends with the line END (not when the game crashed). A part that begins before the end of the one before is a rollback: the player
    loaded an earlier state, and what the first path did after that moment is left out, so that the log is the path that the player really flew.
    A log of the older builds has no such lines: its times are kept (legacy).
    @return (lines, loads, rollbacks): loads = [dict of the fields of LOAD with 'end_t' and 'last_t'], rollbacks = [dict(from_t, to_t, real)]"""
    if not path:
        return [], [], []
    records, loads, rollbacks = [], [], []
    cur = None
    offsets = part_offsets(path)
    with io.open(path, encoding='utf-8', errors='replace') as f:
        for ln in f:
            ln = ln.rstrip('\n')
            if not ln.strip() or ln.startswith('#'):
                continue
            tag = ln.split(' ', 1)[0]
            if tag == 'BEGIN':
                d = kv(ln)
                d['met_t'] = num(d, 'met')
                d['simt_t'] = num(d, 'simt')
                offset = offsets[len(loads)] if len(loads) < len(offsets) else None
                if d['met_t'] <= MET_RUNNING_S and offset is not None:
                    d['met_t'] = d['simt_t'] + offset  # the part begins before the liftoff: the MET that it has later, counted back (negative)
                if loads:
                    prev = loads[-1]
                    prev_end = prev['end_t'] if 'end_t' in prev else prev.get('last_t', prev['met_t'])
                    tol = ROLLBACK_TOLERANCE_S if 'end_t' in prev else ROLLBACK_TOLERANCE_NO_END_S
                    if d['met_t'] < prev_end - tol:
                        rollbacks.append(dict(from_t=prev_end, to_t=d['met_t'], real=d.get('real', '')))
                        records = [r for r in records if r[0] < d['met_t']]
                loads.append(d)
                cur = d
                continue
            if tag == 'END':
                if cur is not None:
                    cur['end_t'] = num(kv(ln), 'met')
                continue
            if tag == 'PEG4_EVENT':
                d = kv(ln)
                if 'met_s' in d and 'gmt_s' in d:
                    t = num(d, 'met_s')
                    if cur is not None:
                        cur['oms_gmt0'] = num(d, 'gmt_s') - t
                    records.append((t, ln))
                    continue
            m = TIME_RE.match(ln)
            if cur is None or not m:
                t = float(m.group('val')) if m else None
                if t is not None:
                    records.append((t, ln))
                else:
                    records.append((-1.0e18, ln))
                continue
            t = cur['met_t'] + (float(m.group('val')) - cur['simt_t'])
            if 'oms_gmt0' in cur and tag in ('OMS', 'EVENT') and 'gmt' in kv(ln):
                precise = num(kv(ln), 'gmt') - cur['oms_gmt0']
                if abs(precise - t) < 1.0:
                    t = precise
            ln = ln[:m.start('val')] + ('%.2f' % t) + ln[m.end('val'):]
            cur['last_t'] = max(cur.get('last_t', t), t)
            records.append((t, ln))
    return [r[1] for r in records], loads, rollbacks


def read(path):
    return load_log(path)[0]


def scenario_mission(path):
    try:
        with io.open(path, encoding='utf-8', errors='replace') as f:
            for ln in f:
                m = re.match(r'\s*MISSION\s+(\S+)', ln)
                if m and not ln.strip().startswith('LCC'):
                    return m.group(1)
    except OSError:
        pass
    return ''


# ---- analysis

class Run:
    """Everything that the logs say about one run (no layout here)."""

    def __init__(self, vessel, session, scn_before, scn_after):
        self.vessel = vessel
        self.session = session
        self.scn_before, self.scn_after = scn_before, scn_after
        self.met0 = None  # MET = simt + met0
        self.detail = 'standard'  # the rows of the sequence of events (select_rows); the charts that are not in the body are in the section of the detailed charts
        self.annex = collections.OrderedDict()  # section -> [html] of the detailed charts
        self.cur_section = ''
        self.events = []  # dict(t, system, text, key)
        self.anomalies = []
        self.compare = []  # (what, value text, real text, verdict class, verdict text, source)
        self.key_figures = []
        logs = {k: load_log(session['files'].get(k)) for k in ('dap', 'rot', 'hyd', 'eps', 'nav', 'rcs', 'oms')}
        self.nav_lines, self.rcs_lines = logs['nav'][0], logs['rcs'][0]
        self.oms_lines = logs['oms'][0]
        dap, hyd, eps = logs['dap'][0], logs['hyd'][0], logs['eps'][0]
        self.dap_lines = dap
        self.rot = [kv(ln) for ln in logs['rot'][0] if ln.startswith('ROT ')]
        # the parts of the run (the loads of the scenario): the log that was opened at every load is the one that tells them best
        self.loads_by_kind = {k: v[1] for k, v in logs.items() if v[1]}
        self.has_loads = bool(self.loads_by_kind)
        primary = max(self.loads_by_kind, key=lambda k: len(self.loads_by_kind[k])) if self.loads_by_kind else None
        self.sessions = list(self.loads_by_kind[primary]) if primary else []
        # the rollbacks are seen in each log: the same one is found in all of them
        merged = []
        for k, v in logs.items():
            for rb in v[2]:
                for m in merged:
                    if abs(m['to_t'] - rb['to_t']) <= ROLLBACK_TOLERANCE_S:
                        m['from_t'] = max(m['from_t'], rb['from_t'])
                        break
                else:
                    merged.append(dict(rb))
        self.rollbacks = sorted(merged, key=lambda r: r['to_t'])
        if self.sessions and self.sessions[0].get('real'):
            try:
                session['start'] = datetime.datetime.strptime(self.sessions[0]['real'], '%Y-%m-%dT%H:%M:%S')
            except ValueError:
                pass
        self.entry = None
        for k, v in self.loads_by_kind.items():
            for d in v:
                if d.get('new') == '1' and (self.entry is None or d['met_t'] < self.entry['met_t']):
                    self.entry = d
        self.mission_in_log = next((d.get('mission') for v in self.loads_by_kind.values() for d in v if d.get('mission') not in (None, 'none')), '')
        self.states = [kv(ln) for ln in dap if ln.startswith('STATE ')]
        self.datas = [kv(ln) for ln in dap if ln.startswith('DATA ')]
        self.rhc = sum(1 for ln in dap if ln.startswith('RHC '))
        self.rhc_times = [num(kv(ln), 'simt') for ln in dap if ln.startswith('RHC ')]
        self.apus = collections.defaultdict(list)
        self.surf = [kv(ln) for ln in hyd if ln.startswith('SURF ')]
        self.brakes = [kv(ln) for ln in hyd if ln.startswith('BRAKE ')]
        for ln in hyd:
            if ln.startswith('APU '):
                d = kv(ln)
                self.apus[int(num(d, 'id'))].append(d)
        self.buses, self.fcs, self.evt_raw = [], collections.defaultdict(list), []
        for ln in eps:
            tag = ln.split(' ', 1)[0]
            if tag == 'BUS':
                d = kv(ln)
                parts = ln.split()
                try:
                    i = parts.index('MN')
                    mn = [float(x) for x in parts[i + 1:i + 4]]
                except (ValueError, IndexError):
                    continue
                self.buses.append(dict(t=num(d, 't'), mn=mn, gen=num(d, 'gen'), load=num(d, 'load'), loss=num(d, 'loss')))
            elif tag == 'FC':
                d = kv(ln)
                self.fcs[int(num(d, 'cell'))].append(d)
            elif tag == 'EVT':
                m = re.match(r'EVT t=([0-9.]+) (.*)$', ln)
                if m:
                    self.evt_raw.append((float(m.group(1)), m.group(2)))
        if self.has_loads:
            self.met0 = 0.0  # the times of the lines are the MET already
        elif self.states:
            self.met0 = num(self.states[0], 'met') - num(self.states[0], 'simt')
        self.t_end = self.find_end()
        self.analyse_time_acceleration()
        self.analyse_mass()
        self.analyse_oms()
        self.analyse_atmosphere()
        self.analyse_flight_data()
        self.analyse_phases()
        self.analyse_playthrough()
        self.analyse_dap()
        self.analyse_eps()
        self.analyse_hydraulics()
        self.analyse_brakes()
        self.finish_anomalies()

    # ---- helpers
    def find_end(self):
        t_end = 0.0
        for src in ([ln for ln in self.rot], self.buses, self.surf, self.datas):
            if src:
                last = src[-1]
                t_end = max(t_end, num(last, 'simt') if 'simt' in last else num(last, 't'))
        for apu in self.apus.values():
            t_end = max(t_end, num(apu[-1], 'simt'))
        return t_end

    def t_begin(self):
        firsts = [num(self.rot[0], 'simt')] if self.rot else []
        if self.buses:
            firsts.append(self.buses[0]['t'])
        return min(firsts) if firsts else 0.0

    def met(self, t):
        return met_str(t + self.met0) if self.met0 is not None else 'T+' + hms(t)

    def event(self, t, system, text, key=False, src=''):
        self.events.append(dict(t=t, system=system, text=text, key=key, src=src))

    def anomaly(self, t, system, title, description='', cause='', recovery='', severity='Minor', t1=None, kind='', data=None):
        self.anomalies.append(dict(t=t, t1=t1, system=system, title=title, description=description, cause=cause, recovery=recovery, severity=severity, kind=kind, data=data, causes=[]))

    def verdict(self, what, value, real, unit, source, fmt='%.2f', tolerance=0.5):
        if real <= 0:
            return
        ratio = value / real
        cls, text = 'ok', 'Consistent with reference'
        if ratio < 1.0 - tolerance:
            cls, text = 'low', 'Below reference (x%.2f)' % ratio
        elif ratio > 1.0 + tolerance:
            cls, text = 'high', 'Above reference (x%.2f)' % ratio
        self.compare.append((what, (fmt + ' %s') % (value, unit), (fmt + ' %s') % (real, unit), cls, text, source))

    def nav_between(self, t0, t1):
        return [d for d in self.nav if t0 <= d['t'] <= t1]

    def ascent_window(self):
        if self.ascent:
            return self.ascent['t0'] - 10.0, self.ascent['t1'] + 30.0
        return None

    def entry_window(self):
        if self.entry_t is None or not self.nav:
            return None
        return self.entry_t, self.nav[-1]['t']

    def state_at(self, t):
        cur = {}
        for s in self.states:
            if num(s, 'simt') <= t:
                cur = s
            else:
                break
        return cur

    # ---- time acceleration
    def analyse_time_acceleration(self):
        self.accs = collections.Counter()
        for a, b in zip(self.rot, self.rot[1:]):
            dt = num(b, 'simt') - num(a, 'simt')
            if 0.0 < dt < 120.0:
                self.accs[num(a, 'acc', 1.0)] += dt

    # ---- mass, OMS, ascent
    def analyse_mass(self):
        pts = [(num(d, 'simt'), num(d, 'mass')) for d in self.rot]
        self.mass_pts = pts
        # NAV major-mode transitions define the observed ascent interval. Mass
        # alone may split it at staging, missing samples or the last ET dump.
        launch = cutoff = None
        for line in self.nav_lines:
            if not line.startswith('MM '):
                continue
            mode = kv(line)
            if num(mode, 'from') == 101 and num(mode, 'to') == 102:
                launch = num(mode, 'simt')
            elif launch is not None and num(mode, 'from') == 103 and num(mode, 'to') == 104:
                cutoff = num(mode, 'simt')
                break
        mid_ascent = self.entry is not None and num(self.entry, 'mm') in (102, 103) and self.entry.get('met_t', 0) > 0
        if launch is None and mid_ascent and pts:
            launch = pts[0][0]
            cutoff = next((num(d, 'simt') for d in (kv(line) for line in self.nav_lines if line.startswith('MM '))
                           if num(d, 'from') == 103 and num(d, 'to') == 104), None)
        nav_ascent = launch is not None and cutoff is not None and cutoff > launch and pts and pts[0][0] <= launch <= cutoff <= pts[-1][0]
        self.segments = []
        cur = None
        for (t0, m0), (t1, m1) in zip(pts, pts[1:]):
            dt = t1 - t0
            if dt <= 0.0:
                continue
            if nav_ascent and t0 < cutoff and t1 > launch:
                cur = None
                continue
            if (m0 - m1) / dt >= SEGMENT_MIN_FLOW_KG_S:
                if cur and t0 - cur['t1'] < 1.5 * dt + 1.0:
                    cur['t1'], cur['m1'] = t1, m1
                else:
                    cur = dict(t0=t0, t1=t1, m0=m0, m1=m1)
                    self.segments.append(cur)
        self.burns, self.ascent, self.drains = [], None, []
        for sg in self.segments:
            dm, dur = sg['m0'] - sg['m1'], sg['t1'] - sg['t0']
            if dm < SEGMENT_MIN_KG:
                continue
            sg.update(dm=dm, dur=dur, flow=dm / dur, dv=OMS_ISP_S * G0 * math.log(sg['m0'] / sg['m1']), ctrl=self.state_at(0.5 * (sg['t0'] + sg['t1'])).get('control', '?'))
            if sg['flow'] >= ASCENT_MIN_FLOW_KG_S and dur >= ASCENT_MIN_DURATION_S:
                sg['kind'] = 'ascent'
                if self.ascent is None or sg['dur'] > self.ascent['dur']:
                    self.ascent = sg
            elif sg['flow'] >= ASCENT_MIN_FLOW_KG_S:
                sg['kind'] = 'step'
            elif sg['flow'] >= OMS_DETECT_MIN_FLOW_KG_S and dur >= OMS_DETECT_MIN_S:
                sg['kind'] = 'oms'
                self.burns.append(sg)
            else:
                sg['kind'] = 'drain'
                self.drains.append(sg)
        if nav_ascent:
            m0 = next(m for t, m in reversed(pts) if t <= launch)
            m1 = next(m for t, m in pts if t >= cutoff)
            dur = cutoff - launch
            self.ascent = dict(t0=launch, t1=cutoff, m0=m0, m1=m1, dm=m0 - m1, dur=dur,
                               flow=(m0 - m1) / dur, dv=0.0, ctrl='?', kind='ascent', source='nav', partial=mid_ascent)
            self.segments = [sg for sg in self.segments if sg['t1'] <= launch - ASCENT_STEP_MARGIN_S or sg['t0'] >= cutoff]
            self.segments.append(self.ascent)
            self.segments.sort(key=lambda sg: sg['t0'])
        self.starts_on_pad = bool(pts) and pts[0][1] > ON_PAD_MASS_KG and not mid_ascent
        # a payload let go or taken in is an instant step of the mass (not in the ascent: the separations are there)
        self.payload_steps = []
        for (t0, m0), (t1, m1) in zip(pts, pts[1:]):
            dm = m0 - m1
            if abs(dm) >= PAYLOAD_STEP_MIN_KG and (t1 - t0) <= PAYLOAD_STEP_MAX_S and not (self.ascent and self.ascent['t0'] - ASCENT_STEP_MARGIN_S <= t1 <= self.ascent['t1'] + ASCENT_STEP_MARGIN_S):
                self.payload_steps.append(dict(t=t1, dm=dm, after=m1))
        # the segments of the mass that are such a step are not burns
        self.segments = [sg for sg in self.segments if sg.get('kind') != 'step']
        for st in self.payload_steps:
            self.event(st['t'], 'PAYLOAD', 'Payload %s: %.0f kg (%.0f lb), the mass of the vehicle is %.0f kg' % ('let go' if st['dm'] > 0 else 'taken in', abs(st['dm']), abs(st['dm']) * KG2LB, st['after']), key=True, src='mass')

    def analyse_oms(self):
        """Use detected ignition/cutoff and actual thrust in preference to mass-rate inference.

        The minute RCS log contains separate OMS tank quantities and the RCS
        interconnect counters. A mass change alone cannot identify OMS use.
        """
        samples = [d for d in (kv(ln) for ln in self.rcs_lines if ln.startswith('RCS '))
                   if all(k in d for k in ('loms', 'roms'))]
        def surviving_boundaries(kind):
            starts = []
            for d in self.loads_by_kind.get(kind, []):
                t = d['met_t']
                while starts and starts[-1] >= t:
                    starts.pop()  # a rollback abandons later parts
                starts.append(t)
            return starts[1:]
        load_times = surviving_boundaries('rcs')
        oms_loads = surviving_boundaries('oms')

        def cross_load(a, b, times):
            return any(a < t <= b for t in times)

        def tank_loss(a, b):
            if not a or not b or num(b, 'simt') <= num(a, 'simt') or cross_load(num(a, 'simt'), num(b, 'simt'), load_times):
                return None
            try:
                tanks = [float(row[k]) for row in (a, b) for k in ('loms', 'roms')]
                if not all(math.isfinite(x) and x >= 0.0 for x in tanks):
                    return None
                loss = sum(tanks[:2]) - sum(tanks[2:])
                if not all(k in row for row in (a, b) for k in ('omsrcs_l', 'omsrcs_r')):
                    return loss if -0.3 <= loss <= 0.3 else None
                counters = [float(row[k]) for row in (a, b) for k in ('omsrcs_l', 'omsrcs_r')]
                if not all(math.isfinite(x) and x >= 0.0 for x in counters) or any(y < x for x,y in zip(counters[:2], counters[2:])):
                    return None
                loss -= sum(counters[2:]) - sum(counters[:2])
                return loss if loss >= -0.3 else None
            except (TypeError, ValueError, KeyError):
                return None

        def tank_window(t0, t1):
            a = next((d for d in reversed(samples) if num(d, 'simt') <= t0), None)
            b = next((d for d in samples if num(d, 'simt') >= t1), None)
            if a and b and t0 - num(a, 'simt') <= 120.0 and num(b, 'simt') - t1 <= 120.0:
                return a, b, tank_loss(a, b)
            return a, b, None

        burns, coverage = [], []
        active, prev, cutoff_tail = None, None, None
        def close(t, partial=False):
            nonlocal active
            if active and t > active['t0']:
                active.update(t1=t, partial=partial or active.get('partial', False))
                burns.append(active)
            active = None

        # A command is not thrust. Only detection or a positive measured level
        # starts a burn; a real cutoff or the first following zero level ends it.
        for ln in self.oms_lines:
            if not (ln.startswith('OMS ') or ln.startswith('EVENT simt=')):
                continue
            d = kv(ln)
            if 'simt' not in d:
                continue
            t = num(d, 'simt')
            if prev is not None and cross_load(prev, t, oms_loads):
                close(prev, partial=True)
                cutoff_tail = None
            prev = t
            if ln.startswith('OMS ') and all(k in d for k in ('thr_l', 'thr_r')):
                levels = max(0.0, num(d, 'thr_l')) + max(0.0, num(d, 'thr_r'))
                if coverage and t - coverage[-1][1] <= 5.0 and not cross_load(coverage[-1][1], t, oms_loads):
                    coverage[-1][1] = t
                else:
                    coverage.append([t, t])
                if levels > 0.001:
                    if cutoff_tail is not None and t - cutoff_tail <= 5.0:
                        continue  # sampled tail following cutoff belongs to the same burn
                    cutoff_tail = None
                    if active is None:
                        active = dict(t0=t, levels=[], partial=True, source='oms_thrust')
                    active['levels'].append(levels)
                else:
                    cutoff_tail = None
                    if active:
                        close(t)
            elif d.get('op') == 'IGNITION_DETECTED':
                cutoff_tail = None
                if active is None:
                    active = dict(t0=t, levels=[num(d, 'thr_l') + num(d, 'thr_r')], source='oms_event')
                elif active.get('source') == 'oms_thrust':
                    active.update(t0=t, partial=False, source='oms_event')
            elif d.get('op') == 'CUTOFF':
                close(t)
                cutoff_tail = t
        if active and prev is not None:
            close(prev, partial=True)

        def overlaps(t0, t1, burn):
            return min(t1, burn['t1']) > max(t0, burn['t0'])

        def covered(t0, t1):
            return any(a <= t0 and b >= t1 for a, b in coverage)

        # Exact times have priority. A tank difference bracketing one burn
        # measures its propellant; otherwise estimate from the observed engine
        # levels, explicitly identifying the estimate (including partial logs).
        for b in burns:
            t0, t1 = b['t0'], b['t1']
            dur = t1 - t0
            levels = b.pop('levels')
            engines = sum(levels) / len(levels) if levels else 0.0
            a, z, loss = tank_window(t0, t1)
            exact = loss is not None and loss > 0.0 and not b['partial'] and not any(
                other is not b and overlaps(num(a, 'simt'), num(z, 'simt'), other) for other in burns)
            dm = loss if exact else engines * OMS_FLOW_KG_S * dur
            m0 = next((m for t, m in reversed(self.mass_pts) if t <= t0), 0.0)
            known = m0 > dm > 0.0
            b.update(kind='oms', dur=dur, dm=dm, m0=m0, m1=m0-dm, flow=dm/dur,
                     dv=OMS_ISP_S * G0 * math.log(m0/(m0-dm)) if known else 0.0, dv_known=known,
                     fuel_source='OMS tanks' if exact else 'engine-level estimate',
                     ctrl=self.state_at(t0 + dur/2).get('control', '?'))
        # Suppress mass-based candidates where the OMS log or sampled tanks
        # contradict them. Leave a clearly labelled legacy estimate if the
        # relevant interval has no authoritative source. Keep unidentified
        # vehicle mass loss visible instead of attributing it to RCS or OMS.
        retained = []
        measured = tuple(burns)
        mass_times = [t for t, _ in self.mass_pts]
        def mass_at(t):
            i = bisect.bisect_left(mass_times, t)
            if i == 0:
                return self.mass_pts[0][1]
            if i == len(mass_times):
                return self.mass_pts[-1][1]
            t0, m0 = self.mass_pts[i-1]
            t1, m1 = self.mass_pts[i]
            return m1 if t1 <= t0 else m0 + (m1-m0)*(t-t0)/(t1-t0)

        def retain_mass_interval(t0, t1):
            if t1 <= t0:
                return
            m0, m1 = mass_at(t0), mass_at(t1)
            dm, dur = m0-m1, t1-t0
            if dm >= SEGMENT_MIN_KG:
                retained.append(dict(t0=t0, t1=t1, m0=m0, m1=m1, dm=dm, dur=dur, flow=dm/dur,
                                     dv=0.0, ctrl=self.state_at((t0+t1)/2).get('control', '?'), kind='unclassified'))

        for sg in self.segments:
            if sg.get('kind') == 'ascent':
                retained.append(sg)
                continue
            t0, t1 = sg['t0'], sg['t1']
            intersect = [b for b in measured if overlaps(t0, t1, b)]
            if intersect:
                cursor = t0
                for b in sorted(intersect, key=lambda x: x['t0']):
                    retain_mass_interval(cursor, min(t1, b['t0']))
                    cursor = max(cursor, b['t1'])
                retain_mass_interval(cursor, t1)
                continue
            if sg.get('kind') == 'oms':
                _, _, loss = tank_window(t0, t1)
                if covered(t0, t1) or (loss is not None and loss < SEGMENT_MIN_KG):
                    sg['kind'] = 'unclassified'
                else:
                    sg['source'] = 'mass_estimate'
                    sg['fuel_source'] = 'vehicle mass estimate'
                    burns.append(sg)
                    continue
            retained.append(sg)
        self.burns = sorted(burns, key=lambda b: b['t0'])
        self.segments = sorted(retained + self.burns, key=lambda b: b['t0'])
        # Genuine unexplained OMS tank depletion while telemetry confirms no
        # engine firing. Do not treat interconnect use or a scenario load as a leak.
        for a, b in zip(samples, samples[1:]):
            t0, t1 = num(a, 'simt'), num(b, 'simt')
            if not covered(t0, t1) or any(overlaps(t0, t1, burn) for burn in self.burns):
                continue
            if not all(k in row for row in (a, b) for k in ('omsrcs_l', 'omsrcs_r')):
                continue
            loss = tank_loss(a, b)
            if loss is not None and loss >= SEGMENT_MIN_KG:
                self.anomaly(t0, 'OMS', 'OMS tank depletion without engine thrust',
                             'OMS tanks lost %.1f kg between samples after accounting for RCS interconnect; no OMS thrust was recorded.' % loss,
                             'Investigate the propellant system and telemetry.', severity='Moderate', t1=t1)

    # ---- the flights in the air (ascent and entry)
    def analyse_atmosphere(self):
        self.air = []
        for d in self.surf:
            t = num(d, 'simt')
            if self.air and t - self.air[-1]['t1'] <= ATMOSPHERE_GAP_S:
                seg = self.air[-1]
                seg['t1'] = t
                seg['n'] += 1
            else:
                self.air.append(dict(t0=t, t1=t, n=1, lines=[]))
            self.air[-1]['lines'].append(d)
        for seg in self.air:
            ls = seg['lines']
            seg['qmax'] = max(num(d, 'q') for d in ls)
            seg['psi_min'] = min((min(nums(d, 'psi')) for d in ls if num(d, 'q') > 100.0), default=0.0)
            lim = [num(d, 'limited') for d in ls]
            seg['limited_mean'] = sum(lim) / len(lim)
            seg['limited_max'] = max(lim)
            seg['speed_max'] = max(num(d, 'speed') for d in ls)
            seg['is_ascent'] = bool(self.ascent) and seg['t0'] < self.ascent['t1'] + 60.0 and seg['t1'] > self.ascent['t0'] - 60.0

    # ---- phases
    def analyse_phases(self):
        begin, end = self.t_begin(), self.t_end
        marks = []  # (t0, name)
        if self.ascent:
            if self.starts_on_pad and self.ascent['t0'] - begin > 5.0:
                marks.append((begin, 'Pre-launch'))
            marks.append((self.ascent['t0'], 'Ascent'))
            marks.append((self.ascent['t1'], 'On-orbit'))
        else:
            marks.append((begin, 'On-orbit' if not self.air else 'Flight'))
        if self.entry_t is not None:
            marks.append((self.entry_t, 'Entry'))
        else:
            for seg in self.air:
                if not seg['is_ascent'] and seg['t0'] > begin and (not self.ascent or seg['t0'] > self.ascent['t1']):
                    marks.append((seg['t0'], 'Entry'))
        marks.sort()
        self.phases = [(t0, marks[i + 1][0] if i + 1 < len(marks) else end, name) for i, (t0, name) in enumerate(marks)]

    def phase_at(self, t):
        name = '-'
        for t0, t1, n in self.phases:
            if t >= t0:
                name = n
        return name

    # ---- the playthrough: the loads of the scenario and the rollbacks
    def analyse_playthrough(self):
        # a run that does not begin on the pad has no record of what was before
        self.partial_start = bool(self.mass_pts) and not self.starts_on_pad
        self.session_rows = []
        for i, d in enumerate(self.sessions):
            end = d['end_t'] if 'end_t' in d else d.get('last_t', d['met_t'])
            rolled = next((rb for rb in self.rollbacks if abs(rb['to_t'] - d['met_t']) <= ROLLBACK_TOLERANCE_S), None)
            if i == 0:
                kind = 'New run' if d.get('new') == '1' else 'Continued'
            else:
                kind = 'Rollback' if rolled else 'Continued'
            self.session_rows.append(dict(n=i + 1, real=d.get('real', ''), met=d['met_t'], end=end, stage=d.get('stage', ''), mm=d.get('mm', ''), kind=kind, ended_cleanly='end_t' in d))
            if i > 0 and not rolled:
                self.event(d['met_t'], 'LOAD', 'Game loaded: the run continues from MET %s (session %d)' % (met_str(d['met_t']), i + 1), key=True)
        last = self.session_rows[-1] if self.session_rows else None
        if last is not None and not last['ended_cleanly'] and self.has_loads:
            self.anomaly(last['end'], 'SIM', 'The record ends without a clean close', 'Session %d has no END line: the last line of the log is at MET %s.' % (last['n'], met_str(last['end'])), severity='Minor', kind='no_end')
        for rb in self.rollbacks:
            self.event(rb['to_t'], 'LOAD', 'Rollback: a saved state was restored at MET %s; the flight had reached MET %s (%s replayed)' % (
                met_str(rb['to_t']), met_str(rb['from_t']), hms(rb['from_t'] - rb['to_t'])), key=True)

    # ---- DAP and RCS
    def analyse_dap(self):
        prev = None
        for s in self.states:
            key = tuple(s.get(k) for k in ('dap', 'ctrl', 'control', 'mnvr', 'tgt', 'payload'))
            if key != prev:
                self.event(num(s, 'simt'), 'DAP', 'DAP %s, control mode %s, %s, maneuver %s, target %s%s' % (
                    s.get('dap'), s.get('ctrl'), s.get('control'), s.get('mnvr'), s.get('tgt'),
                    (', payload ' + s['payload']) if s.get('payload', 'none') not in ('none', '') else ''), key=False)
                s['_changed'] = True
            prev = key
        self.modes = collections.OrderedDict()
        self.other_mode = dict(time=0.0, kg=0.0)
        self.tot = dict(np=0.0, nv=0.0, onp=0.0, onv=0.0)
        self.max_rate = self.max_err = 0.0
        self.rcs_used_kg = 0.0
        self.rcs_first = self.rcs_last = 0.0
        if self.rcs_sampled:
            self.key_figures.append(('RCS tank depletion (sampled)', '%.0f lb' % (self.rcs_sampled['kg'] * KG2LB)))
            self.key_figures.append(('RCS firings (sampled P / V)', '%d / %d' % (self.rcs_sampled['np'], self.rcs_sampled['nv'])))
        if not self.datas:
            return
        si, last = 0, None
        modes = collections.OrderedDict()
        for d in self.datas:
            t = num(d, 'simt')
            while si + 1 < len(self.states) and num(self.states[si + 1], 'simt') <= t:
                si += 1
            s = self.states[si] if self.states else {}
            if last is None:
                last = d
                continue
            dt = num(d, 'dt')
            if dt <= 0.0 or dt > 600.0:
                last = d
                continue
            label = '%s / %s / %s' % (s.get('dap', '?'), s.get('ctrl', '?'), s.get('control', '?'))
            m = modes.setdefault(label, dict(time=0.0, kg=0.0, np=0.0, nv=0.0, onp=0.0, onv=0.0, hold_t=0.0, hold_kg=0.0, vern=s.get('dap') == 'VERN', ctrl=s.get('ctrl')))
            kg = max(0.0, num(d, 'dfuel'))
            m['time'] += dt
            m['kg'] += kg
            for src, dst in (('n_p', 'np'), ('n_v', 'nv'), ('on_p', 'onp'), ('on_v', 'onv')):
                delta = max(0.0, num(d, src) - num(last, src))
                m[dst] += delta
                self.tot[dst] += delta
            rates = [abs(r) for r in nums(d, 'rate')] + [abs(r) for r in nums(last, 'rate')]
            errs = [abs(e) for e in nums(d, 'err')] + [abs(e) for e in nums(last, 'err')]
            self.max_rate = max(self.max_rate, max(rates))
            self.max_err = max(self.max_err, max(errs))
            if max(errs) < HOLD_ERR_DEG and max(rates) < HOLD_RATE_DEG_S:
                m['hold_t'] += dt
                m['hold_kg'] += kg
            last = d
        for label, m in modes.items():
            if m['time'] < MIN_TABLE_SECONDS:
                self.other_mode['time'] += m['time']
                self.other_mode['kg'] += m['kg']
            else:
                self.modes[label] = m
        self.rcs_first, self.rcs_last = num(self.datas[0], 'rcs'), num(self.datas[-1], 'rcs')
        self.rcs_used_kg = self.rcs_first - self.rcs_last
        if not self.rcs_sampled:
            self.key_figures.append(('RCS propellant used (DAP interval)', '%.0f lb' % (self.rcs_used_kg * KG2LB)))
            self.key_figures.append(('RCS firings (DAP interval P / V)', '%d / %d' % (self.tot['np'], self.tot['nv'])))
        for label, m in self.modes.items():
            if m['vern'] and m['hold_t'] >= HOLD_MIN_S and m['ctrl'] in ('LVLH', 'INRTL', 'AUTO'):
                real, unit, what, src = COMPARE[{'LVLH': 'vern_lvlh', 'INRTL': 'vern_inrtl'}.get(m['ctrl'], 'vern_inrtl_worst')]
                self.verdict(what + ' (' + label + ', hold intervals only)', (m['hold_kg'] * KG2LB) / (m['hold_t'] / 3600.0), real, unit, src, tolerance=0.25)
        if self.tot['nv'] >= 100:
            real, unit, what, src = COMPARE['sts116_vern_firing']
            self.verdict(what, self.tot['onv'] / self.tot['nv'], real, unit, src, fmt='%.3f', tolerance=1.0)
        if self.tot['np'] >= 100:
            real, unit, what, src = COMPARE['sts116_pri_firing']
            self.verdict(what, self.tot['onp'] / self.tot['np'], real, unit, src, fmt='%.3f', tolerance=1.0)
        if self.max_rate > RATE_ANOMALY_DEG_S:
            d = max(self.datas, key=lambda d: max(abs(r) for r in nums(d, 'rate')))
            self.anomaly(num(d, 'simt'), 'GNC', 'Excessive vehicle rotation rate',
                         'Rotation rate reached %.2f deg/s (more than %.1f deg/s) in the DAP log.' % (max(abs(r) for r in nums(d, 'rate')), RATE_ANOMALY_DEG_S),
                         'See the TRACE lines of the DAP log around this time.', severity='Major', kind='rate')

    # ---- electrical power
    def analyse_eps(self):
        self.kwh_gen = self.kwh_load = 0.0
        self.low_bus = None
        self.fc_rows = []
        self.o2_total = self.h2_total = 0.0
        self.crew_actions = []  # (t, text)
        alarm_spans, drops = [], collections.Counter()
        if not self.buses:
            return
        for b0, b1 in zip(self.buses, self.buses[1:]):
            dt = b1['t'] - b0['t']
            if 0.0 < dt < 120.0:
                self.kwh_gen += 0.5 * (b0['gen'] + b1['gen']) * dt / 3600.0
                self.kwh_load += 0.5 * (b0['load'] + b1['load']) * dt / 3600.0
        for b in self.buses:
            for name, v in zip(('MNA', 'MNB', 'MNC'), b['mn']):
                if v > BUS_POWERED_V and (self.low_bus is None or v < self.low_bus[0]):
                    self.low_bus = (v, name, b['t'])
        span = self.buses[-1]['t'] - self.buses[0]['t']
        self.eps_span = span
        self.key_figures.append(('Electrical energy generated', '%.1f kWh' % self.kwh_gen))
        for cell in sorted(self.fcs):
            ls = self.fcs[cell]
            first, last = ls[0], ls[-1]
            tmax = max(num(d, 'T') for d in ls)
            o2, h2 = num(last, 'O2') - num(first, 'O2'), num(last, 'H2') - num(first, 'H2')
            self.o2_total += o2
            self.h2_total += h2
            above = lambda kw: FC_SAMPLE_S * sum(1 for d in ls if num(d, 'P') > kw)
            self.fc_rows.append(dict(cell=cell, on=FC_SAMPLE_S * sum(1 for d in ls if d.get('on') == '1'), imax=max(num(d, 'I') for d in ls), pmax=max(num(d, 'P') for d in ls), t7=above(FC_POWER_NO_LIMIT_KW),
                                     t10=above(FC_POWER_1H_KW), t12=above(FC_POWER_15MIN_KW), tmax=tmax, cable=max(num(d, 'cable') for d in ls), o2=o2, h2=h2, wear=num(last, 'wear'), fault=last.get('fault', '0/0')))
            if tmax >= FC_DESIGN_LIMIT_F - FC_DESIGN_MARGIN_F:
                tt = max(ls, key=lambda d: num(d, 'T'))
                self.anomaly(num(tt, 't'), 'EPS', 'Fuel cell %d stack overheating' % cell,
                             'Stack temperature reached %.0f F; the design temperature of the cell is %.0f F (the coolant loop holds %.0f F at 7 kW).' % (tmax, FC_DESIGN_LIMIT_F, FC_COOLANT_LIMIT_F), 'Power over the limit of the cell for a long time.', severity='Major', kind='fc_hot', data=cell)
        if self.kwh_gen > 1.0:
            real, unit, what, src = COMPARE['fc_o2']
            self.verdict(what, self.o2_total / self.kwh_gen, real, unit, src, fmt='%.3f', tolerance=0.25)
            real, unit, what, src = COMPARE['fc_h2']
            self.verdict(what, self.h2_total / self.kwh_gen, real, unit, src, fmt='%.4f', tolerance=0.25)
            self.key_figures.append(('Fuel cell reactants (O2 / H2)', '%.1f / %.1f lb' % (self.o2_total, self.h2_total)))
        if self.low_bus and self.low_bus[0] < MAIN_BUS_MIN_V:
            self.anomaly(self.low_bus[2], 'EPS', 'Main bus voltage low', 'Voltage of %s fell to %.2f V.' % (self.low_bus[1], self.low_bus[0]), 'Overload of the fuel cells (power over their limits).', severity='Moderate', kind='undervolt')
        on_times = {}
        for t, text in self.evt_raw:
            if text.startswith('DROPOUT'):
                drops[round(t, 1)] += 1
                continue
            if text.startswith('RESTART') or text.startswith('CONNECTION'):
                continue
            if text.startswith('SWITCH'):
                self.crew_actions.append((t, text))
                self.event(t, 'EPS', text, key=False)
                continue
            m = re.match(r'(.*) (ON|OFF)(?: \(.*\))?$', text)
            if m and any(w in m.group(1) for w in ('C/W', 'ALERT', 'UNDERVOLT', 'OVERLOAD')):
                name = m.group(1)
                if m.group(2) == 'ON':
                    on_times[name] = (t, text)
                elif name in on_times:
                    t0, text0 = on_times.pop(name)
                    alarm_spans.append((name, t0, t, text0))
                self.event(t, 'EPS', text, key=False)
            else:
                # the messages of a mistake of the crew at a switch (held too short, refused) are not events of the flight
                key = any(w in text for w in ('START', 'STOP', 'LOST', 'FAIL', 'TRIP', 'SMOKE', 'FIRE', 'CABLE', 'BURN', 'FAULT', 'POWERDOWN')) and not any(w in text for w in ('held', 'refused', 'already runs', 'not running'))
                self.event(t, 'EPS', text, key=key)
                if any(w in text for w in ('FAIL', 'LOST', 'TRIP', 'SMOKE', 'FIRE', 'CABLE', 'BURN', 'FAULT')):
                    self.anomaly(t, 'EPS', text.split(':')[0], text, severity='Major', kind='eps_event')
        for name, (t0, text0) in on_times.items():
            alarm_spans.append((name, t0, None, text0))
        # annunciations that begin together are one anomaly (the C/W alarm and the SM ALERT of one undervoltage)
        alarm_spans.sort(key=lambda a: a[1])
        clusters = []
        for a in alarm_spans:
            if clusters and a[1] - clusters[-1][0][1] <= ALARM_CLUSTER_S:
                clusters[-1].append(a)
            else:
                clusters.append([a])
        used_drops = set()
        for cl in clusters:
            t0 = cl[0][1]
            t1 = None if any(a[2] is None for a in cl) else max(a[2] for a in cl)
            n_drop = sum(n for tt, n in drops.items() if abs(tt - t0) <= ALARM_CLUSTER_S + 0.5)
            used_drops |= {tt for tt in drops if abs(tt - t0) <= ALARM_CLUSTER_S + 0.5}
            counts = collections.OrderedDict()
            for a in cl:
                counts[a[0]] = counts.get(a[0], 0) + 1
            names = ', '.join(n if c == 1 else '%s (%d times)' % (n, c) for n, c in counts.items())  # an alarm that chatters is named once, with its count
            desc = 'Annunciated: %s.' % names
            if n_drop:
                desc += ' %d loads dropped out for low voltage and restarted when the voltage returned.' % n_drop
            if t1 is None:
                desc += ' Still active at the end of the log.'
            self.anomaly(t0, 'EPS', 'Main bus undervoltage' if any('UNDERVOLT' in a[0] for a in cl) else cl[0][0], desc,
                         severity='Moderate' if n_drop else 'Minor', t1=t1, kind='undervolt')
        for tt, n in sorted(drops.items()):
            if tt not in used_drops:
                self.anomaly(tt, 'EPS', 'Loads dropped out', '%d loads dropped out for low voltage.' % n, severity='Moderate', kind='undervolt')

    # ---- APUs and hydraulics
    def analyse_hydraulics(self):
        self.apu_rows = []
        for i in sorted(self.apus):
            ls = self.apus[i]
            run = 0.0
            for a, b in zip(ls, ls[1:]):
                if a.get('state') not in ('OFF', None):
                    run += max(0.0, num(b, 'simt') - num(a, 'simt'))
            mx = lambda k: max((num(d, k) for d in ls), default=0.0)
            failed = any(d.get('failed') == '1' for d in ls)
            self.apu_rows.append(dict(id=i, run=run, fuel0=num(ls[0], 'fuel_lb'), fuel1=num(ls[-1], 'fuel_lb'), inj=mx('inj_F'), pump=mx('pump_F'), psi=mx('hyd_psi'), failed=failed, leak=mx('leak')))
            for d in ls:
                if d.get('failed') == '1':
                    self.anomaly(num(d, 'simt'), 'APU', 'APU %d failure' % i, 'APU %d failed (state %s).' % (i, d.get('state')), severity='Major', kind='apu_fail', data=i)
                    break
            for d in ls:
                if num(d, 'leak') > 0:
                    self.anomaly(num(d, 'simt'), 'APU', 'APU %d hydrazine leak' % i, 'Leak flag %s.' % d.get('leak'), severity='Major', kind='apu_leak', data=i)
                    break
            prev = None
            for d in ls:
                if d.get('state') != prev:
                    self.event(num(d, 'simt'), 'APU', 'APU %d: %s (speed %.0f%%, fuel %.1f lb)' % (i, d.get('state'), num(d, 'speed'), num(d, 'fuel_lb')), key=d.get('state') in ('START', 'ON', 'SHUTDOWN'))
                prev = d.get('state')
        if self.apu_rows:
            self.key_figures.append(('APU hydrazine used (all)', '%.0f lb' % sum(r['fuel0'] - r['fuel1'] for r in self.apu_rows)))

    def analyse_brakes(self):
        self.touchdown = None
        if self.td is not None:
            if self.td['reason']:
                self.event(self.td['t'], 'LANDING', 'Ground contact outside landing criteria: ' + self.td['reason'].replace('_', ' '), key=True)
                return
            self.touchdown = self.td['t']
            self.event(self.touchdown, 'LANDING', 'Touchdown (weight on wheels NLG/LMG/RMG = %s)' % self.td['wow'], key=True)
            if self.stop is not None:
                self.event(self.stop['t'], 'LANDING', 'Wheel stop: rollout of %s' % self.rollout_text(), key=True)
            return
        for d in self.brakes:
            if d.get('wow', '000') != '000':
                self.touchdown = num(d, 'simt')
                self.event(self.touchdown, 'LANDING', 'Weight on wheels (NLG/LMG/RMG = %s)' % d['wow'], key=True)
                break

    def rollout_text(self):
        if self.td is None or self.stop is None:
            return 'unknown length'
        if self.td.get('x_ft') is not None and self.stop.get('x_ft') is not None:
            along = abs(self.stop['x_ft'] - self.td['x_ft'])
            return '%.0f m (%.0f ft) along the runway in %s' % (along / FT_PER_M, along, hms(self.stop['t'] - self.td['t']))
        return '%.0f m (%.0f ft) in %s' % (distance_m(self.td['lat'], self.td['lon'], self.stop['lat'], self.stop['lon']),
                                           distance_m(self.td['lat'], self.td['lon'], self.stop['lat'], self.stop['lon']) * FT_PER_M, hms(self.stop['t'] - self.td['t']))

    # ---- the log of the flight: NAV, GUID, ASC, ASC_TRUTH, ASC_EVENT, MM, MSG, CW, BEV, TOUCHDOWN, GROUND_CONTACT, STOP
    def analyse_flight_data(self):
        self.nav, self.guid, self.mms, self.msgs, self.alarms = [], [], [], [], []
        self.payload_ops, self.arm, self.dock_ops = [], [], []
        self.authority = []
        self.asc_guidance, self.asc_truth, self.asc_events = [], [], []
        self.td = self.stop = None
        rollout_failed = False
        self.entry_t = None
        for ln in self.nav_lines:
            tag = ln.split(' ', 1)[0]
            if tag == 'MSG':
                m = re.match(r'MSG simt=(\S+) met=\S+ class=(\d+) text="(.*)"\s*$', ln)
                if m:
                    self.msgs.append(dict(t=float(m.group(1)), cls=int(m.group(2)), text=' '.join(m.group(3).split())))
                continue
            d = kv(ln)
            t = num(d, 'simt')
            if tag == 'NAV':
                d['t'] = t
                self.nav.append(d)
            elif tag == 'GUID':
                d['t'] = t
                self.guid.append(d)
            elif tag in ('ASC', 'ASC_TRUTH', 'ASC_EVENT'):
                d['t'] = t
                if tag == 'ASC':
                    self.asc_guidance.append(d)
                elif tag == 'ASC_TRUTH':
                    self.asc_truth.append(d)
                else:
                    self.asc_events.append(d)
            elif tag == 'MM':
                self.mms.append(dict(t=t, frm=int(num(d, 'from')), to=int(num(d, 'to')), stage=d.get('stage', '')))
            elif tag == 'CW':
                self.alarms.append(dict(t=t, kind=d.get('kind', '')))
            elif tag == 'BEV' and d.get('kind') == 'AUTH':
                state = dict(t=t, engaged=d.get('eng') == '1', tracking=d.get('trk') == '1',
                             pass_command=d.get('can_p') == '1', bfs_command=d.get('can_b') == '1')
                self.authority.append(state)
            elif tag == 'PAYLOAD':
                self.payload_ops.append(dict(t=t, op=d.get('op', ''), latch=d.get('latch', ''), name=d.get('name', ''), mass=num(d, 'mass')))
            elif tag == 'ARM':
                d['t'] = t
                self.arm.append(d)
            elif tag == 'DOCK':
                self.dock_ops.append(dict(t=t, event=d.get('event', ''), target=d.get('target', '').replace('_', ' ')))
            elif tag in ('TOUCHDOWN', 'GROUND_CONTACT') and self.td is None:
                self.td = dict(t=t, lat=num(d, 'lat'), lon=num(d, 'lon'), heading=num(d, 'heading'), pitch=num(d, 'pitch'), bank=num(d, 'bank'), gs=num(d, 'gs'), tas=num(d, 'tas'),
                               sink=num(d, 'sink'), mass=num(d, 'mass'), wow=d.get('wow', '000'), rwy=d.get('rwy', ''), x_ft=num(d, 'x_ft', None) if 'x_ft' in d else None,
                               y_ft=num(d, 'y_ft', None) if 'y_ft' in d else None, reason=d.get('reason', 'unverified_contact') if tag == 'GROUND_CONTACT' else '')
                strip = self.td['rwy'].replace('_', '').upper()[:5]
                legacy_length, legacy_width = LANDING_STRIPS_FT.get(strip, (0.0, 0.0))
                self.td['runway_length'] = num(d, 'rwy_len_ft', legacy_length)
                self.td['runway_width'] = num(d, 'rwy_width_ft', legacy_width)
                # Legacy logs classified all ground contacts as touchdown. Keep the measurements for the anomaly analysis.
                if not self.td['reason']:
                    td = self.td
                    if td['wow'][1:] == '00':
                        td['reason'] = 'no_main_gear'
                    elif td['sink'] * FT_PER_M > TOUCHDOWN_SINK_LIMIT_FT_S:
                        td['reason'] = 'sink_rate'
                    elif td['gs'] * KT_PER_MS > TOUCHDOWN_GS_LIMIT_KT:
                        td['reason'] = 'ground_speed'
                    elif not all(math.isfinite(td[k]) for k in ('sink', 'gs', 'pitch', 'bank')):
                        td['reason'] = 'unobserved_contact'
                    elif not -3.5 <= td['pitch'] <= TOUCHDOWN_PITCH_LIMIT_DEG:
                        td['reason'] = 'pitch'
                    elif abs(td['bank']) > 5.0:
                        td['reason'] = 'bank'
                    elif not td['rwy'] or not all(td[k] is not None and math.isfinite(td[k]) for k in ('x_ft', 'y_ft')):
                        td['reason'] = 'unverified_runway'
                    elif (td['x_ft'] < 0 or (td['runway_length'] > 0 and td['x_ft'] > td['runway_length'])
                          or abs(td['y_ft']) > (td['runway_width'] * 0.5 if td['runway_width'] > 0 else 1000)):
                        td['reason'] = 'off_selected_runway'
                    elif not all(math.isfinite(td[k]) and td[k] > 0 for k in ('runway_length', 'runway_width')):
                        td['reason'] = 'unverified_runway_width'
            elif tag == 'STOP' and self.td is not None and not self.td['reason'] and self.stop is None and not rollout_failed:
                x, y = num(d, 'x_ft', float('nan')), num(d, 'y_ft', float('nan'))
                same_runway = d.get('rwy', self.td['rwy']).replace('_', '').upper()[:5] == self.td['rwy'].replace('_', '').upper()[:5]
                if same_runway and 0 <= x <= self.td['runway_length'] and abs(y) <= self.td['runway_width'] * 0.5:
                    self.stop = dict(t=t, lat=num(d, 'lat'), lon=num(d, 'lon'), heading=num(d, 'heading'), x_ft=x, y_ft=y)
                else:
                    rollout_failed = True
                    self.event(t, 'LANDING', 'Rollout incomplete: unverified or off-runway wheel stop', key=True)
                    self.anomaly(t, 'LANDING', 'Rollout incomplete', 'Unverified or off-runway wheel stop', severity='Major', kind='rollout_incomplete')
            elif tag == 'ROLLOUT_INCOMPLETE':
                rollout_failed = True
                reason = d.get('reason', 'unverified_contact').replace('_', ' ')
                self.event(t, 'LANDING', 'Rollout incomplete: ' + reason, key=True)
                self.anomaly(t, 'LANDING', 'Rollout incomplete', reason, severity='Major', kind='rollout_incomplete')
        # the entry begins at the first major mode of the deorbit and entry
        for m in self.mms:
            if m['to'] // 100 in ENTRY_MM_STAGES and (self.entry_t is None):
                self.entry_t = m['t']
        for m in self.mms:
            if m['frm'] != 0:
                self.event(m['t'], 'MM', 'Major mode %d to %d (%s)' % (m['frm'], m['to'], m['stage'].replace('-', ' ')), key=True)
            else:
                self.event(m['t'], 'MM', 'Major mode %d (%s) at the beginning of the record' % (m['to'], m['stage'].replace('-', ' ')), key=False)
        for m in self.msgs:
            self.event(m['t'], 'C/W', 'Fault message, class %d: %s' % (m['cls'], m['text']), key=m['cls'] in (2, 3))
        for a in self.alarms:
            self.event(a['t'], 'C/W', {'PRI': 'Master alarm (primary C/W)', 'BU': 'Backup C/W alarm', 'SM': 'SM ALERT tone'}.get(a['kind'], 'Alarm ' + a['kind']), key=True)
        for i, state in enumerate(self.authority):
            prev = self.authority[i - 1] if i else None
            if prev is None:
                self.event(state['t'], 'DPS', 'Initial BFS state: %s, tracking %s' % ('engaged' if state['engaged'] else 'disengaged', 'PASS' if state['tracking'] else 'inactive'))
            else:
                if state['engaged'] != prev['engaged']:
                    self.event(state['t'], 'DPS', 'BFS ' + ('engaged' if state['engaged'] else 'disengaged'), key=True)
                if state['tracking'] != prev['tracking']:
                    self.event(state['t'], 'DPS', 'BFS ' + ('tracking PASS' if state['tracking'] else 'tracking ended'), key=True)
            if prev is None or any(state[k] != prev[k] for k in ('pass_command', 'bfs_command')):
                self.event(state['t'], 'DPS', 'Flight command authority: PASS=%d BFS=%d' % (state['pass_command'], state['bfs_command']), key=True)
        for a in self.asc_events:
            if a.get('kind') == 'SSME_ZERO':
                self.event(a['t'], 'ASCENT', 'All three SSME thrust levels reached zero', key=True)
            elif a.get('kind') == 'MECO_STATE' and a.get('init') != '1':
                self.event(a['t'], 'ASCENT', 'GPC %s MECO command=%s confirmed=%s' % (a.get('gpc', '?'), a.get('cmd', '?'), a.get('confirmed', '?')), key=a.get('can') == '1')
        self.rcs_min = [kv(ln) for ln in self.rcs_lines if ln.startswith('RCS ')]
        self.rcs_sampled = None
        if len(self.rcs_min) >= 2:
            first, last = self.rcs_min[0], self.rcs_min[-1]
            keys = ('frcs', 'lrcs', 'rrcs', 'n_p', 'n_v')
            if all(all(k in row for k in keys) for row in self.rcs_min):
                load_times = [d['met_t'] for d in self.loads_by_kind.get('rcs', [])[1:]]
                def counter(key):
                    return sum(num(b, key) if num(b, key) < num(a, key) or any(num(a, 'simt') < t <= num(b, 'simt') for t in load_times)
                               else num(b, key) - num(a, key) for a, b in zip(self.rcs_min, self.rcs_min[1:]))
                self.rcs_sampled = dict(t0=num(first, 'simt'), t1=num(last, 'simt'),
                                        kg=sum(num(first, k) - num(last, k) for k in keys[:3]),
                                        oms_kg=counter('omsrcs_l') + counter('omsrcs_r') if all('omsrcs_l' in row and 'omsrcs_r' in row for row in self.rcs_min) else None,
                                        np=counter('n_p'), nv=counter('n_v'))

        for op in self.payload_ops:
            op['by_arm'] = 'RMS' in op['latch'].upper() or 'EE' == op['latch'].upper()
            self.event(op['t'], 'PAYLOAD', '%s %s %s (%.0f kg)' % ({'attach': 'Taken in by', 'release': 'Let go by'}.get(op['op'], op['op']), op['latch'].replace('_', ' '), op['name'].replace('_', ' '), op['mass']), key=True, src='latch')
        for op in self.dock_ops:
            text = {'ring-out': 'Docking ring extended', 'ring-in': 'Docking ring retracted', 'capture': 'Capture (soft dock) of %s', 'hard-mate': 'Hard mate with %s: latches and hooks closed',
                    'unlatch': 'Latches or hooks opened while docked to %s', 'undock': 'Undocked from %s'}.get(op['event'], 'Docking port: ' + op['event'])
            self.event(op['t'], 'DOCK', text % op['target'] if '%s' in text else text, key=op['event'] in ('capture', 'hard-mate', 'undock', 'ring-out'), src='dock')
        # the step of the mass that is the same operation is not shown twice
        self.events = [e for e in self.events if not (e.get('src') == 'mass' and any(abs(e['t'] - op['t']) <= PAYLOAD_SAME_S for op in self.payload_ops))]
        # MM104 follows the ET separation and transition; it is not the MECO instant.
        cut = next((m['t'] for m in self.mms if m['frm'] == 103 and m['to'] == 104), None)
        if self.ascent and cut is not None and self.ascent['t0'] < cut < self.ascent['t1']:
            m1 = next((m for t, m in self.mass_pts if t >= cut), self.ascent['m1'])
            dur = cut - self.ascent['t0']
            self.ascent.update(t1=cut, m1=m1, dm=self.ascent['m0'] - m1, dur=dur, flow=(self.ascent['m0'] - m1) / dur)
        self.check_flight_data()

    def ascent_prediction_diagnostics(self):
        """Retrospective prediction errors in native chart units, excluding phase changes and reloads."""
        truth = sorted(self.asc_truth, key=lambda a: a['t'])
        times = [a['t'] for a in truth]
        load_times = [d['met_t'] for d in self.loads_by_kind.get('nav', [])[1:]]
        commands = {}
        for e in self.asc_events:
            if e.get('kind') == 'MECO_STATE' and e.get('init') != '1' and e.get('cmd') == '1':
                commands.setdefault(e.get('gpc'), e['t'])
        actual_cutoff = next((e['t'] for e in self.asc_events if e.get('kind') == 'MECO_STATE' and e.get('init') != '1'
                              and e.get('cmd') == '1' and e.get('can') == '1'), None)
        groups, tgo_errors = {}, collections.defaultdict(list)
        seen = set()
        missing = float('nan')

        for row in self.asc_guidance:
            gpc, mm = row.get('gpc'), row.get('mm')
            cutoff = commands.get(gpc)
            if cutoff is not None and row.get('tgo_valid') == '1' and row['t'] <= cutoff:
                tgo = num(row, 'tgo_s', missing)
                if math.isfinite(tgo) and not any(row['t'] < x <= cutoff for x in load_times):
                    tgo_errors[gpc].append(abs(tgo - (cutoff - row['t'])))
            if mm not in ('102', '103') or row.get('sample_valid') != '1' or row.get('history_ready') != '1':
                continue
            sample_t = row['t'] + num(row, 'sample_met', missing) - num(row, 'clock_met', missing)
            if not math.isfinite(sample_t) or sample_t > row['t'] + 0.1:
                continue
            for prefix in ('pred1', 'pred2'):
                horizon = num(row, prefix + '_horizon_s', 0)
                if horizon not in (20, 30, 60):
                    continue
                key = (gpc, mm, horizon)
                sample_key = key + (round(sample_t, 1),)
                if sample_key in seen:
                    continue
                seen.add(sample_key)
                group = groups.setdefault(key, dict(v=[], h=[], hidden=0, skipped=0))
                group['hidden'] += int(row.get(prefix + '_visible') != '1')
                target = sample_t + horizon
                j = bisect.bisect_left(times, target)
                if (j == len(truth) or (j == 0 and times[0] != target)
                        or any(sample_t < x <= target for x in load_times)
                        or (mm == '103' and actual_cutoff is not None and target > actual_cutoff)):
                    group['skipped'] += 1
                    continue
                before, after = (truth[j], truth[j]) if times[j] == target else (truth[j - 1], truth[j])
                if before.get('mm') != mm or after.get('mm') != mm or after['t'] - before['t'] > 2.0:
                    group['skipped'] += 1
                    continue
                f = (target - before['t']) / (after['t'] - before['t']) if after['t'] > before['t'] else 0.0
                vkey = 'vrel_fps' if mm == '102' else 'vi_fps'
                values = [num(before, vkey, missing), num(after, vkey, missing), num(before, 'alt_ft', missing),
                          num(after, 'alt_ft', missing), num(row, prefix + '_v_fps', missing), num(row, prefix + '_h_ft', missing)]
                if not all(math.isfinite(x) for x in values):
                    group['skipped'] += 1
                    continue
                v0, v1, h0, h1, vp, hp = values
                group['v'].append(abs(vp - (v0 + f * (v1 - v0))))
                group['h'].append(abs(hp - (h0 + f * (h1 - h0))))
        return groups, tgo_errors

    def check_flight_data(self):
        """The anomalies that the flight data show: a load factor over its limit, a hard touchdown."""
        ascent, entry = self.ascent_window(), self.entry_window()
        for name, rows, limit in (('Ascent', self.nav_between(*ascent) if ascent else [], ASCENT_LOAD_LIMIT_G), ('Entry', self.nav_between(*entry) if entry else [], ENTRY_LOAD_LIMIT_G)):
            over = [d for d in rows if num(d, 'load') > limit + 0.05]
            if over:
                self.anomaly(over[0]['t'], 'GNC', '%s load factor above the limit' % name, 'Load factor %.2f g (limit %.1f g) in %d samples.' % (max(num(d, 'load') for d in over), limit, len(over)), severity='Moderate', kind='load_factor')
        td = self.td
        if td is not None:
            if td['reason']:
                self.anomaly(td['t'], 'LANDING', 'Ground contact outside landing criteria', td['reason'].replace('_', ' '), severity='Major', kind='ground_contact')
            if td['sink'] * FT_PER_M > TOUCHDOWN_SINK_LIMIT_FT_S:
                self.anomaly(td['t'], 'LANDING', 'High sink rate at touchdown', 'Sink rate %.1f ft/s (limit %.1f ft/s).' % (td['sink'] * FT_PER_M, TOUCHDOWN_SINK_LIMIT_FT_S), severity='Major', kind='td_sink')
            if td['gs'] * KT_PER_MS > TOUCHDOWN_GS_LIMIT_KT:
                self.anomaly(td['t'], 'LANDING', 'Touchdown groundspeed above the certified limit', 'Groundspeed %.0f kt (limit %.0f kt).' % (td['gs'] * KT_PER_MS, TOUCHDOWN_GS_LIMIT_KT), severity='Major', kind='td_speed')
            if td['pitch'] > TOUCHDOWN_PITCH_LIMIT_DEG:
                self.anomaly(td['t'], 'LANDING', 'Pitch at touchdown above the limit', 'Pitch %.1f deg (limit %.1f deg).' % (td['pitch'], TOUCHDOWN_PITCH_LIMIT_DEG), severity='Moderate', kind='td_pitch')
            if td.get('x_ft') is not None and not TOUCHDOWN_X_RANGE_FT[0] <= td['x_ft'] <= TOUCHDOWN_X_RANGE_FT[1]:
                self.anomaly(td['t'], 'LANDING', 'Touchdown %s' % ('short' if td['x_ft'] < TOUCHDOWN_X_RANGE_FT[0] else 'long'), 'Main gear touchdown %.0f ft down the runway (design range %.0f to %.0f ft, aim point 2500 ft).' % (td['x_ft'], *TOUCHDOWN_X_RANGE_FT), severity='Moderate', kind='td_range')
            if td.get('y_ft') is not None and abs(td['y_ft']) > TOUCHDOWN_Y_LIMIT_FT:
                self.anomaly(td['t'], 'LANDING', 'Touchdown off the centerline', 'Touchdown %.0f ft %s of the centerline (limit %.0f ft [E]).' % (abs(td['y_ft']), 'left' if td['y_ft'] < 0 else 'right', TOUCHDOWN_Y_LIMIT_FT), severity='Moderate', kind='td_lateral')

    # ---- the probable causes: what the logs show around the time of an anomaly
    def eps_around(self, t):
        """The power system near the time t: the nearest sample of the buses, the nearest sample of each fuel cell, the rise of the load within the lookback."""
        if not self.buses:
            return None
        b = min(self.buses, key=lambda b: abs(b['t'] - t))
        cells = {c: min(ls, key=lambda d: abs(num(d, 't') - t)) for c, ls in self.fcs.items() if ls}
        window = [x['load'] for x in self.buses if t - CAUSE_LOOKBACK_S <= x['t'] <= t]
        return dict(bus=b, cells=cells, rise=(b['load'] - min(window)) if window else 0.0)

    def causes_power(self, a):
        t = a['t']
        e = self.eps_around(t)
        out = []
        if e is None:
            return [dict(cause='The log of the power system is missing', evidence='there is no EPS log in this run, so nothing can be said about the buses and the fuel cells', supported=False)]
        running = sorted(c for c, d in e['cells'].items() if d.get('on') == '1')
        per_cell = (e['bus']['load'] / len(running)) if running else None
        over = [c for c in running if num(e['cells'][c], 'P') > FC_POWER_NO_LIMIT_KW]
        out.append(dict(cause='Overload: the running fuel cells carry more than they can',
                        evidence='%d of %d cells ran, the load was %.1f kW (%s), the generation %.1f kW; the limit without a time limit is %.0f kW per cell%s' % (
                            len(running), len(e['cells']), e['bus']['load'], ('%.1f kW per running cell' % per_cell) if per_cell is not None else 'no cell running', e['bus']['gen'], FC_POWER_NO_LIMIT_KW,
                            (', cell %s over it' % ', '.join(str(c) for c in over)) if over else ''),
                        supported=bool(over) or (per_cell is not None and per_cell > FC_POWER_NO_LIMIT_KW)))
        stopped = []
        for c, ls in self.fcs.items():
            early = [d for d in ls if t - CAUSE_LOOKBACK_S <= num(d, 't') <= t]
            if early and early[0].get('on') == '1' and early[-1].get('on') != '1':
                stopped.append(c)
        fc_events = [txt for tt, txt in self.evt_raw if t - CAUSE_LOOKBACK_S <= tt <= t and re.search(r'\bFC\b|FUEL CELL', txt, re.I) and re.search(r'STOP|FAIL|TRIP|LOST|OFF', txt)]
        out.append(dict(cause='A fuel cell was shut down or lost shortly before',
                        evidence=('cell %s went from running to off within %.0f s before' % (', '.join(str(c) for c in stopped), CAUSE_LOOKBACK_S) if stopped else 'every cell that ran at the start of the %.0f s before kept running' % CAUSE_LOOKBACK_S) + ('; events: ' + '; '.join(fc_events[-2:]) if fc_events else ''),
                        supported=bool(stopped or fc_events)))
        out.append(dict(cause='A large load was switched on',
                        evidence='the load rose by %.1f kW within %.0f s before (a rise of %.1f kW or more counts)' % (e['rise'], CAUSE_LOOKBACK_S, LARGE_LOAD_STEP_KW), supported=e['rise'] >= LARGE_LOAD_STEP_KW))
        before = [txt for tt, txt in self.crew_actions if 0.0 <= t - tt <= CAUSE_WINDOW_S]
        out.append(dict(cause='A switch action of the crew', evidence=('; '.join(before[-2:]) if before else 'no crew switch action within %.0f s before' % CAUSE_WINDOW_S), supported=bool(before)))
        return out

    def causes_fc_hot(self, a):
        out = []
        for r in self.fc_rows:
            if r['cell'] == a['data']:
                out.append(dict(cause='Power over the limit of the cell for a long time (cell %d)' % r['cell'],
                                evidence='peak %.1f kW; %.0f min above %.0f kW, %.0f min above %.0f kW, %.0f min above %.0f kW; the stack reached %.0f F against the design temperature of %.0f F' % (
                                    r['pmax'], r['t7'] / 60.0, FC_POWER_NO_LIMIT_KW, r['t10'] / 60.0, FC_POWER_1H_KW, r['t12'] / 60.0, FC_POWER_15MIN_KW, r['tmax'], FC_DESIGN_LIMIT_F),
                                supported=r['t10'] > FC_POWER_1H_S or r['t12'] > FC_POWER_15MIN_S or r['t7'] > 0.0))
                out.append(dict(cause='A fault of the cell itself', evidence='fault flags at the end of the log: %s (stack faults / cooling faults)' % r['fault'], supported=r['fault'] not in ('0/0', '0')))
        return out

    def causes_gnc(self, a):
        t = a['t']
        out = []
        near_rhc = [x for x in self.rhc_times if abs(x - t) <= RHC_NEAR_S]
        out.append(dict(cause='Manual input on the rotation hand controller', evidence='%d hand controller lines within %.0f s of the event' % (len(near_rhc), RHC_NEAR_S) if near_rhc else 'no hand controller input within %.0f s' % RHC_NEAR_S, supported=bool(near_rhc)))
        burn = [b for b in self.burns if b['t0'] - 10.0 <= t <= b['t1'] + 10.0]
        out.append(dict(cause='An OMS burn (thrust vector transient)', evidence=('the burn of %.0f s from %s was running' % (burn[0]['dur'], self.met(burn[0]['t0']))) if burn else 'no OMS burn at this time', supported=bool(burn)))
        changed = [s for s in self.states if s.get('_changed') and 0.0 <= t - num(s, 'simt') <= 30.0]
        out.append(dict(cause='A change of the DAP mode just before', evidence=('the DAP changed to %s / %s / %s at %s' % (changed[-1].get('dap'), changed[-1].get('ctrl'), changed[-1].get('control'), self.met(num(changed[-1], 'simt')))) if changed else 'the DAP mode did not change within 30 s before', supported=bool(changed)))
        ops = [op for op in self.payload_ops if abs(op['t'] - t) <= 60.0] + [d for d in self.dock_ops if abs(d['t'] - t) <= 60.0]
        arm = [d for d in self.arm if abs(d['t'] - t) <= 60.0]
        out.append(dict(cause='A payload, arm or docking operation (change of mass or contact forces)', evidence=('%d payload or docking operations and %d arm samples within a minute' % (len(ops), len(arm))) if ops or arm else 'no payload, arm or docking operation within a minute', supported=bool(ops or arm)))
        acc = next((num(r, 'acc', 1.0) for r in self.rot if num(r, 'simt') >= t), 1.0)
        out.append(dict(cause='High time acceleration (the attitude control runs with large steps)', evidence='time acceleration x%g at this time' % acc, supported=acc >= TIME_ACC_RISK))
        return out

    def causes_apu(self, a):
        ls = self.apus.get(a['data'], [])
        out = []
        if ls:
            d = min(ls, key=lambda d: abs(num(d, 'simt') - a['t']))
            out.append(dict(cause='The unit itself failed (a fault in the model of the unit)' if a['kind'] == 'apu_fail' else 'Hydrazine leak',
                            evidence='state %s, speed %.0f%%, fuel %.1f lb, injector %.0f F, pump %.0f F, hydraulic pressure %.0f psi' % (d.get('state'), num(d, 'speed'), num(d, 'fuel_lb'), num(d, 'inj_F'), num(d, 'pump_F'), num(d, 'hyd_psi')), supported=True))
            out.append(dict(cause='Fuel exhausted', evidence='%.1f lb left at the time' % num(d, 'fuel_lb'), supported=num(d, 'fuel_lb') < 1.0))
        before = [txt for tt, txt in self.crew_actions if 0.0 <= a['t'] - tt <= CAUSE_WINDOW_S]
        out.append(dict(cause='A switch action of the crew', evidence='; '.join(before[-2:]) if before else 'no crew switch action within %.0f s before' % CAUSE_WINDOW_S, supported=bool(before)))
        return out

    def causes_landing(self, a):
        td = self.td
        out = []
        if td is None:
            return out
        lb = td['mass'] * KG2LB
        ref = next(k for w, k in TOUCHDOWN_MIN_KEAS if lb < w)
        last = [g for g in self.guid if g['t'] <= td['t']]
        keas_td = num(last[-1], 'keas', None) if last and 'keas' in last[-1] else None
        out.append(dict(key='speed', cause='High airspeed at touchdown (too much energy)', evidence=('%.0f KEAS in the last guidance sample before the touchdown, %.0f KEAS is the lowest planned for %.0f lb' % (keas_td, ref, lb)) if keas_td is not None else 'no guidance sample before the touchdown', supported=keas_td is not None and keas_td > ref + TOUCHDOWN_SPEED_EXCESS_KEAS))
        out.append(dict(key='pitch', cause='Pitch attitude at touchdown', evidence='pitch %.1f deg (limit %.1f deg), bank %.1f deg' % (td['pitch'], TOUCHDOWN_PITCH_LIMIT_DEG, td['bank']), supported=td['pitch'] > TOUCHDOWN_PITCH_LIMIT_DEG or abs(td['bank']) > 5.0))
        out.append(dict(key='range', cause='Aim point missed along the runway', evidence=('main gear %.0f ft down the runway, the aim point is 2500 ft' % td['x_ft']) if td.get('x_ft') is not None else 'the runway coordinates are not in this log', supported=td.get('x_ft') is not None and not TOUCHDOWN_X_RANGE_FT[0] <= td['x_ft'] <= TOUCHDOWN_X_RANGE_FT[1]))
        out.append(dict(key='lateral', cause='Lateral error on the final approach', evidence=('touchdown %.0f ft from the centerline' % td['y_ft']) if td.get('y_ft') is not None else 'the runway coordinates are not in this log', supported=td.get('y_ft') is not None and abs(td['y_ft']) > TOUCHDOWN_Y_LIMIT_FT))
        out.append(dict(key='wind', cause='Wind', evidence='the wind is not written to the log: not known', supported=False))
        return [c for c in out if c['key'] in LANDING_CAUSES.get(a['kind'], ())]

    def causes_load(self, a):
        t = a['t']
        row = min(self.nav, key=lambda d: abs(d['t'] - t)) if self.nav else None
        out = []
        if row:
            out.append(dict(cause='Flight conditions at the peak', evidence='altitude %.0f km, velocity %.0f m/s, Mach %.1f, dynamic pressure %.0f Pa, mass %.0f kg' % (num(row, 'alt') / 1000.0, num(row, 'vrel'), num(row, 'mach'), num(row, 'q'), num(row, 'mass')), supported=True))
        acc = next((num(r, 'acc', 1.0) for r in self.rot if num(r, 'simt') >= t), 1.0)
        out.append(dict(cause='High time acceleration (the guidance reacts late)', evidence='time acceleration x%g at the peak' % acc, supported=acc >= TIME_ACC_RISK))
        return out

    def causes_oms(self, a):
        t = a['t']
        near = [st for st in self.payload_steps if abs(st['t'] - t) <= 60.0]
        return [dict(cause='A payload operation changed the mass', evidence='a step of %.0f kg at %s' % (near[0]['dm'], self.met(near[0]['t'])) if near else 'no step of the mass of a payload within a minute', supported=bool(near)),
                dict(cause='An OMS engine fired without a DAP command', evidence=a['description'], supported=not near)]

    def causes_end(self, a):
        return [dict(cause='The game was closed in a bad way (a crash, a kill of the process, a power failure)', evidence=a['description'] + ' A clean close writes the END line when the vessel is deleted.', supported=True)]

    def diagnose(self):
        for a in self.anomalies:
            kind = a['kind']
            if kind in ('undervolt', 'eps_event'):
                a['causes'] = self.causes_power(a)
            elif kind == 'fc_hot':
                a['causes'] = self.causes_fc_hot(a)
            elif kind == 'rate':
                a['causes'] = self.causes_gnc(a)
            elif kind in ('apu_fail', 'apu_leak'):
                a['causes'] = self.causes_apu(a)
            elif kind.startswith('td_'):
                a['causes'] = self.causes_landing(a)
            elif kind == 'load_factor':
                a['causes'] = self.causes_load(a)
            elif kind == 'oms_loss':
                a['causes'] = self.causes_oms(a)
            elif kind == 'no_end':
                a['causes'] = self.causes_end(a)
            a['causes'].sort(key=lambda c: not c['supported'])

    # ---- the rest of the events
    def finish_anomalies(self):
        if self.ascent:
            self.event(self.ascent['t0'], 'ASCENT', ('Record begins during ascent (%s, %.0f t)' if self.ascent.get('partial') else 'Liftoff (%s, %.0f t)') % ('NAV MM101 to MM102' if self.ascent.get('source') == 'nav' else 'first loss of mass in the log', self.ascent['m0'] / 1000.0), key=True)
            self.event(self.ascent['t1'], 'ASCENT', ('End of ascent: mass %.0f t, elapsed %.0f s to transition completion' if self.ascent.get('source') == 'nav' else 'End of ascent: mass %.0f t, %.0f s estimated from mass change') % (self.ascent['m1'] / 1000.0, self.ascent['dur']), key=True)
        for i, b in enumerate(self.burns, 1):
            self.event(b['t0'], 'OMS', 'OMS burn %d%s: %.0f lb in %.0f s (%s), estimated dv %s' % (i, ' (partial)' if b.get('partial') else '', b['dm'] * KG2LB, b['dur'], b.get('fuel_source', 'vehicle mass estimate'), '%.1f m/s' % b['dv'] if b.get('dv_known', True) else 'unavailable'), key=True)
            if b.get('source') == 'mass_estimate' and 'OMS' not in b['ctrl'] and b['ctrl'] != '?':
                self.anomaly(b['t0'], 'OMS', 'Propellant loss without an OMS command',
                             'Vehicle mass fell %.0f kg in %.0f s (%.1f kg/s) while the DAP control was %s.' % (b['dm'], b['dur'], b['flow'], b['ctrl']),
                             'An OMS engine fired when the DAP did not command it (crew command or burn program).', severity='Moderate', kind='oms_loss')
        for seg in self.air:
            if not seg['is_ascent']:
                self.event(seg['t0'], 'ENTRY', 'Aerodynamic flight begins (dynamic pressure %.0f Pa)' % num(seg['lines'][0], 'q'), key=True)
        # a probable cause is a crew action just before the fault, the recovery is one during it
        for a in self.anomalies:
            if a['system'] != 'EPS':
                continue
            before = [txt for t, txt in self.crew_actions if 0.0 <= a['t'] - t <= CAUSE_WINDOW_S]
            if before and not a['cause']:
                a['cause'] = 'Follows crew action: ' + '; '.join(before[-2:]) + '.'
            t1 = a['t1'] if a['t1'] is not None else a['t'] + CAUSE_WINDOW_S
            during = [txt for t, txt in self.crew_actions if a['t'] < t <= t1 + 1.0]
            if during and not a['recovery']:
                a['recovery'] = 'Crew: ' + '; '.join(during[:3]) + '.'
        self.anomalies.sort(key=lambda a: a['t'])
        for n, a in enumerate(self.anomalies, 1):
            a['no'] = n
        self.diagnose()


# ---- charts (inline svg)

def downsample(pts):
    step = max(1, len(pts) // CHART_MAX_POINTS)
    return pts[::step] + ([pts[-1]] if pts and (len(pts) - 1) % step else [])


def nice_ticks(lo, hi, n=5):
    if hi <= lo:
        hi = lo + 1.0
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw))
    step = min((s * mag for s in (1, 2, 2.5, 5, 10) if s * mag >= raw), default=raw)
    start = math.floor(lo / step) * step
    ticks = []
    v = start
    while v <= hi + step * 0.5:
        ticks.append(v)
        v += step
    return ticks


def chart(run, title, series, ylabel, bands=(), width=740, height=230, y_zero=True, hlines=()):
    """series: [(label, colour, [(t, y)])]; t is the time of the simulation. Returns the svg or ''."""
    series = [(lab, col, downsample(pts)) for lab, col, pts in series if len(pts) >= 2]
    if not series:
        return ''
    x0, x1 = min(p[0] for _, _, pts in series for p in pts), max(p[0] for _, _, pts in series for p in pts)
    if x1 <= x0:
        return ''
    ys = [p[1] for _, _, pts in series for p in pts] + [v for v, _, _ in hlines]
    y0, y1 = (0.0 if y_zero else min(ys)), max(ys)
    if y1 - y0 < 1e-9:
        y1 = y0 + 1.0
    ticks = nice_ticks(y0, y1)
    y0, y1 = min(y0, ticks[0]), max(y1, ticks[-1])
    ml, mr, mt, mb = 56, 14, 26, 34
    pw, ph = width - ml - mr, height - mt - mb
    X = lambda t: ml + (t - x0) / (x1 - x0) * pw
    Y = lambda v: mt + (1.0 - (v - y0) / (y1 - y0)) * ph
    out = ['<svg class="chart" viewBox="0 0 %d %d" role="img" aria-label="%s">' % (width, height, esc(title))]
    out.append('<text x="%d" y="16" class="ct">%s</text>' % (ml, esc(title)))
    for b0, b1, label, col in bands:
        if b1 > x0 and b0 < x1:
            xa, xb = X(max(b0, x0)), X(min(b1, x1))
            out.append('<rect x="%.1f" y="%d" width="%.1f" height="%d" fill="%s" opacity="0.16"><title>%s</title></rect>' % (xa, mt, max(1.5, xb - xa), ph, col, esc(label)))
    for v in ticks:
        if y0 <= v <= y1:
            out.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" class="gl"/><text x="%d" y="%.1f" class="ax" text-anchor="end">%s</text>' % (ml, ml + pw, Y(v), Y(v), ml - 6, Y(v) + 3, ('%g' % round(v, 3))))
    xt = nice_ticks(x0 / 3600.0, x1 / 3600.0, 6)
    for h in xt:
        t = h * 3600.0
        if x0 <= t <= x1:
            label = met_str(t + run.met0)[:-3] if run.met0 is not None else 'T+' + hms(t)[:-3]
            out.append('<line x1="%.1f" x2="%.1f" y1="%d" y2="%d" class="gl"/><text x="%.1f" y="%d" class="ax" text-anchor="middle">%s</text>' % (X(t), X(t), mt, mt + ph, X(t), mt + ph + 14, esc(label)))
    out.append('<text x="%d" y="%d" class="ax" text-anchor="middle">%s</text>' % (ml + pw // 2, height - 4, 'MET DDD/HH:MM' if run.met0 is not None else 'run time T+HH:MM'))
    out.append('<text x="12" y="%d" class="ax" transform="rotate(-90 12 %d)" text-anchor="middle">%s</text>' % (mt + ph // 2, mt + ph // 2, esc(ylabel)))
    out.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" class="frame"/>' % (ml, mt, pw, ph))
    for v, label, col in hlines:
        out.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" stroke="%s" stroke-width="1.2" stroke-dasharray="5 3"/><text x="%d" y="%.1f" class="ax" fill="%s" text-anchor="end">%s</text>' % (ml, ml + pw, Y(v), Y(v), col, ml + pw - 3, Y(v) - 3, col, esc(label)))
    for lab, col, pts in series:
        d = ' '.join('%s%.1f %.1f' % ('M' if i == 0 else 'L', X(t), Y(v)) for i, (t, v) in enumerate(pts))
        out.append('<path d="%s" fill="none" stroke="%s" stroke-width="1.6" stroke-linejoin="round"/>' % (d, col))
    lx = ml + pw
    for lab, col, _ in reversed(series):
        w = 7 * len(lab) + 22
        lx -= w
        out.append('<rect x="%d" y="6" width="10" height="3" fill="%s"/><text x="%d" y="12" class="lg">%s</text>' % (lx, col, lx + 14, esc(lab)))
    out.append('</svg>')
    return ''.join(out)


def xy_chart(title, series, xlabel, ylabel, width=360, height=250, marks=(), x_zero=True, y_zero=True):
    """A chart of y over x (not over the time): series [(label, colour, [(x, y)])]; marks [(x, y, label, colour)]. Returns the svg or ''."""
    series = [(lab, col, downsample(pts)) for lab, col, pts in series if len(pts) >= 2]
    if not series:
        return ''
    xs = [p[0] for _, _, pts in series for p in pts]
    ys = [p[1] for _, _, pts in series for p in pts]
    x0, x1 = (0.0 if x_zero else min(xs)), max(xs)
    y0, y1 = (0.0 if y_zero else min(ys)), max(ys)
    if x1 - x0 < 1e-9 or y1 - y0 < 1e-9:
        return ''
    xt, yt = nice_ticks(x0, x1, 5), nice_ticks(y0, y1, 5)
    x0, x1, y0, y1 = min(x0, xt[0]), max(x1, xt[-1]), min(y0, yt[0]), max(y1, yt[-1])
    ml, mr, mt, mb = 48, 12, 26, 34
    pw, ph = width - ml - mr, height - mt - mb
    X = lambda v: ml + (v - x0) / (x1 - x0) * pw
    Y = lambda v: mt + (1.0 - (v - y0) / (y1 - y0)) * ph
    out = ['<svg class="chart" viewBox="0 0 %d %d" role="img" aria-label="%s">' % (width, height, esc(title)), '<text x="%d" y="16" class="ct">%s</text>' % (ml, esc(title))]
    for v in yt:
        if y0 <= v <= y1:
            out.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" class="gl"/><text x="%d" y="%.1f" class="ax" text-anchor="end">%s</text>' % (ml, ml + pw, Y(v), Y(v), ml - 5, Y(v) + 3, '%g' % round(v, 3)))
    for v in xt:
        if x0 <= v <= x1:
            out.append('<line x1="%.1f" x2="%.1f" y1="%d" y2="%d" class="gl"/><text x="%.1f" y="%d" class="ax" text-anchor="middle">%s</text>' % (X(v), X(v), mt, mt + ph, X(v), mt + ph + 13, '%g' % round(v, 3)))
    out.append('<text x="%d" y="%d" class="ax" text-anchor="middle">%s</text><text x="11" y="%d" class="ax" transform="rotate(-90 11 %d)" text-anchor="middle">%s</text>' % (
        ml + pw // 2, height - 3, esc(xlabel), mt + ph // 2, mt + ph // 2, esc(ylabel)))
    out.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" class="frame"/>' % (ml, mt, pw, ph))
    for lab, col, pts in series:
        out.append('<path d="%s" fill="none" stroke="%s" stroke-width="1.6" stroke-linejoin="round"/>' % (' '.join('%s%.1f %.1f' % ('M' if i == 0 else 'L', X(a), Y(b)) for i, (a, b) in enumerate(pts)), col))
    for mx, my, label, col in marks:
        out.append('<circle cx="%.1f" cy="%.1f" r="3.5" fill="%s"><title>%s</title></circle><text x="%.1f" y="%.1f" class="lg" fill="%s">%s</text>' % (X(mx), Y(my), col, esc(label), X(mx) + 6, Y(my) - 5, col, esc(label)))
    out.append('</svg>')
    return ''.join(out)


def track_chart(title, points, marks=(), width=740):
    """A ground track on a plate carree with a graticule, the aspect of the degrees of the middle latitude: points [(lon, lat)] (the line breaks at the date line), marks [(lon, lat, label, colour)]."""
    if len(points) < 2:
        return ''
    lons = [p[0] for p in points] + [m[0] for m in marks]
    lats = [p[1] for p in points] + [m[1] for m in marks]
    lon0, lon1, lat0, lat1 = min(lons), max(lons), min(lats), max(lats)
    pad_lon, pad_lat = max(1.0, (lon1 - lon0) * 0.08), max(1.0, (lat1 - lat0) * 0.08)
    lon0, lon1, lat0, lat1 = lon0 - pad_lon, lon1 + pad_lon, lat0 - pad_lat, lat1 + pad_lat
    k = math.cos(math.radians((lat0 + lat1) / 2))
    ml, mr, mt, mb = 40, 12, 26, 26
    pw = width - ml - mr
    ph = max(120.0, min(360.0, pw * (lat1 - lat0) / max((lon1 - lon0) * k, 1e-6)))
    height = int(ph + mt + mb)
    X = lambda lon: ml + (lon - lon0) / (lon1 - lon0) * pw
    Y = lambda lat: mt + (1.0 - (lat - lat0) / (lat1 - lat0)) * ph
    out = ['<svg class="chart" viewBox="0 0 %d %d" role="img" aria-label="%s">' % (width, height, esc(title)), '<text x="%d" y="16" class="ct">%s</text>' % (ml, esc(title))]
    for v in nice_ticks(lat0, lat1, 5):
        if lat0 <= v <= lat1:
            out.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" class="gl"/><text x="%d" y="%.1f" class="ax" text-anchor="end">%s</text>' % (ml, ml + pw, Y(v), Y(v), ml - 5, Y(v) + 3, '%g N' % round(v, 2) if v >= 0 else '%g S' % round(-v, 2)))
    for v in nice_ticks(lon0, lon1, 7):
        if lon0 <= v <= lon1:
            out.append('<line x1="%.1f" x2="%.1f" y1="%d" y2="%d" class="gl"/><text x="%.1f" y="%d" class="ax" text-anchor="middle">%s</text>' % (X(v), X(v), mt, mt + ph, X(v), mt + ph + 13, '%g E' % round(v, 2) if v >= 0 else '%g W' % round(-v, 2)))
    out.append('<rect x="%d" y="%d" width="%d" height="%.0f" fill="none" class="frame"/>' % (ml, mt, pw, ph))
    segs, cur = [], [points[0]]
    for a, b in zip(points, points[1:]):
        if abs(b[0] - a[0]) > 180.0:
            segs.append(cur)
            cur = []
        cur.append(b)
    segs.append(cur)
    for seg in segs:
        if len(seg) >= 2:
            out.append('<path d="%s" fill="none" stroke="%s" stroke-width="1.6" stroke-linejoin="round"/>' % (' '.join('%s%.1f %.1f' % ('M' if i == 0 else 'L', X(a), Y(b)) for i, (a, b) in enumerate(seg)), NAVY))
    for lon, lat, label, col in marks:
        out.append('<circle cx="%.1f" cy="%.1f" r="3.5" fill="%s"/><text x="%.1f" y="%.1f" class="lg" fill="%s">%s</text>' % (X(lon), Y(lat), col, X(lon) + 6, Y(lat) - 5, col, esc(label)))
    out.append('</svg>')
    return ''.join(out)


def half(run, *args, **kw):
    """A chart for two_up: half the width."""
    kw.setdefault('width', 370)
    kw.setdefault('height', 215)
    return chart(run, *args, **kw)


def two_up(a, b):
    """Two charts side by side (a chart that is '' is left out)."""
    items = [x for x in (a, b) if x]
    return ('<div class="two">%s</div>' % ''.join(items)) if len(items) == 2 else ''.join(items)


# ---- the document

CSS = '''
@page{size:A4;margin:16mm 14mm 18mm 14mm;@bottom-left{content:"@@DOCNO@@";font:7.5pt 'Segoe UI',Arial,sans-serif;color:#5b6b7d}@bottom-right{content:"Page " counter(page);font:7.5pt 'Segoe UI',Arial,sans-serif;color:#5b6b7d}
@top-right{content:"@@TITLE@@";font:7.5pt 'Segoe UI',Arial,sans-serif;color:#5b6b7d}}
@page :first{margin:0;@bottom-left{content:none}@bottom-right{content:none}@top-right{content:none}}
*{box-sizing:border-box}
body{font-family:'Segoe UI',Arial,sans-serif;font-size:9.6pt;line-height:1.42;color:#1a1f2b;margin:0}
.cover{height:297mm;position:relative;background:linear-gradient(165deg,#06233f 0%,#0b3d6b 55%,#1b5c92 100%);color:#fff;page-break-after:always;overflow:hidden}
.cover svg.art{position:absolute;right:-30mm;top:20mm;width:170mm;opacity:.9}
.cover .top{position:absolute;left:18mm;top:16mm;right:18mm;font-size:8.5pt;letter-spacing:.28em;text-transform:uppercase;color:#bcd2e8;display:flex;justify-content:space-between}
.cover .main{position:absolute;left:18mm;right:18mm;top:92mm}
.cover .kicker{font-size:11pt;letter-spacing:.3em;text-transform:uppercase;color:#8fc0ec;font-weight:600}
.cover h1{font-size:62pt;line-height:1;margin:6mm 0 3mm;border:0;color:#fff;letter-spacing:.02em;font-weight:700;padding:0}
.cover .sub{font-size:17pt;font-weight:300;color:#dbe9f6;max-width:140mm;line-height:1.25}
.cover .rule{height:3px;width:46mm;background:#e0a526;margin:8mm 0 6mm}
.cover .veh{font-size:12.5pt;letter-spacing:.06em;color:#fff}.cover .veh span{color:#8fc0ec}
.cover .meta{position:absolute;left:18mm;right:18mm;bottom:20mm;display:grid;grid-template-columns:repeat(4,1fr);gap:6mm 8mm;border-top:1px solid rgba(255,255,255,.35);padding-top:6mm}
.cover .meta div{font-size:8.4pt}.cover .meta b{display:block;font-size:6.8pt;font-weight:600;letter-spacing:.2em;text-transform:uppercase;color:#8fc0ec;margin-bottom:1mm}
.cover .disc{position:absolute;left:18mm;right:18mm;bottom:8mm;font-size:6.9pt;color:#9db8d2;letter-spacing:.03em}
h1{font-size:20pt;color:#0b3d6b;border-bottom:3px solid #0b3d6b;padding-bottom:4px;margin:0 0 8px}
h2{font-size:13.5pt;color:#fff;background:#0b3d6b;padding:4px 10px;border-radius:3px;margin:22px 0 8px;page-break-after:avoid;display:flex;gap:10px;align-items:baseline}
h2 .n{font-weight:300;color:#8fc0ec}
h3{font-size:11.2pt;color:#0b3d6b;margin:16px 0 4px;page-break-after:avoid;border-bottom:1px solid #c3cfdb;padding-bottom:2px}
h3 .n{color:#8aa6c1;margin-right:6px}
p{margin:4px 0 7px}
table{border-collapse:collapse;width:100%;margin:6px 0 10px;font-size:8.6pt}
th{background:#dde8f3;text-align:left;border:1px solid #9fb3c8;padding:3px 6px;color:#0b3d6b}
td{border:1px solid #c3cfdb;padding:3px 6px;vertical-align:top}
tr{page-break-inside:avoid}tr:nth-child(even) td{background:#f5f8fb}
td.mono,.mono{font-family:Consolas,monospace;font-size:8.2pt;white-space:nowrap}
.toc{margin:6px 0 4px;padding:0;list-style:none}.toc li{display:flex;gap:8px;padding:3px 0;border-bottom:1px dotted #b8c4d0;font-size:10pt}.toc .n{color:#8aa6c1;width:28px}
.kpis{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin:8px 0 10px}
.kpi{background:#f3f6fa;border:1px solid #c3cfdb;border-top:3px solid #0b3d6b;border-radius:3px;padding:6px 8px}
.kpi b{display:block;font-size:13pt;color:#0b3d6b;font-weight:700}.kpi span{font-size:7.4pt;letter-spacing:.08em;text-transform:uppercase;color:#5b6b7d}
.brief{background:#f3f6fa;border-left:4px solid #8aa6c1;padding:8px 12px;margin:8px 0;page-break-inside:avoid}
.brief dl{display:grid;grid-template-columns:30mm 1fr;gap:2px 8px;margin:6px 0 0;font-size:8.8pt}.brief dt{color:#5b6b7d;font-weight:600}.brief dd{margin:0}
.note{background:#fff8e6;border-left:4px solid #c77d00;padding:6px 12px;margin:8px 0;font-size:8.8pt;page-break-inside:avoid}
.assess{background:#f3f6fa;border-left:4px solid #0b3d6b;padding:6px 12px;margin:8px 0;page-break-inside:avoid}.assess b:first-child{color:#0b3d6b;letter-spacing:.06em;text-transform:uppercase;font-size:8pt}
.tag{display:inline-block;border-radius:2px;padding:0 5px;font-size:7.6pt;font-weight:700;letter-spacing:.05em;text-transform:uppercase;color:#fff;background:#8aa6c1}
.tag.EPS{background:#c77d00}.tag.DAP,.tag.GNC{background:#0b3d6b}.tag.APU{background:#1d7a8c}.tag.OMS{background:#7a3b8c}.tag.ASCENT,.tag.ENTRY,.tag.LANDING{background:#1f7a4d}
.sev-Major{color:#b3261e;font-weight:700}.sev-Moderate{color:#c77d00;font-weight:700}.sev-Minor{color:#1f7a4d;font-weight:700}
.v-ok{color:#1f7a4d;font-weight:700}.v-high{color:#b3261e;font-weight:700}.v-low{color:#c77d00;font-weight:700}
svg.chart{width:100%;height:auto;margin:4px 0 8px;page-break-inside:avoid;background:#fff}
svg.chart .ct{font:700 11px 'Segoe UI',Arial;fill:#0b3d6b}svg.chart .ax{font:9px 'Segoe UI',Arial;fill:#5b6b7d}svg.chart .lg{font:9.5px 'Segoe UI',Arial;fill:#1a1f2b}
svg.chart .gl{stroke:#e1e8ef;stroke-width:1}svg.chart .frame{stroke:#9fb3c8;stroke-width:1}
.pb{page-break-before:always}.nw{white-space:nowrap}.cond{color:#5b6b7d;font-size:7.6pt;white-space:nowrap}
.two{display:grid;grid-template-columns:1fr 1fr;gap:8px}.two svg.chart{margin:4px 0}
.tag.MM{background:#5b6b7d}.tag.C\\/W{background:#b3261e}
.redact{position:relative;border:1px solid #c3cfdb;background:#f3f6fa;padding:8px 14px 6px;margin:10px 0 6px;page-break-inside:avoid;overflow:hidden;min-height:34mm}
.redact .cap{font-size:7.4pt;font-weight:700;letter-spacing:.18em;text-transform:uppercase;color:#0b3d6b;margin-bottom:4px}
.redact .blur{color:transparent;text-shadow:0 0 6px rgba(26,31,43,.75);user-select:none;font-size:9.4pt;margin:3px 0}
.redact .stamp{position:absolute;left:50%;top:52%;transform:translate(-50%,-50%) rotate(-7deg);border:3px solid #b3261e;color:#b3261e;padding:3px 22px;font-weight:800;letter-spacing:.3em;font-size:21pt;background:rgba(255,255,255,.8);border-radius:3px}
.tag.LOAD{background:#5b6b7d}.tag.PAYLOAD{background:#7a3b8c}.tag.DOCK{background:#1d7a8c}.tag.SIM{background:#5b6b7d}
.offnom{border:1px solid #c3cfdb;border-left:4px solid #b3261e;padding:2mm 4mm;margin:8px 0;page-break-inside:avoid}.offnom h4{margin:0 0 2px}.offnom p{margin:3px 0}
h4{font-size:9.8pt;color:#0b3d6b;margin:12px 0 3px}
.cover .glance{position:absolute;left:18mm;width:112mm;top:178mm;background:rgba(255,255,255,.08);border:1px solid rgba(255,255,255,.22);border-left:4px solid #e0a526;padding:5mm 6mm}.cover .glance b{display:block;font-size:6.8pt;font-weight:600;letter-spacing:.22em;text-transform:uppercase;color:#8fc0ec;margin-bottom:2mm}.cover .glance p{font-size:9.2pt;margin:0 0 3mm;color:#eaf2fa}.cover .glance div{font-size:8.2pt;color:#bcd2e8;margin-top:1.5mm}
.timeline{margin:8px 0 12px;page-break-inside:avoid}
code{font-family:Consolas,monospace;background:#eef1f5;padding:0 3px;border-radius:2px;font-size:8.6pt}
'''


def timeline_svg(run, width=740):
    """The phases of the run as a strip with the key events as marks."""
    begin, end = run.t_begin(), run.t_end
    if end <= begin:
        return ''
    X = lambda t: 26 + (t - begin) / (end - begin) * (width - 52)
    colours = {'Pre-launch': STEEL, 'Ascent': GREEN, 'On-orbit': NAVY, 'Entry': AMBER, 'Flight': NAVY}
    out = ['<svg class="chart" viewBox="0 0 %d 92" role="img" aria-label="Mission timeline">' % width]
    for t0, t1, name in run.phases:
        out.append('<rect x="%.1f" y="30" width="%.1f" height="22" fill="%s"/>' % (X(t0), max(2.0, X(t1) - X(t0)), colours.get(name, NAVY)))
        if X(t1) - X(t0) > 60:
            out.append('<text x="%.1f" y="45" font-size="10" font-weight="700" fill="#fff" font-family="Segoe UI,Arial">%s</text>' % (X(t0) + 5, esc(name.upper())))
    for b in run.burns:
        out.append('<rect x="%.1f" y="24" width="%.1f" height="34" fill="#7a3b8c"><title>OMS burn</title></rect>' % (X(b['t0']), max(2.0, X(b['t1']) - X(b['t0']))))
    for rb in run.rollbacks:
        out.append('<line x1="%.1f" x2="%.1f" y1="20" y2="58" stroke="%s" stroke-width="1.6" stroke-dasharray="3 2"><title>Rollback to MET %s (reached %s)</title></line>' % (X(rb['to_t']), X(rb['to_t']), RED, met_str(rb['to_t']), met_str(rb['from_t'])))
        out.append('<text x="%.1f" y="17" text-anchor="middle" font-size="9" font-weight="700" fill="%s" font-family="Segoe UI,Arial">\u21b6</text>' % (X(rb['to_t']), RED))
    for sess in run.session_rows[1:]:
        if sess['kind'] != 'Rollback':
            out.append('<line x1="%.1f" x2="%.1f" y1="24" y2="58" stroke="#5b6b7d" stroke-width="1" stroke-dasharray="1 2"><title>Game loaded (session %d)</title></line>' % (X(sess['met']), X(sess['met']), sess['n']))
    for a in run.anomalies:
        col = {'Major': RED, 'Moderate': AMBER}.get(a['severity'], GREEN)
        out.append('<polygon points="%.1f,66 %.1f,76 %.1f,76" fill="%s"><title>IFA-%02d %s</title></polygon>' % (X(a['t']), X(a['t']) - 4, X(a['t']) + 4, col, a['no'], esc(a['title'])))
    for h in nice_ticks((begin) / 3600.0, end / 3600.0, 6):
        t = h * 3600.0
        if begin <= t <= end:
            label = met_str(t + run.met0)[:-3] if run.met0 is not None else 'T+' + hms(t)[:-3]
            out.append('<line x1="%.1f" x2="%.1f" y1="52" y2="58" stroke="#5b6b7d"/><text x="%.1f" y="68" text-anchor="middle" font-size="8.5" fill="#5b6b7d" font-family="Segoe UI,Arial">%s</text>' % (X(t), X(t), X(t), esc(label)))
    out.append('<text x="10" y="14" font-size="11" font-weight="700" fill="%s" font-family="Segoe UI,Arial">Mission timeline</text>' % NAVY)
    out.append('<g font-size="8.5" font-family="Segoe UI,Arial" fill="#1a1f2b"><rect x="%d" y="84" width="9" height="5" fill="#7a3b8c"/><text x="%d" y="89">OMS burn</text>'
               '<polygon points="%d,83 %d,90 %d,90" fill="%s"/><text x="%d" y="89">anomaly (red major, amber moderate, green minor)</text>'
               '<text x="%d" y="89" fill="%s" font-weight="700">\u21b6</text><text x="%d" y="89">rollback</text></g>' % (width - 400, width - 387, width - 311, width - 315, width - 307, RED, width - 301, width - 107, RED, width - 98))
    out.append('</svg>')
    return ''.join(out)


def summary_rows(run):
    """The sequence of events of the summary: [(t, system, event, conditions)]."""
    rows = []
    def add(t, system, text):
        rows.append((t, system, text))
    for e in run.events:
        if e['key'] and e['system'] not in ('EPS', 'APU', 'LOAD'):
            add(e['t'], e['system'], e['text'])
    # the DAP: a row for a change of the mode, but not for a flicker
    last_t = -1e9
    for s in run.states:
        if s.get('_changed') and num(s, 'simt') - last_t >= MODE_ROW_MIN_S:
            add(num(s, 'simt'), 'DAP', 'DAP %s, control mode %s, %s, maneuver %s' % (s.get('dap'), s.get('ctrl'), s.get('control'), s.get('mnvr')))
            last_t = num(s, 'simt')
    # the APUs: the same state of several APUs at one time is one row
    apu_rows = collections.defaultdict(list)
    for e in run.events:
        if e['system'] == 'APU' and e['key']:
            m = re.match(r'APU (\d): (\w+)', e['text'])
            if m:
                apu_rows[(round(e['t'] / CLUSTER_S), m.group(2))].append((e['t'], m.group(1)))
    for (_, state), items in sorted(apu_rows.items()):
        ids = '/'.join(sorted(i for _, i in items))
        add(min(t for t, _ in items), 'APU', 'APU %s %s' % (ids, state))
    # crew switching of the power system: actions that are near each other are one row
    cl = []
    for t, text in run.crew_actions:
        if cl and t - cl[-1][-1][0] <= CLUSTER_S:
            cl[-1].append((t, text))
        else:
            cl.append([(t, text)])
    for c in cl:
        names = [txt.replace('SWITCH ', '') for _, txt in c]
        add(c[0][0], 'EPS', 'Crew switching (%d): %s' % (len(c), ', '.join(names[:4]) + (' +%d more' % (len(names) - 4) if len(names) > 4 else '')))
    for e in run.events:
        if e['system'] == 'EPS' and e['key']:
            add(e['t'], 'EPS', e['text'])
    for e in run.events:
        if e['system'] == 'LOAD' and e['key']:
            add(e['t'], 'LOAD', e['text'])
    for a in run.anomalies:
        add(a['t'], 'IFA', 'IFA-%02d %s (%s)' % (a['no'], a['title'], a['severity'].lower()))
    rows.sort(key=lambda r: (r[0], r[1]))
    return rows


def select_rows(run, rows):
    """The rows of the sequence of events for the detail level: tier 1 always; tier 2 (APU, C/W, key events of the power system) in the standard report; the rest (changes of the
    DAP mode, crew switching) in the standard report only near a row of tier 1, all of them in the full one."""
    if run.detail == 'full':
        return rows
    tier1 = [t for t, system, text in rows if system in TIER1_SYSTEMS]
    out = []
    for t, system, text in rows:
        if system in TIER1_SYSTEMS:
            out.append((t, system, text))
        elif run.detail == 'brief':
            continue
        elif system in TIER2_SYSTEMS and not text.startswith('Crew switching'):
            out.append((t, system, text))
        elif any(abs(t - t1) <= NEAR_ANOMALY_S for t1 in tier1):
            out.append((t, system, text))
    return out


def conditions(run, t):
    s = run.state_at(t)
    bits = []
    if s:
        bits.append('%s/%s' % (s.get('dap'), s.get('ctrl')))
        if num(s, 'height_km') > 0:
            bits.append('%.0f nmi' % (num(s, 'height_km') * KM2NMI))
    b = None
    for x in run.buses:
        if x['t'] <= t:
            b = x
        else:
            break
    if b:
        bits.append('%.1f kW' % b['gen'])
    m = None
    for pt in run.mass_pts:
        if pt[0] <= t:
            m = pt
        else:
            break
    if m:
        bits.append('%.1f t' % (m[1] / 1000.0))
    return ' · '.join(bits)


def kpi(run):
    items = [('Run duration', hms(run.t_end - run.t_begin())), ('MET at end', run.met(run.t_end) if run.met0 is not None else 'n/a')]
    items += run.key_figures
    items.append(('Anomalies (IFA)', '%d' % len(run.anomalies)))
    if run.has_loads:
        items.append(('Sessions / rollbacks', '%d / %d' % (len(run.session_rows), len(run.rollbacks))))
    return '<div class="kpis">' + ''.join('<div class="kpi"><b>%s</b><span>%s</span></div>' % (esc(v), esc(k)) for k, v in items) + '</div>'


def table(head, rows, classes=None):
    out = ['<table><thead><tr>' + ''.join('<th>%s</th>' % h for h in head) + '</tr></thead><tbody>']
    for r in rows:
        out.append('<tr>' + ''.join('<td%s>%s</td>' % (' class="%s"' % classes[i] if classes and classes[i] else '', c) for i, c in enumerate(r)) + '</tr>')
    out.append('</tbody></table>')
    return ''.join(out)


MISSING_TEXT = {
    'pre-launch': 'Launch countdown, propellant loading, final configuration of the vehicle, launch commit criteria and the status of the range at T-9 minutes.',
    'ascent': 'Main engine start, liftoff, solid rocket booster ignition and separation, throttle profile, main engine cutoff and external tank separation, orbit insertion.',
    'on-orbit': 'Orbit operations, attitude control and propellant use of the reaction control system, power and thermal state of the vehicle.',
    'deorbit-entry': 'Deorbit preparation and burn, entry interface, aerodynamic control surface activity and approach and landing.',
}


def redacted_html(run, mission):
    """The placeholder for what is before the record of a run that did not begin at the start: blurred text, a stamp, and where the record begins."""
    e = run.entry
    stage = ((e.get('stage') if e else '') or 'a later stage of the flight').replace('-', ' ')
    where = 'MET %s' % run.met(run.t_begin()) if run.met0 is not None else 'T+00:00:00'
    mm = (' (major mode %s)' % e['mm']) if e and e.get('mm') not in (None, '0', '') else ''
    stages = ['pre-launch', 'ascent', 'on-orbit', 'deorbit-entry']
    missing = stages[:stages.index(e['stage'])] if e and e.get('stage') in stages else (['pre-launch', 'ascent'] if run.mass_pts and run.mass_pts[0][1] < ON_PAD_MASS_KG else [])
    body = ' '.join(MISSING_TEXT[m] for m in missing) or 'Earlier phases of the flight.'
    return ('<div class="redact"><div class="cap">Record begins at %s &middot; %s%s</div>'
            '<p class="blur">%s %s</p><p class="blur">%s</p><div class="stamp">CONFIDENTIAL</div></div>'
            '<p>This run was started at a later stage of the mission, so the logs do not hold what happened before it: the phases above are <b>not recorded</b>, and nothing in this report '
            'describes them. The events, the use of propellant and the energy start with the first record.</p>' % (esc(where), esc(stage), esc(mm), esc(body), esc(body), esc(' '.join(MISSING_TEXT.values()))))


def playthrough_html(run):
    if not run.has_loads:
        return ('<p>This run was recorded by an older build: the logs do not hold the identifier of the run or the loads of the scenario, so the sessions and the rollbacks of the player '
                'cannot be told. A run that is played with a newer build is kept in one folder, and a saved game continues it.</p>')
    out = ['<p>The run was played in <b>%d session%s</b> (a session begins at every load of the scenario; a saved game of the run continues the same logs). ' % (len(run.session_rows), '' if len(run.session_rows) == 1 else 's')]
    if run.rollbacks:
        out.append('The player restored an earlier state <b>%d time%s</b>: the report follows the path that was flown last, and the abandoned paths are marked on the timeline.' % (len(run.rollbacks), '' if len(run.rollbacks) == 1 else 's'))
    else:
        out.append('The player never restored an earlier state.')
    out.append('</p>')
    rows = [(r['n'], esc(r['real'].replace('T', ' ')), '<span class="mono">%s</span>' % esc(met_str(r['met'])), '<span class="mono">%s</span>' % esc(met_str(r['end'])) + ('' if r['ended_cleanly'] else ' (no END: crash or kill)'),
             esc((r['stage'] or '-').replace('-', ' ')), esc(r['mm'] or '-'), '<b>%s</b>' % esc(r['kind'])) for r in run.session_rows]
    out.append(table(['#', 'Real time', 'Begins at MET', 'Ends at MET', 'Stage at load', 'MM', 'How'], rows))
    if run.rollbacks:
        rows = [(i, esc(rb['real'].replace('T', ' ')), '<span class="mono">%s</span>' % esc(met_str(rb['to_t'])), '<span class="mono">%s</span>' % esc(met_str(rb['from_t'])), hms(rb['from_t'] - rb['to_t']))
                for i, rb in enumerate(run.rollbacks, 1)]
        out.append('<h3><span class="n">2.3</span>Rollbacks</h3>' + table(['#', 'Real time', 'Restored to MET', 'Path abandoned at MET', 'Flight replayed'], rows))
        out.append('<p>A rollback is a load of a saved state that is earlier than where the previous session ended. What the player did after that state on the abandoned path is not in the log, so the sequence of events, the anomalies and the consumption describe the path that was flown last.</p>')
    return ''.join(out)


def tag(system):
    return '<span class="tag %s">%s</span>' % (esc(system), esc(system))


def mission_info(name):
    info = MISSIONS.get(name)
    if info:
        return info
    path = os.path.join(ORBITER, 'Missions', 'SSV', name + '.json')
    try:
        with io.open(path, encoding='utf-8') as f:
            d = json.load(f)
        return dict(vehicle=d.get('Orbiter Vehicle', {}).get('Name', ''), dates='', crew='', payload='', brief=(d.get('Description') or '').replace('\n', ' ').strip())
    except (OSError, ValueError):
        return None


def brief_html(name, info, assumed):
    if not info:
        return ''
    rows = [('Vehicle', info['vehicle']), ('Flight dates', info['dates']), ('Crew', info['crew']), ('Payload', info['payload'])]
    out = ['<div class="brief"><b>%s</b> — %s<dl>' % (esc(name), esc(info['brief']))]
    for k, v in rows:
        if v:
            out.append('<dt>%s</dt><dd>%s</dd>' % (k, esc(v)))
    out.append('</dl></div>')
    if assumed:
        out.append('<div class="note">The mission was taken from the last saved scenario; give <code>--mission</code> if it is not the one flown in this run.</div>')
    return ''.join(out)


def narrative_summary(run, mission):
    parts = []
    start = 'on the launch pad' if run.starts_on_pad else 'in orbit'
    parts.append('This report covers one simulated run of %s%s recorded %s. The run began %s%s and lasted %s of simulated time%s.' % (
        esc(run.vessel), (' (%s)' % mission) if mission else '', run.session['start'].strftime('%d %B %Y at %H:%M'), start,
        (' at MET %s' % run.met(run.t_begin())) if run.met0 is not None else '', hms(run.t_end - run.t_begin()),
        (', ending at MET %s' % run.met(run.t_end)) if run.met0 is not None else ''))
    if run.ascent:
        parts.append('The vehicle lifted off at MET %s and the ascent lasted %.0f s, taking the vehicle mass from %.0f t to %.0f t.' % (run.met(run.ascent['t0']), run.ascent['dur'], run.ascent['m0'] / 1000.0, run.ascent['m1'] / 1000.0))
    if run.burns:
        known = [b for b in run.burns if b.get('dv_known', True)]
        dv_text = ('estimated velocity change of about %.0f m/s' % sum(b['dv'] for b in known)) if known else 'velocity change unavailable'
        if known and len(known) < len(run.burns):
            dv_text += ' (incomplete)'
        parts.append('%d OMS burn%s recorded, %s (%.0f lb of propellant).' % (len(run.burns), '' if len(run.burns) == 1 else 's', dv_text, sum(b['dm'] for b in run.burns) * KG2LB))
    if run.rcs_sampled:
        parts.append('The RCS minute log records net tank depletion of %.0f lb and %d primary / %d vernier firings.' % (run.rcs_sampled['kg'] * KG2LB, run.rcs_sampled['np'], run.rcs_sampled['nv']))
    elif run.datas:
        parts.append('During the orbit DAP record the RCS used %.0f lb (%d primary and %d vernier firings).' % (run.rcs_used_kg * KG2LB, run.tot['np'], run.tot['nv']))
    if run.buses:
        parts.append('The electrical power system generated %.1f kWh.' % run.kwh_gen)
    if run.apu_rows:
        parts.append('The auxiliary power units ran %s on average.' % hms(sum(r['run'] for r in run.apu_rows) / len(run.apu_rows)))
    sev = collections.Counter(a['severity'] for a in run.anomalies)
    if run.anomalies:
        parts.append('The logs show %d anomalies (%s).' % (len(run.anomalies), ', '.join('%d %s' % (n, s.lower()) for s, n in sorted(sev.items(), key=lambda kv: ('Major', 'Moderate', 'Minor').index(kv[0])))))
    else:
        parts.append('The logs show no anomalies by the rules of the report generator.')
    return ' '.join(parts)


def event_rows(run):
    """The rows of the complete log of the events: @return (rows, number of events, number of events that are joined in the bursts). An alarm that is on and off at every step (a limit cycle of the
    simulation, thousands of events in a few seconds) is one line: the first event, how many times it repeated and in how much time."""
    evs = sorted(run.events, key=lambda e: e['t']) if run.detail != 'brief' else []
    bursts, last = [], {}
    for e in evs:
        key = (e['system'], re.sub(r'-?\d+(\.\d+)?', '#', e['text']))
        b = last.get(key)
        if b is not None and e['t'] - b[-1]['t'] <= CHATTER_GAP_S:
            b.append(e)
        else:
            b = [e]
            last[key] = b
            bursts.append(b)
    rows, prev, joined = [], None, 0
    for b in bursts:
        e = b[0]
        if len(b) >= CHATTER_MIN:
            joined += len(b) - 1
            text = '%s (repeated %d times in %s, until %s)' % (e['text'], len(b), hms(b[-1]['t'] - e['t']), run.met(b[-1]['t']))
        else:
            if (e['system'], e['text']) == prev:
                continue
            prev = (e['system'], e['text'])
            text = e['text']
        rows.append((e['t'], e['system'], text))
    rows.sort(key=lambda r: r[0])
    return rows, len(evs), joined


def events_html(run, title, docno, main_name):
    """The document with the complete log of the events of the run (the report has the events that matter: section 2.1)."""
    rows, total, joined = event_rows(run)
    h = ['<!doctype html><html lang="en"><head><meta charset="utf-8"><title>%s</title><style>%s</style></head><body>' % (esc(title), CSS.replace('@@DOCNO@@', docno).replace('@@TITLE@@', title))]
    h.append('<h1>%s</h1>' % esc(title))
    h.append('<p>The complete log of the events of the run %s of %s: %d events, %d lines (%d repeats of an event are joined in one line: an alarm that is on and off at every step is one line). '
             'The report of the run, %s, has the events that matter.</p>' % (esc(run.session['id']), esc(run.vessel), total, len(rows), joined, esc(main_name)))
    body = [('<span class="mono">%s</span>' % esc(run.met(t)), '<span class="mono">%s</span>' % hms(t - run.t_begin()), tag(system), esc(text)) for t, system, text in rows]
    h.append(table(['MET', 'T+ run', 'System', 'Event'], body) if body else '<p>No events.</p>')
    h.append('</body></html>')
    return '\n'.join(h)


def build_html(run, mission, assumed_mission, scn_levels):
    docno = 'SSV-TD-%s-%s' % ((mission or run.vessel.upper()).replace(' ', ''), run.session['id'])
    title = '%s Technical Debrief' % (mission or run.vessel)
    info = mission_info(mission) if mission else None
    ov = OV_NAMES.get(run.vessel, '')
    h = ['<!doctype html><html lang="en"><head><meta charset="utf-8"><title>%s</title><style>%s</style></head><body>' % (esc(title), CSS.replace('@@DOCNO@@', docno).replace('@@TITLE@@', title))]
    # ---- cover
    art = ('<svg class="art" viewBox="0 0 400 400"><g fill="none" stroke="#8fc0ec" stroke-width="1">'
           '<ellipse cx="200" cy="200" rx="190" ry="70" transform="rotate(-24 200 200)" opacity=".55"/><ellipse cx="200" cy="200" rx="150" ry="52" transform="rotate(-24 200 200)" opacity=".4"/>'
           '<ellipse cx="200" cy="200" rx="110" ry="36" transform="rotate(-24 200 200)" opacity=".3"/><circle cx="200" cy="200" r="64" fill="#0a2f52" stroke="#8fc0ec" opacity=".9"/></g>'
           '<circle cx="330" cy="130" r="5" fill="#e0a526"/><circle cx="72" cy="262" r="3" fill="#fff"/><circle cx="130" cy="60" r="2" fill="#fff"/><circle cx="350" cy="300" r="2" fill="#fff"/><circle cx="40" cy="120" r="2" fill="#fff"/></svg>')
    h.append('<section class="cover">%s<div class="top"><span>Space Shuttle Vessel · SSV-Vibe</span><span>%s</span></div>' % (art, esc(docno)))
    h.append('<div class="main"><div class="kicker">Technical Debrief · Post-Flight Report</div><h1>%s</h1><div class="sub">%s</div><div class="rule"></div><div class="veh">%s <span>%s</span></div></div>' % (
        esc(mission or run.vessel), esc((info['payload'] if info and info['payload'] else 'Simulated orbital flight')), esc(run.vessel.upper()), esc(ov)))
    if info:
        h.append('<div class="glance"><b>Mission at a glance</b><p>%s</p><div>%s</div><div>%s</div></div>' % (esc(info['brief']), esc(info['dates'] + (' · ' + info['vehicle'] if info['vehicle'] else '')), esc(('Crew: ' + info['crew']) if info['crew'] else '')))
    h.append('<div class="meta"><div><b>Document</b>%s</div><div><b>Run</b>%s</div><div><b>Duration</b>%s</div><div><b>MET at end</b>%s</div>'
             '<div><b>Prepared by</b>SSV flight-report generator</div><div><b>Data</b>%s</div><div><b>Issued</b>%s</div><div><b>Version</b>flight-report.py 2.0</div></div>' % (
                 esc(docno), esc(run.session['start'].strftime('%d %b %Y %H:%M:%S')), hms(run.t_end - run.t_begin()), esc(run.met(run.t_end) if run.met0 is not None else 'n/a'),
                 esc(', '.join(sorted(k.upper() for k in run.session['files']))), datetime.date.today().strftime('%d %b %Y')))
    h.append('<div class="disc">Simulation product. This is not an official NASA document: the data come from the flight logs of the Space Shuttle Vessel add-on for Orbiter, and the reference values are published figures where a source is given and estimates where marked [E].</div></section>')
    # ---- contents
    sections = ['Introduction and mission brief', 'Mission summary and sequence of events', 'Vehicle performance', 'Anomaly summary', 'Off-nominal situations and probable causes', 'Comparison with reference data', 'Detailed charts', 'Appendices']
    h.append('<h1>Contents</h1><ul class="toc">' + ''.join('<li><span class="n">%d</span>%s</li>' % (i, s) for i, s in enumerate(sections, 1)) + '</ul>')
    # ---- 1
    h.append('<h2><span class="n">1</span>Introduction and mission brief</h2>')
    h.append('<p>%s</p>' % narrative_summary(run, mission))
    h.append(brief_html(mission, info, assumed_mission) if mission else '<div class="note">The mission of this run is not known: give <code>--mission STS-nn</code> or a scenario with <code>--after</code>.</div>')
    h.append('<p>The report is made from the flight logs written by the SSV vessel during the run: the orbit DAP log (attitude, RCS use, hand controller), the rotation log (mass, rates, centre of gravity), the hydraulics log (APUs, aerosurfaces, brakes) and the electrical power log (buses, fuel cells, events). Times are given as mission elapsed time (MET, DDD/HH:MM:SS) where the DAP log fixes it, and as time from the start of the run (T+) in the logs.</p>')
    # ---- 2
    h.append('<h2><span class="n">2</span>Mission summary and sequence of events</h2>')
    h.append(kpi(run))
    h.append('<div class="timeline">%s</div>' % timeline_svg(run))
    if run.partial_start:
        h.append(redacted_html(run, mission))
    h.append('<h3><span class="n">2.1</span>Sequence of events</h3>')
    rows = []
    all_rows = summary_rows(run)
    shown_rows = select_rows(run, all_rows)
    for t, system, text in shown_rows:
        rows.append(('<span class="mono">%s</span>' % esc(run.met(t)), '<span class="mono">%s</span>' % hms(t - run.t_begin()), esc(run.phase_at(t)), tag(system), esc(text), '<span class="cond">%s</span>' % esc(conditions(run, t))))
    h.append(table(['MET', 'T+ run', 'Phase', 'System', 'Event', 'DAP, altitude, EPS power, mass'], rows, classes=['', '', 'nw', 'nw', '', '']) if rows else '<p>No events were logged.</p>')
    hidden = len(all_rows) - len(shown_rows)
    h.append('<p>The sequence lists the events that matter for the flight: the phases and major modes, the burns, payload operations, the APU and fuel cell operations, the loads and rollbacks of the player and the anomalies.%s%s</p>' % (
        (' %d more rows (changes of the DAP mode, crew switching of the power system) are only in the complete log of the events (Appendix A).' % hidden) if hidden > 0 else '',
        ' The complete log of the events is in Appendix A.' if run.detail != 'brief' else ''))
    h.append('<h3><span class="n">2.2</span>Playthrough: sessions and rollbacks</h3>')
    h.append(playthrough_html(run))
    # ---- 3
    h.append('<h2 class="pb"><span class="n">3</span>Vehicle performance</h2>')
    h.append(section_payload(run, mission))
    run.cur_section = 'Reaction control system'
    h.append(section_rcs(run))
    run.cur_section = 'Mission objectives and payload'
    for section, title in ((section_oms, 'Orbital maneuvering system, mass'), (section_eps, 'Electrical power system'), (section_hydraulics, 'APUs, hydraulics, aerosurfaces'), (section_ascent, 'Ascent'),
                           (section_orbit, 'Orbit'), (section_entry, 'Entry, approach and landing'), (section_landing, 'Landing'), (section_messages, 'Major modes, caution and warning')):
        run.cur_section = title
        h.append(section(run, scn_levels) if section is section_oms else section(run))
    # ---- 4
    h.append('<h2 class="pb"><span class="n">4</span>Anomaly summary</h2>')
    h.append(section_anomalies(run))
    # ---- 5
    h.append('<h2 class="pb"><span class="n">5</span>Off-nominal situations and probable causes</h2>')
    h.append(section_offnominal(run))
    # ---- 6
    h.append('<h2><span class="n">6</span>Comparison with reference data</h2>')
    if run.compare:
        rows = [(esc(w), '<b>%s</b>' % esc(v), esc(r), '<span class="v-%s">%s</span>' % (cls, esc(txt)), esc(src)) for w, v, r, cls, txt, src in run.compare]
        h.append(table(['Parameter', 'This run', 'Reference', 'Assessment', 'Source'], rows))
        h.append('<p>The values marked [E] are estimates and not published figures. A hold of the attitude is compared only over the intervals of the DAP log in which the attitude error was under %.0f deg and the rate under %.2f deg/s at both ends, so that the maneuvers are not counted as a hold.</p>' % (HOLD_ERR_DEG, HOLD_RATE_DEG_S))
    else:
        h.append('<p>The run has no long attitude holds and no sufficient use of the fuel cells to compare with the reference data.</p>')
    # ---- the detailed charts of the sections
    if run.annex:
        h.append('<h2 class="pb"><span class="n">7</span>Detailed charts</h2>')
        h.append('<p>The charts of the sections of the vehicle performance that go further than the body of the report, in the order of the sections.</p>')
        for title, items in run.annex.items():
            h.append('<h3>%s</h3>' % esc(title))
            h.extend(items)
    # ---- appendices
    h.append('<h2 class="pb"><span class="n">%d</span>Appendices</h2>' % (8 if run.annex else 7))
    h.append('<h3><span class="n">A</span>Complete log of events</h3>')
    if run.detail != 'brief' and run.events:
        rows_a, total_a, joined_a = event_rows(run)
        h.append('<p>The complete log has %d events (%d lines, the repeats of an alarm that is on and off at every step are joined). It is a separate document so that this report stays short: <a href="%s">%s</a> in the same folder.</p>' % (
            total_a, len(rows_a), EVENTS_PLACEHOLDER, EVENTS_PLACEHOLDER))
    else:
        h.append('<p>No events.</p>')
    h.append('<h3><span class="n">B</span>Time acceleration and data sources</h3>')
    if run.accs:
        total = sum(run.accs.values())
        h.append(table(['Time acceleration', 'Simulated time', 'Share'], [('x%g' % a, hms(t), '%.0f%%' % (100.0 * t / total)) for a, t in sorted(run.accs.items())]))
    h.append(table(['Log', 'File'], [(esc(k.upper()), '<span class="mono">%s</span>' % esc(os.path.basename(v))) for k, v in sorted(run.session['files'].items())]))
    h.append('<h3><span class="n">C</span>Missions in SSV</h3>')
    for name in MISSIONS:
        info_m = MISSIONS[name]
        h.append('<div class="brief"><b>%s</b> — %s · %s · %s<br>%s</div>' % (esc(name), esc(info_m['vehicle']), esc(info_m['dates']), esc(info_m['payload']), esc(info_m['brief'])))
    h.append('<h3><span class="n">D</span>Acronyms</h3>')
    acr = [('APU', 'auxiliary power unit'), ('C/W', 'caution and warning'), ('DAP', 'digital autopilot'), ('EPS', 'electrical power system'), ('FC', 'fuel cell'), ('IFA', 'in-flight anomaly'), ('LVLH', 'local vertical, local horizontal'),
           ('MET', 'mission elapsed time'), ('OMS', 'orbital maneuvering system'), ('RCS', 'reaction control system'), ('RHC', 'rotation hand controller'), ('SM', 'systems management'), ('WOW', 'weight on wheels')]
    h.append(table(['Term', 'Meaning', 'Term', 'Meaning'], [(acr[i][0], acr[i][1], acr[i + 7][0] if i + 7 < len(acr) else '', acr[i + 7][1] if i + 7 < len(acr) else '') for i in range(7)]))
    h.append('</body></html>')
    return '\n'.join(h)


class _Annex:
    """What a section appends here goes to the section of the detailed charts (6), under the heading of the section."""

    def __init__(self, run):
        self.run = run

    def append(self, html):
        if html:
            self.run.annex.setdefault(self.run.cur_section, []).append(html)


def assessment(text):
    return '<div class="assess"><b>Assessment.</b> %s</div>' % text


def has_payload_content(run, mission):
    """The page of the payload is only for a flight that has one: a mission whose objective is a payload, or a log with payload operations or arm motion (a flight-test pallet of the instruments does not count)."""
    moved = any(op['by_arm'] or op['op'] == 'release' for op in run.payload_ops)
    return bool((mission in OBJECTIVES) or moved or run.arm or (not mission and run.payload_steps))


def has_docking_content(run, mission):
    """The page of the docking is only for a flight that prepared for a docking: a mission with a docking in SSV, or a log with events of the docking port."""
    return bool((mission in DOCKING_PAGES) or any(d['event'] in ('capture', 'hard-mate', 'undock') for d in run.dock_ops))


def section_payload(run, mission):
    """The objectives of the mission that the log can tell and the payload: short."""
    rows = []
    orbit = [d for d in run.nav if num(d, 'apo') > 0.0]
    if run.ascent or orbit:
        if orbit:
            last = orbit[-1]
            rows.append(('Reach orbit', '<span class="v-ok">Achieved</span>', esc(run.met(orbit[0]['t'])), 'orbit %.0f x %.0f nmi' % (num(last, 'apo') / NMI_M, num(last, 'per') / NMI_M)))
        else:
            rows.append(('Reach orbit', '<span class="v-ok">Ascent recorded</span>', esc(run.met(run.ascent['t1'])), 'the ascent ended with a mass of %.0f t' % (run.ascent['m1'] / 1000.0)))
    docking = DOCKING_PAGES.get(mission or '')
    if docking or run.dock_ops:
        caps = [d for d in run.dock_ops if d['event'] == 'capture']
        target = docking['target'] if docking else (caps[0]['target'] if caps else 'the target')
        if caps:
            rows.append(('Dock with %s' % esc(target), '<span class="v-ok">Done</span>', esc(run.met(caps[0]['t'])), 'capture (soft dock) of %s by the docking mechanism' % esc(caps[0]['target'])))
        else:
            rows.append(('Dock with %s' % esc(target), '<span class="v-low">Not in the record</span>', '-', 'no capture by the docking mechanism in the log'))
    for objective, kind in (OBJECTIVES.get(mission or '', []) if has_payload_content(run, mission) else []):
        ops = [op for op in run.payload_ops if op['by_arm'] and op['op'] == ('release' if kind == 'release' else 'attach')]
        steps = [st for st in run.payload_steps if (st['dm'] > 0) == (kind == 'release')]
        if ops:
            rows.append((esc(objective), '<span class="v-ok">Done</span>', esc(run.met(ops[0]['t'])), '%s of %s by the arm (%.0f kg)' % ('release' if kind == 'release' else 'capture', esc(ops[0]['name'].replace('_', ' ')), ops[0]['mass'])))
        elif steps:
            st = steps[0]
            rows.append((esc(objective), '<span class="v-ok">Detected</span>', esc(run.met(st['t'])), '%s of %.0f kg (%.0f lb) in the mass of the vehicle' % ('release' if kind == 'release' else 'capture', abs(st['dm']), abs(st['dm']) * KG2LB)))
        else:
            rows.append((esc(objective), '<span class="v-low">Not in the record</span>', '-', 'no operation of the arm and no step of the mass of that kind in the log'))
    if run.td is not None:
        name, _ = site_name(run.td['lat'], run.td['lon'])
        status = '<span class="v-low">Ground contact outside landing criteria</span>' if run.td['reason'] else (
            '<span class="v-ok">Landed and stopped</span>' if run.stop is not None else '<span class="v-low">Touchdown recorded; wheel stop unverified</span>')
        rows.append(('Land', status, esc(run.met(run.td['t'])), esc(name) + ', %.0f kt' % (run.td['gs'] * KT_PER_MS)))
    payloads = []
    for sdict in (run.states if has_payload_content(run, mission) else []):
        name = sdict.get('payload')
        if name and name not in ('none', '') and name not in [p_[0] for p_ in payloads]:
            payloads.append((name, num(sdict, 'payload_mass'), sdict))
    if not rows and not payloads and not has_payload_content(run, mission) and not has_docking_content(run, mission):
        return ''
    h = ['<h3><span class="n">3.1</span>Mission objectives</h3>']
    if rows:
        h.append(table(['Objective', 'Status', 'MET', 'Evidence in the logs'], rows))
    texts = []
    if payloads:
        texts.append('The DAP log shows ' + ', '.join('the payload <b>%s</b> (%.0f kg) on board from MET %s' % (esc(n_), m_, esc(run.met(num(sd_, 'simt')))) for n_, m_, sd_ in payloads) + '.')
    if run.payload_steps and has_payload_content(run, mission):
        texts.append('The rotation log shows %d change%s of the mass of the vehicle by a payload: %s.' % (len(run.payload_steps), '' if len(run.payload_steps) == 1 else 's',
                     '; '.join('%s %.0f kg at MET %s' % ('let go' if st['dm'] > 0 else 'taken in', abs(st['dm']), esc(run.met(st['t']))) for st in run.payload_steps[:4])))
    if texts:
        h.append('<p>' + ' '.join(texts) + '</p>')
    if run.payload_ops and has_payload_content(run, mission):
        h.append(table(['MET', 'Operation', 'Latch system', 'Payload', 'Mass, kg'], [('<span class="mono">%s</span>' % esc(run.met(op['t'])), {'attach': 'taken in', 'release': 'let go'}.get(op['op'], esc(op['op'])),
                                                                                    esc(op['latch'].replace('_', ' ')), esc(op['name'].replace('_', ' ')), '%.0f' % op['mass']) for op in run.payload_ops]))
    if run.arm and has_payload_content(run, mission):
        moved = ARM_SAMPLE_S * len(run.arm)
        h.append('<p>The arm moved for about <b>%s</b> (%d samples of its joints in the log, one every %.0f s while it moves).</p>' % (hms(moved), len(run.arm), ARM_SAMPLE_S))
        names = [('Shoulder yaw', 'sy', NAVY), ('Shoulder pitch', 'sp', TEAL), ('Elbow pitch', 'ep', AMBER), ('Wrist pitch', 'wp', RED), ('Wrist yaw', 'wy', GREEN), ('Wrist roll', 'wr', STEEL)]
        _Annex(run).append(chart(run, 'Joints of the arm', [(lab, col, [(d['t'], num(d, key)) for d in run.arm]) for lab, key, col in names], 'deg', y_zero=False))
    page = MISSION_PAGES.get(mission or '')
    if page and has_payload_content(run, mission):
        h.append(mission_page(run, page))
    dock_page = DOCKING_PAGES.get(mission or '')
    if dock_page:
        h.append(docking_page(run, dock_page, mission))
    elif run.dock_ops:
        h.append(docking_log_table(run))
    return ''.join(h)


def docking_log_table(run):
    return table(['MET', 'Event', 'Target'], [('<span class="mono">%s</span>' % esc(run.met(d['t'])), esc(d['event']), esc(d['target'])) for d in run.dock_ops])


def docking_page(run, page, mission):
    """The steps of the docking of a mission against the real flight (the mission report): the burns of the run and the events of the docking port."""
    found = {}
    for d in run.dock_ops:
        found.setdefault(d['event'], d)
    rows = []
    for step, who, ref, kind, ref_met in page['steps']:
        if kind is None:
            result = '<span class="cond">not logged</span>'
        else:
            if kind == 'burn':
                near = [b for b in run.burns if run.met0 is not None and abs(b['t0'] + run.met0 - ref_met) <= DOCK_PAGE_WINDOW_S]
                op = min(near, key=lambda b: abs(b['t0'] + run.met0 - ref_met)) if near else None
                t = op['t0'] if op else None
            else:
                op = found.get(kind)
                t = op['t'] if op else None
            if t is None:
                result = '<span class="v-low">not in the record</span>'
            else:
                result = '<b>MET %s</b>' % esc(run.met(t))
                if ref_met is not None and run.met0 is not None:
                    diff = (t + run.met0) - ref_met
                    result += ' (%s %s the real flight)' % (hms(abs(diff)), 'later than' if diff > 0 else 'earlier than')
        rows.append((esc(step), esc(who), esc(ref), result))
    docked = ''
    cap = found.get('capture') or found.get('hard-mate')
    und = found.get('undock')
    if cap and und and und['t'] > cap['t']:
        docked = ' The vehicles were docked for <b>%s</b>.' % hms(und['t'] - cap['t'])
    return ('<h4>%s: the steps against the real flight</h4>' % esc(page['title']) + table(['Step', 'Done by', 'Reference (real flight)', 'This run'], rows) +
            '<p>The reference is the real %s (the mission report). The burns of the run are matched to the real ones by their order and time; the events of the docking port are the lines DOCK of the log of the flight (ring out, capture, hard mate, undock).%s</p>' % (esc(mission), docked))


def mission_page(run, page):
    """The steps of a mission with a payload against the real flight: who did it, the reference, and what this run did (when the logs can tell)."""
    arm_in = [op for op in run.payload_ops if op['by_arm'] and op['op'] == 'attach']
    arm_out = [op for op in run.payload_ops if op['by_arm'] and op['op'] == 'release']
    bay_out = [op for op in run.payload_ops if not op['by_arm'] and op['op'] == 'release']
    found = {'grapple': arm_in[0] if arm_in else None, 'release': arm_out[0] if arm_out else None, 'bay': bay_out[0] if bay_out else None}
    rows = []
    for step, who, ref, kind, ref_met in page['steps']:
        if kind is None:
            result = '<span class="cond">not logged</span>'
        elif found.get(kind) is None:
            result = '<span class="v-low">not in the record</span>'
        else:
            op = found[kind]
            result = '<b>MET %s</b>' % esc(run.met(op['t']))
            if ref_met is not None and run.met0 is not None:
                diff = (op['t'] + run.met0) - ref_met
                result += ' (%s %s the real flight)' % (hms(abs(diff)), 'later than' if diff > 0 else 'earlier than')
        rows.append((esc(step), esc(who), esc(ref), result))
    held = ''
    if found['grapple'] and found['release']:
        held = ' The payload was held by the arm for <b>%s</b>.' % hms(found['release']['t'] - found['grapple']['t'])
    return ('<h4>%s: the steps against the real flight</h4>' % esc(page['title']) + table(['Step', 'Done by', 'Reference (real flight)', 'This run'], rows) +
            '<p>The reference is the real STS-31 (press kit, mission report); the steps that the add-on of the telescope or the ground do are not written by the logs of SSV.%s</p>' % held)


def section_rcs(run):
    h = ['<h3><span class="n">3.2</span>Reaction control system and attitude control</h3>']
    if run.rcs_sampled:
        sampled = run.rcs_sampled
        h.append('<p>RCS minute log, MET %s to %s: net RCS tank depletion <b>%.1f kg</b>, OMS propellant used by RCS %s, firings %d primary / %d vernier. These sampled totals include ascent and may cover a different interval from the orbit DAP log.</p>' % (
            esc(run.met(sampled['t0'])), esc(run.met(sampled['t1'])), sampled['kg'], '%.1f kg' % sampled['oms_kg'] if sampled['oms_kg'] is not None else 'unavailable', sampled['np'], sampled['nv']))
    if not run.datas:
        return ''.join(h) + '<p>There is no orbit DAP log in this run.</p>'
    h.append('<p>The RCS propellant in the tanks was %.0f lb at the start of the DAP log and %.0f lb at the end: <b>%.0f lb used</b> (%.1f kg). The use by DAP mode is in the table; the hold column counts only the intervals in which the attitude was held (error under %.0f deg, rate under %.2f deg/s).</p>' % (
        run.rcs_first * KG2LB, run.rcs_last * KG2LB, run.rcs_used_kg * KG2LB, run.rcs_used_kg, HOLD_ERR_DEG, HOLD_RATE_DEG_S))
    rows = []
    for label, m in run.modes.items():
        hold = ('%.1f (%.0f min)' % ((m['hold_kg'] * KG2LB) / (m['hold_t'] / 3600.0), m['hold_t'] / 60.0)) if m['hold_t'] >= MIN_TABLE_SECONDS else '-'
        rows.append((esc(label), '%.2f h' % (m['time'] / 3600.0), '%.1f' % (m['kg'] * KG2LB), '%.1f' % ((m['kg'] * KG2LB) / (m['time'] / 3600.0)), hold, '%d / %d' % (m['np'], m['nv']), '%.1f / %.1f' % (m['onp'], m['onv'])))
    if run.other_mode['time'] > 0:
        rows.append(('other (each shorter than %.0f s)' % MIN_TABLE_SECONDS, '%.2f h' % (run.other_mode['time'] / 3600.0), '%.1f' % (run.other_mode['kg'] * KG2LB), '-', '-', '-', '-'))
    h.append(table(['DAP / control mode / control', 'Time', 'Used, lb', 'lb/hr overall', 'lb/hr holding', 'Firings P / V', 'Valves open P / V, s'], rows))
    h.append('<p>Firings in DAP intervals: %d primary jets (valves open %.1f s, %.3f s per firing on average) and %d vernier jets (%.1f s, %.3f s per firing). The hand controller was used in %d logged samples; the largest attitude error in the log was %.1f deg and the largest rate %.3f deg/s.</p>' % (
        run.tot['np'], run.tot['onp'], (run.tot['onp'] / run.tot['np']) if run.tot['np'] else 0.0, run.tot['nv'], run.tot['onv'], (run.tot['onv'] / run.tot['nv']) if run.tot['nv'] else 0.0, run.rhc, run.max_err, run.max_rate))
    bands = [(b['t0'], b['t1'], 'OMS burn', '#7a3b8c') for b in run.burns]
    pts = [(num(d, 'simt'), num(d, 'rcs') * KG2LB) for d in run.datas]
    h.append(chart(run, 'RCS propellant remaining', [('RCS propellant, lb', NAVY, pts)], 'lb', bands, y_zero=False))
    _Annex(run).append(rcs_minute_html(run, bands))
    h.append(assessment(rcs_assessment(run)))
    return ''.join(h)


def rcs_minute_html(run, bands):
    """The propellant by tank and the use per minute, from the log of the propellant (a line every minute)."""
    rows = run.rcs_min
    if len(rows) < 3:
        return ''
    tanks = [('Forward RCS, lb', NAVY, 'frcs'), ('Left RCS, lb', AMBER, 'lrcs'), ('Right RCS, lb', TEAL, 'rrcs')]
    out = [chart(run, 'RCS propellant by tank (every minute)', [(lab, col, [(num(d, 'simt'), num(d, key) * KG2LB) for d in rows]) for lab, col, key in tanks], 'lb', bands, y_zero=False)]
    rate = []
    for a, b in zip(rows, rows[1:]):
        dt = num(b, 'simt') - num(a, 'simt')
        used = sum(num(a, k) - num(b, k) for k in ('frcs', 'lrcs', 'rrcs'))
        if dt > 0.0 and used >= 0.0:
            rate.append((num(b, 'simt'), used * KG2LB / (dt / 3600.0)))
    out.append(chart(run, 'RCS propellant use rate (lb per hour, over a minute)', [('Use, lb/hr', AMBER, rate)], 'lb/hr', bands))
    return ''.join(out)


def rcs_assessment(run):
    notes = []
    for w, v, r, cls, txt, src in run.compare:
        if 'Vernier RCS' in w:
            notes.append('%s: %s against %s, %s.' % (w.split('(')[0].strip(), v, r, txt.lower()))
    if not notes:
        notes.append('No attitude hold was long enough to compare the propellant use with the reference holds.')
    heavy = max(run.modes.items(), key=lambda kv: kv[1]['kg'], default=None)
    if heavy:
        share = 100.0 * heavy[1]['kg'] / max(run.rcs_used_kg, 1e-9)
        notes.append('The mode with the largest use was %s (%.0f%% of the propellant).' % (heavy[0], share))
    return ' '.join(notes)


def section_oms(run, scn_levels):
    h = ['<h3><span class="n">3.3</span>Orbital maneuvering system, mass and ascent</h3>']
    if len(run.mass_pts) < 2:
        h.append('<p>Vehicle mass history unavailable; OMS events and tank readings are reported where present.</p>')
    else:
        m0, m1 = run.mass_pts[0][1], run.mass_pts[-1][1]
        h.append('<p>The mass of the vehicle was %.1f t at the start of the log and %.1f t at the end (change %.1f t). When NAV transitions are present, ascent spans liftoff to the end of the ascent transition. OMS ignition and cutoff use the recorded OMS events or positive measured thrust; fuel uses bracketing OMS tank samples where available, otherwise engine-level estimates. Mass-rate estimates remain for older or incomplete telemetry, and unidentified net mass losses are listed separately.</p>' % (m0/1000.0, m1/1000.0, (m1-m0)/1000.0))
    rows = []
    for sg in sorted(run.segments, key=lambda s: s['t0']):
        if 'kind' not in sg:
            continue
        kind = {'ascent': ('Ascent through MM104' if sg.get('source') == 'nav' else 'Ascent (estimated from mass)'), 'oms': 'OMS burn (%s)' % sg.get('fuel_source', 'vehicle mass estimate'), 'drain': 'Net mass change (RCS or dump possible)', 'unclassified': 'Net vehicle mass change — OMS not indicated'}[sg['kind']]
        rows.append(('<span class="mono">%s</span>' % esc(run.met(sg['t0'])), '%.0f s' % sg['dur'], '%.0f (%.0f)' % (sg['dm'] * KG2LB, sg['dm']), '%.2f' % sg['flow'], ('%.1f' % sg['dv']) if sg['kind'] == 'oms' and sg.get('dv_known', True) else '-' , esc(sg['ctrl']), esc(kind)))
    if rows:
        h.append(table(['Begin (MET)', 'Duration', 'Mass lost, lb (kg)', 'kg/s', 'dv, m/s', 'DAP control', 'Classification'], rows))
    else:
        h.append('<p>No burns, dumps or ascent were found in the mass log.</p>')
    if run.burns:
        known = [b for b in run.burns if b.get('dv_known', True)]
        h.append(assessment('%d OMS burn%s; estimated dv %s from the rocket equation (Isp %.0f s), using vehicle mass and bracketing OMS tank depletion or engine-level estimated fuel where available. This is not a navigation measurement.' % (
            len(run.burns), '' if len(run.burns) == 1 else 's', ('%.0f m/s%s' % (sum(b['dv'] for b in known), ' (incomplete)' if len(known) < len(run.burns) else '')) if known else 'unavailable', OMS_ISP_S)))
    if scn_levels:
        a, b = scn_levels
        rows = [(k, '%.1f%%' % (100.0 * a.get(k, 0.0)), '%.1f%%' % (100.0 * b.get(k, 0.0)), '%+.1f%%' % (100.0 * (b.get(k, 0.0) - a.get(k, 0.0)))) for k in sorted(set(a) | set(b))]
        h.append('<p>Propellant tank levels from the scenarios before and after the run:</p>' + table(['Tank', 'Before', 'After', 'Change'], rows))
    return ''.join(h)


def section_eps(run):
    h = ['<h3><span class="n">3.4</span>Electrical power system</h3>']
    if not run.buses:
        return h[0] + '<p>There is no electrical power log in this run.</p>'
    span = run.eps_span
    h.append('<p>The power log covers %s. The fuel cells generated <b>%.1f kWh</b> and the loads used %.1f kWh (mean %.2f kW, peak %.2f kW); the losses in the cables were %.0f W on average, the lowest voltage of a powered main bus %s.</p>' % (
        hms(span), run.kwh_gen, run.kwh_load, (run.kwh_load * 3600.0 / span) if span else 0.0, max(b['load'] for b in run.buses), sum(b['loss'] for b in run.buses) / len(run.buses),
        ('%.2f V (%s, MET %s)' % (run.low_bus[0], run.low_bus[1], run.met(run.low_bus[2]))) if run.low_bus else 'not known'))
    rows = [(r['cell'], hms(r['on']), '%.0f' % r['imax'], '%.2f' % r['pmax'], hms(r['t7']), '%.0f' % r['tmax'], ('%.0f' % r['cable']) if r['cable'] > 0.0 else '-', '%.2f / %.3f' % (r['o2'], r['h2']), esc(r['fault'])) for r in run.fc_rows]
    h.append(table(['Cell', 'Time on', 'Peak I, A', 'Peak power, kW', 'Time above %.0f kW' % FC_POWER_NO_LIMIT_KW, 'Peak stack T, F', 'Peak cable T, C', 'O2 / H2 used, lb', 'Fault'], rows))
    bands = [(b['t0'], b['t1'], 'OMS burn', '#7a3b8c') for b in run.burns]
    series = [('Cell %d' % c, col, [(num(d, 't'), num(d, 'P')) for d in run.fcs[c] if d.get('on') == '1']) for c, col in zip(sorted(run.fcs), (NAVY, TEAL, AMBER))]
    pmax = max((r['pmax'] for r in run.fc_rows), default=0.0)
    lines = [(FC_POWER_NO_LIMIT_KW, '%.0f kW: no time limit' % FC_POWER_NO_LIMIT_KW, STEEL)] + ([(FC_POWER_15MIN_KW, '%.0f kW: 15 min' % FC_POWER_15MIN_KW, RED)] if pmax > 8.0 else [])
    h.append(chart(run, 'Fuel cell power by cell', series, 'kW', bands, hlines=lines))
    voltage_trouble = any(a['system'] == 'EPS' and 'oltage' in a['title'] for a in run.anomalies)
    (h if voltage_trouble else _Annex(run)).append(chart(run, 'Main bus voltages', [('MNA', NAVY, [(b['t'], b['mn'][0]) for b in run.buses]), ('MNB', TEAL, [(b['t'], b['mn'][1]) for b in run.buses]), ('MNC', AMBER, [(b['t'], b['mn'][2]) for b in run.buses])], 'V', bands, y_zero=False))
    _Annex(run).append(chart(run, 'Fuel cell power and load', [('Generated, kW', AMBER, [(b['t'], b['gen']) for b in run.buses]), ('Load, kW', NAVY, [(b['t'], b['load']) for b in run.buses])], 'kW', bands))
    n_alarm = sum(1 for a in run.anomalies if a['system'] == 'EPS')
    over = [r for r in run.fc_rows if r['t12'] > FC_POWER_15MIN_S or r['t10'] > FC_POWER_1H_S]
    note = ('Cell %s was over the time limit of its power (%.0f kW for %.0f min or %.0f kW for an hour).' % (', '.join(str(r['cell']) for r in over), FC_POWER_15MIN_KW, FC_POWER_15MIN_S / 60.0, FC_POWER_1H_KW)) if over else (
        'No cell was over the time limits of its power (%.0f kW without a limit, %.0f kW for %.0f min, %.0f kW for an hour).' % (FC_POWER_NO_LIMIT_KW, FC_POWER_15MIN_KW, FC_POWER_15MIN_S / 60.0, FC_POWER_1H_KW))
    h.append(assessment('%s %s Reactants: %.2f lb of O2 and %.2f lb of H2 for %.1f kWh. %s' % (
        note, ('%d electrical anomalies are in the anomaly summary; %s' % (n_alarm, 'most follow a crew switching action (the probable cause in the table).' if any('crew action' in a['cause'] for a in run.anomalies) else 'none followed a crew action within %.0f s.' % CAUSE_WINDOW_S)) if n_alarm else 'The buses stayed powered through the run.',
        run.o2_total, run.h2_total, run.kwh_gen, '')))
    return ''.join(h)


def section_hydraulics(run):
    h = ['<h3><span class="n">3.5</span>Auxiliary power units, hydraulics and aerosurfaces</h3>']
    if not run.apu_rows and not run.air:
        return h[0] + '<p>There is no hydraulics log in this run.</p>'
    if run.apu_rows:
        rows = [(r['id'], hms(r['run']), '%.1f' % r['fuel0'], '%.1f' % r['fuel1'], '%.1f' % (r['fuel0'] - r['fuel1']), '%.0f' % r['inj'], '%.0f' % r['pump'], '%.0f' % r['psi'], 'yes' if r['failed'] else 'no', '%.0f' % r['leak']) for r in run.apu_rows]
        h.append(table(['APU', 'Time not OFF', 'Fuel start, lb', 'Fuel end, lb', 'Used, lb', 'Peak injector, F', 'Peak pump, F', 'Peak hyd, psi', 'Failed', 'Leak'], rows))
        series = [('APU %d' % i, c, [(num(d, 'simt'), num(d, 'hyd_psi')) for d in run.apus[i]]) for i, c in zip(sorted(run.apus), (NAVY, TEAL, AMBER))]
        (h if any(a['system'] == 'APU' for a in run.anomalies) else _Annex(run)).append(chart(run, 'Hydraulic pressure by APU', series, 'psi', y_zero=True))
    if run.air:
        rows = []
        for n, seg in enumerate(run.air, 1):
            rows.append((n, 'Ascent' if seg['is_ascent'] else 'Entry / approach', '<span class="mono">%s</span>' % esc(run.met(seg['t0'])), '<span class="mono">%s</span>' % esc(run.met(seg['t1'])), seg['n'], '%.0f' % seg['qmax'], '%.0f' % seg['psi_min'], '%.1f%% (peak %.0f%%)' % (100.0 * seg['limited_mean'], 100.0 * seg['limited_max'])))
        h.append('<p>The aerosurface log has %d flight%s in the air:</p>' % (len(run.air), '' if len(run.air) == 1 else 's') + table(['#', 'Phase', 'Begin (MET)', 'End (MET)', 'Log lines', 'Peak q, Pa', 'Min hyd pressure, psi', 'Actuator rate limit holding back'], rows))
        pts = [(num(d, 'simt'), num(d, 'q')) for seg in run.air for d in seg['lines']]
        if not run.nav:
            h.append(chart(run, 'Dynamic pressure', [('q, Pa', NAVY, pts)], 'Pa'))
    if run.brakes:
        lv = max(max(nums(d, 'level', 2)) for d in run.brakes)
        h.append('<p>Brakes: %d logged samples while a pedal was pressed; the greatest brake level applied was %.2f.%s</p>' % (len(run.brakes), lv, (' Weight on wheels at MET %s.' % run.met(run.touchdown)) if run.touchdown is not None else ''))
    return ''.join(h)


def nav_series(rows, key, scale=1.0, t0=None):
    return [(d['t'], num(d, key) * scale) for d in rows]


def section_ascent_telemetry(run):
    if not (run.asc_guidance or run.asc_truth or run.asc_events):
        return ''
    h = ['<h4>Ascent guidance and cutoff telemetry</h4>']
    rows = []
    for event in run.asc_events:
        if event.get('kind') == 'SSME_ZERO':
            rows.append(('All SSME thrust levels zero', esc(run.met(event['t'])), 'Physical engine-level observation'))
            after = next((d for d in run.asc_truth if event['t'] <= d['t'] <= event['t'] + 2.0), None)
            if after is not None:
                description = 'Inertial velocity %.2f m/s; radius %.1f m; FPA %.3f deg' % (
                    num(after, 'vi_fps') / FT_PER_M, num(after, 'radius_m'), num(after, 'fpa_deg'))
                if after.get('apsides_valid') == '1':
                    description += '; HA %.2f nmi, HP %.2f nmi' % (num(after, 'apo_m') / NMI_M, num(after, 'per_m') / NMI_M)
                rows.append(('First physical sample after zero thrust', esc(run.met(after['t'])), esc(description)))
        elif event.get('kind') == 'MECO_STATE' and event.get('init') != '1':
            rows.append(('GPC %s MECO command / confirmed' % esc(event.get('gpc', '?')), esc(run.met(event['t'])),
                         '%s / %s (commands flight: %s)' % (esc(event.get('cmd', '?')), esc(event.get('confirmed', '?')), esc(event.get('can', '?')))))
    if rows:
        h.append(table(['Event', 'MET', 'Observation'], rows))

    def p90(values):
        return sorted(values)[math.ceil(len(values) * 0.9) - 1] if values else None

    groups, tgo = run.ascent_prediction_diagnostics()
    if groups:
        rows = []
        for (gpc, mm, horizon), stats in sorted(groups.items()):
            n = len(stats['v'])
            rows.append((esc(gpc), esc(mm), '%.0f s' % horizon, str(n), str(stats['hidden']), str(stats['skipped']),
                         '%.1f' % p90(stats['v']) if n else '—', '%.1f' % p90(stats['h']) if n else '—'))
        h.append(table(['GPC', 'MM', 'Horizon', 'Compared', 'Hidden', 'Skipped', 'p90 |ΔV|, ft/s', 'p90 |ΔH|, ft'], rows))
        h.append('<p>Each distinct predictor sample is compared once with recorded physical truth at its own future epoch. Comparisons spanning a scenario reload, stage change, cutoff or a truth sampling gap over 2 s are skipped. Hidden counts include out-of-scale markers.</p>')
    if tgo:
        h.append(table(['GPC', 'Samples', 'p90 |TGO error|, s', 'Maximum, s'],
                       [(esc(gpc), str(len(errors)), '%.3f' % p90(errors), '%.3f' % max(errors)) for gpc, errors in sorted(tgo.items())]))
        h.append('<p>Time-to-go errors use the observed GPC MECO command epoch. Zero engine thrust is recorded separately.</p>')
    return ''.join(h)


def section_ascent(run):
    w = run.ascent_window()
    rows = run.nav_between(*w) if w else []
    if len(rows) < 5:
        telemetry = section_ascent_telemetry(run)
        return '<h3><span class="n">3.6</span>Ascent</h3>' + telemetry if telemetry else ''
    h = ['<h3><span class="n">3.6</span>Ascent</h3>']
    qmax = max(rows, key=lambda d: num(d, 'q'))
    gmax = max(rows, key=lambda d: num(d, 'load'))
    last = rows[-1]
    h.append('<p>The flight data log has %d samples of the ascent. Maximum dynamic pressure <b>%.0f Pa (%.0f psf)</b> at MET %s (%.1f km, Mach %.2f); maximum load factor <b>%.2f g</b> at MET %s. At the end of the log of the ascent the vehicle was at %.0f km (%.0f nmi) with a velocity of %.0f m/s (%.0f ft/s), flight path angle %.1f deg.</p>' % (
        len(rows), num(qmax, 'q'), num(qmax, 'q') * 0.0208854, run.met(qmax['t']), num(qmax, 'alt') / 1000.0, num(qmax, 'mach'), num(gmax, 'load'), run.met(gmax['t']),
        num(last, 'alt') / 1000.0, num(last, 'alt') / NMI_M, num(last, 'vrel'), num(last, 'vrel') * FT_PER_M, num(last, 'gamma')))
    h.append(two_up(half(run, 'Altitude', [('Altitude, kft', NAVY, nav_series(rows, 'alt', FT_PER_M / 1000.0))], 'kft'),
                    half(run, 'Velocity relative to the ground', [('Velocity, kft/s', AMBER, nav_series(rows, 'vrel', FT_PER_M / 1000.0))], 'kft/s')))
    _Annex(run).append(two_up(xy_chart('Altitude over velocity', [('profile', NAVY, [(num(d, 'vrel') * FT_PER_M / 1000.0, num(d, 'alt') * FT_PER_M / 1000.0) for d in rows])], 'velocity, kft/s', 'altitude, kft'),
                        half(run, 'Dynamic pressure', [('q, psf', TEAL, nav_series(rows, 'q', 0.0208854))], 'psf')))
    h.append(chart(run, 'Load factor (force without gravity)', [('Load factor, g', NAVY, nav_series(rows, 'load'))], 'g', hlines=[(ASCENT_LOAD_LIMIT_G, 'ascent limit %.1f g' % ASCENT_LOAD_LIMIT_G, RED)]))
    over = [d for d in rows if num(d, 'load') > ASCENT_LOAD_LIMIT_G + 0.05]
    if over:
        h.append(assessment('The load factor exceeded the %.1f g limit of the ascent (peak %.2f g): the throttle did not hold it.' % (ASCENT_LOAD_LIMIT_G, max(num(d, 'load') for d in over))))
    else:
        h.append(assessment('The load factor stayed under the %.1f g limit of the ascent (peak %.2f g); the maximum dynamic pressure was %.0f psf.' % (ASCENT_LOAD_LIMIT_G, num(gmax, 'load'), num(qmax, 'q') * 0.0208854)))
    h.append(section_ascent_telemetry(run))
    return ''.join(h)


def section_orbit(run):
    rows = [d for d in run.nav if num(d, 'alt') > 140000.0 and (not run.ascent or d['t'] > run.ascent['t1'])]
    rows = [d for d in rows if num(d, 'apo') > 0.0]
    if len(rows) < 3:
        return ''
    h = ['<h3><span class="n">3.7</span>Orbit</h3>']
    bands = [(b['t0'], b['t1'], 'OMS burn', '#7a3b8c') for b in run.burns]
    first, last = rows[0], rows[-1]
    h.append('<p>The orbit at the first sample: apogee %.0f nmi by perigee %.0f nmi; at the last sample: %.0f by %.0f nmi. %d OMS burn%s %s in this time.</p>' % (
        num(first, 'apo') / NMI_M, num(first, 'per') / NMI_M, num(last, 'apo') / NMI_M, num(last, 'per') / NMI_M, len(run.burns), '' if len(run.burns) == 1 else 's', 'was' if len(run.burns) == 1 else 'were'))
    h.append(chart(run, 'Apogee and perigee altitude', [('Apogee, nmi', AMBER, [(d['t'], num(d, 'apo') / NMI_M) for d in rows]), ('Perigee, nmi', NAVY, [(d['t'], num(d, 'per') / NMI_M) for d in rows])], 'nmi', bands, y_zero=False))
    track = [(num(d, 'lon'), num(d, 'lat')) for d in rows]
    _Annex(run).append(track_chart('Ground track on orbit', track, [(track[0][0], track[0][1], 'first sample', GREEN), (track[-1][0], track[-1][1], 'last sample', RED)]))
    return ''.join(h)


def section_entry(run):
    w = run.entry_window()
    rows = run.nav_between(*w) if w else []
    if len(rows) < 5:
        return ''
    h = ['<h3><span class="n">3.8</span>Entry, approach and landing</h3>']
    guid = run.nav_between(*w) and [d for d in run.guid if w[0] <= d['t'] <= w[1]]
    peak_load = max(rows, key=lambda d: num(d, 'load'))
    peak_q = max(rows, key=lambda d: num(d, 'q'))
    h.append('<p>The flight data log has %d samples from the major mode %d (MET %s) to the end of the record. Peak load factor <b>%.2f g</b> at MET %s (Mach %.1f, %.0f kft); peak dynamic pressure %.0f psf at MET %s.</p>' % (
        len(rows), run.mms[[m['to'] // 100 in ENTRY_MM_STAGES for m in run.mms].index(True)]['to'], run.met(w[0]), num(peak_load, 'load'), run.met(peak_load['t']), num(peak_load, 'mach'), num(peak_load, 'alt') * FT_PER_M / 1000.0,
        num(peak_q, 'q') * 0.0208854, run.met(peak_q['t'])))
    mm_bands = []
    for i, m in enumerate(run.mms):
        if m['to'] // 100 in ENTRY_MM_STAGES:
            t1 = run.mms[i + 1]['t'] if i + 1 < len(run.mms) else w[1]
            mm_bands.append((m['t'], t1, 'MM %d' % m['to'], [STEEL, AMBER, TEAL][i % 3]))
    h.append(two_up(half(run, 'Altitude', [('Altitude, kft', NAVY, nav_series(rows, 'alt', FT_PER_M / 1000.0))], 'kft', mm_bands),
                    half(run, 'Velocity relative to the ground', [('Velocity, kft/s', AMBER, nav_series(rows, 'vrel', FT_PER_M / 1000.0))], 'kft/s', mm_bands)))
    _Annex(run).append(two_up(xy_chart('Altitude over velocity (entry corridor)', [('entry', NAVY, [(num(d, 'vrel') * FT_PER_M / 1000.0, num(d, 'alt') * FT_PER_M / 1000.0) for d in rows])], 'velocity, kft/s', 'altitude, kft'),
                        xy_chart('Altitude over Mach', [('entry', TEAL, [(num(d, 'mach'), num(d, 'alt') * FT_PER_M / 1000.0) for d in rows if num(d, 'mach') > 0.0])], 'Mach', 'altitude, kft')))
    alpha = [('Actual', NAVY, nav_series(rows, 'alpha'))]
    bank = [('Actual', NAVY, nav_series(rows, 'bank'))]
    if guid:
        alpha.append(('Commanded', AMBER, nav_series(guid, 'alpcmd')))
        bank.append(('Commanded', AMBER, nav_series(guid, 'rollcmd')))
    h.append(two_up(half(run, 'Angle of attack', alpha, 'deg', mm_bands, y_zero=False), half(run, 'Bank angle', bank, 'deg', mm_bands, y_zero=False)))
    h.append(two_up(half(run, 'Load factor (force without gravity)', [('Load factor, g', NAVY, nav_series(rows, 'load'))], 'g', mm_bands, hlines=[(ENTRY_LOAD_LIMIT_G, 'limit %.1f g' % ENTRY_LOAD_LIMIT_G, RED)]),
                    half(run, 'Dynamic pressure and equivalent airspeed', [('q, psf', TEAL, nav_series(rows, 'q', 0.0208854)), ('KEAS /10', AMBER, [(d['t'], keas(num(d, 'q')) / 10.0) for d in rows])], 'psf, kt/10', mm_bands)))
    rwy = [d for d in guid if 'y_ft' in d]
    if rwy:
        names = sorted({d.get('rwy', '') for d in rwy if d.get('rwy')})
        _Annex(run).append(two_up(half(run, 'Cross-range: distance from the runway centerline%s' % ((' (' + ', '.join(names) + ')') if names else ''), [('Y, ft', NAVY, nav_series(rwy, 'y_ft'))], 'ft', mm_bands, y_zero=False),
                        half(run, 'Along the runway: X in runway coordinates', [('X, kft', AMBER, nav_series(rwy, 'x_ft', 0.001))], 'kft', mm_bands, y_zero=False)))
    if guid:
        _Annex(run).append(two_up(half(run, 'Range to go (TAEM and approach)', [('Range, nmi', NAVY, nav_series([d for d in guid if num(d, 'trang') > 0.0], 'trang'))], 'nmi', mm_bands),
                        half(run, 'Energy over weight', [('E/W, kft', AMBER, nav_series([d for d in guid if num(d, 'eow') != 0.0], 'eow', 0.001))], 'kft', mm_bands, y_zero=False)))
    pts = [(num(d, 'lon'), num(d, 'lat')) for d in rows]
    marks = []
    if run.td is not None:
        name, dist = site_name(run.td['lat'], run.td['lon'])
        marks.append((run.td['lon'], run.td['lat'], 'ground contact' if run.td['reason'] else 'touchdown', RED))
        marks += [(lon, lat, nm.split(',')[0], STEEL) for nm, lat, lon in SITES if min(pts[0][0], pts[-1][0]) - 3 <= lon <= max(pts[0][0], pts[-1][0]) + 3 and min(p[1] for p in pts) - 3 <= lat <= max(p[1] for p in pts) + 3]
    h.append(track_chart('Ground track of the entry', pts, marks))
    over = [d for d in rows if num(d, 'load') > ENTRY_LOAD_LIMIT_G + 0.05]
    if over:
        h.append(assessment('The load factor was above the %.1f g limit of the entry (peak %.2f g).' % (ENTRY_LOAD_LIMIT_G, max(num(d, 'load') for d in over))))
    else:
        h.append(assessment('The load factor stayed under the %.1f g limit of the entry (peak %.2f g).' % (ENTRY_LOAD_LIMIT_G, num(peak_load, 'load'))))
    return ''.join(h)


def section_landing(run):
    td = run.td
    if td is None:
        return ''
    h = ['<h3><span class="n">3.9</span>Landing</h3>']
    name, dist = site_name(td['lat'], td['lon'])
    # the equivalent airspeed at the touchdown from the dynamic pressure of the last NAV sample before it
    before = [d for d in run.nav if d['t'] <= td['t']]
    keas_td = keas(num(before[-1], 'q')) if before else 0.0
    ke = 0.5 * td['mass'] * td['gs'] ** 2
    contact = 'Ground contact' if td['reason'] else 'Touchdown'
    rows = [('Site', esc(name) + ('' if dist <= SITE_MAX_DISTANCE_M else '')), (contact + ' at MET', '<span class="mono">%s</span>' % esc(run.met(td['t']))), ('Position', '%.4f, %.4f' % (td['lat'], td['lon'])),
            ('Ground speed', '%.0f kt (%.1f m/s)' % (td['gs'] * KT_PER_MS, td['gs'])), ('Equivalent airspeed', '%.0f kt' % keas_td), ('Sink rate', '%.1f ft/s (%.2f m/s)' % (td['sink'] * FT_PER_M, td['sink'])),
            ('Pitch / bank / heading', '%.1f / %.1f / %.1f deg' % (td['pitch'], td['bank'], td['heading'])), ('Landing mass', '%.0f kg (%.0f lb)' % (td['mass'], td['mass'] * KG2LB)),
            ('Kinetic energy to dissipate', '%.0f MJ' % (ke / 1.0e6)), ('Weight on wheels at first contact (NLG/LMG/RMG)', esc(td['wow']))]
    if td.get('x_ft') is not None:
        rows.insert(1, ('Runway', esc(td['rwy'].replace('_', ' ') or 'not known')))
        rows.insert(3, (contact + ' point in runway coordinates', 'X %.0f ft, Y %.0f ft (%.0f m along the runway axis, %.1f m %s of the centerline)' % (
            td['x_ft'], td['y_ft'], td['x_ft'] / FT_PER_M, abs(td['y_ft']) / FT_PER_M, 'right' if td['y_ft'] > 0 else 'left') + ' [E: Y positive to the right]'))
    if run.stop is not None:
        rows.append(('Wheel stop', '%s after the touchdown, rollout %s' % (hms(run.stop['t'] - td['t']), esc(run.rollout_text()))))
        rows.append(('Mean deceleration', '%.2f m/s2 (%.3f g)' % (td['gs'] / max(run.stop['t'] - td['t'], 1e-6), td['gs'] / max(run.stop['t'] - td['t'], 1e-6) / 9.80665)))
    elif not td['reason']:
        rows.append(('Wheel stop', 'not reached in the record'))
    if td['reason']:
        rows.append(('Contact classification', esc(td['reason'].replace('_', ' '))))
    h.append(table(['Item', 'Value'], rows))
    # the rollout: the ground speed after the touchdown
    roll = [d for d in run.nav if d['t'] >= td['t'] - 20.0 and (run.stop is None or d['t'] <= run.stop['t'] + 5.0)]
    if len(roll) >= 3:
        _Annex(run).append(chart(run, 'Ground speed on the approach and after contact', [('Ground speed, kt', NAVY, [(d['t'], num(d, 'vgnd') * KT_PER_MS) for d in roll])], 'kt', [(td['t'], td['t'] + 0.5, contact.lower(), RED)]))
    notes = []
    if td['reason']:
        notes.append('Ground contact outside landing criteria: %s.' % td['reason'].replace('_', ' '))
    if td['sink'] * FT_PER_M > TOUCHDOWN_SINK_LIMIT_FT_S:
        notes.append('The sink rate at the touchdown (%.1f ft/s) is above the %.0f ft/s limit of a normal landing.' % (td['sink'] * FT_PER_M, TOUCHDOWN_SINK_LIMIT_FT_S))
    if keas_td and not (170.0 <= keas_td <= 230.0):
        notes.append('The equivalent airspeed at the touchdown (%.0f kt) is outside the 170-230 kt of a normal Shuttle landing.' % keas_td)
    h.append(assessment(' '.join(notes) if notes else 'The touchdown speed and the sink rate are in the range of a normal Shuttle landing (about 185-205 kt, under 9 ft/s [E]).'))
    return ''.join(h)


def section_messages(run):
    if not (run.mms or run.msgs or run.alarms or run.authority):
        return ''
    h = ['<h3><span class="n">3.10</span>Major modes, caution and warning</h3>']
    if run.mms:
        h.append(table(['MET', 'Major mode', 'Stage'], [('<span class="mono">%s</span>' % esc(run.met(m['t'])), ('%d to %d' % (m['frm'], m['to'])) if m['frm'] else ('%d (at the beginning of the record)' % m['to']), esc(m['stage'].replace('-', ' '))) for m in run.mms]))
    if run.authority:
        h.append(table(['MET', 'BFS engaged', 'BFS tracking', 'Flight command authority'], [('<span class="mono">%s</span>' % esc(run.met(a['t'])), 'Yes' if a['engaged'] else 'No', 'Yes' if a['tracking'] else 'No', 'PASS=%d BFS=%d' % (a['pass_command'], a['bfs_command'])) for a in run.authority]))
    items = sorted([(m['t'], 'Message class %d' % m['cls'], m['text']) for m in run.msgs] + [(a['t'], 'Alarm', {'PRI': 'Master alarm (primary C/W)', 'BU': 'Backup C/W alarm', 'SM': 'SM ALERT tone'}.get(a['kind'], a['kind'])) for a in run.alarms])
    if items:
        shown = items[:MESSAGES_STANDARD_MAX]
        h.append(table(['MET', 'Kind', 'Text'], [('<span class="mono">%s</span>' % esc(run.met(t)), esc(k), esc(x)) for t, k, x in shown]))
        if len(shown) < len(items):
            h.append('<p>%d more messages and alarms are in Appendix A.</p>' % (len(items) - len(shown)))
    return ''.join(h)


def section_anomalies(run):
    if not run.anomalies:
        return '<p>The logs show no anomalies by the rules of the report generator (alarms of the caution and warning system, loss of a fuel cell or an APU, overheating, undervoltage, excessive rotation rate, propellant loss without a command).</p>'
    rows = []
    for a in run.anomalies:
        dur = (' (%.1f s)' % (a['t1'] - a['t'])) if a['t1'] is not None else ''
        rows.append(('<b>IFA-%02d</b>' % a['no'], '<span class="mono">%s</span>%s' % (esc(run.met(a['t'])), esc(dur)), tag(a['system']), '<span class="sev-%s">%s</span>' % (a['severity'], a['severity']),
                     '<b>%s</b><br>%s' % (esc(a['title']), esc(a['description']))))
    out = [table(['No.', 'MET', 'System', 'Severity', 'Title and description'], rows)]
    out.append('<p>Severity: <span class="sev-Major">Major</span> — loss of a function or a unit, or a limit of the vehicle exceeded; <span class="sev-Moderate">Moderate</span> — loads dropped out or a limit was approached; <span class="sev-Minor">Minor</span> — annunciation without a loss. The causes of each situation are in section 5.</p>')
    return ''.join(out)


def section_offnominal(run):
    """Each off-nominal situation with the probable causes that the logs support, the causes that they do not show, and what the crew did."""
    if not run.anomalies:
        return '<p>No off-nominal situation was found, so there are no causes to name.</p>'
    h = ['<p>For every anomaly of section 4 the causes that are usual for it are checked against the logs around its time (the %.0f s before it). A cause is marked <span class="v-ok">supported</span> when the logs show it and <span class="cond">not seen</span> when they do not; a cause that the log cannot show (the wind, for instance) says so. This is a probable cause from the record of the simulation, not a finding of an investigation.</p>' % CAUSE_LOOKBACK_S]
    for a in run.anomalies:
        dur = (', lasted %.1f s' % (a['t1'] - a['t'])) if a['t1'] is not None else ''
        h.append('<div class="offnom"><h4><span class="sev-%s">IFA-%02d</span> %s</h4><div class="cond">%s · MET %s%s · %s</div><p>%s</p>' % (a['severity'], a['no'], esc(a['title']), esc(a['system']), esc(run.met(a['t'])), esc(dur), esc(a['severity']), esc(a['description'])))
        causes = a['causes']
        if causes:
            rows = [('<span class="%s">%s</span>' % ('v-ok' if c['supported'] else 'cond', 'supported' if c['supported'] else 'not seen'), esc(c['cause']), esc(c['evidence'])) for c in causes]
            h.append(table(['Logs', 'Possible cause', 'What the logs show'], rows, classes=['nw', '', '']))
            if not any(c['supported'] for c in causes):
                h.append('<p>None of the usual causes is visible in the logs of this run: the cause is to be found outside them (a failure set in the scenario, a model limit, or an input that the logs do not record).</p>')
        else:
            h.append('<p>No cause analysis is defined for this kind of situation: <b>%s</b></p>' % esc(a['cause'] or 'to be determined from the logs.'))
        if a['recovery']:
            h.append('<p><b>Crew action:</b> %s</p>' % esc(a['recovery']))
        h.append('</div>')
    return ''.join(h)


def scenario_levels(run):
    def levels(path):
        out = {}
        with io.open(path, encoding='utf-8', errors='replace') as f:
            inside = False
            for ln in f:
                if ln.startswith(run.vessel + ':'):
                    inside = True
                elif inside and ln.strip() == 'END':
                    break
                elif inside and ln.strip().startswith('PRPLEVEL'):
                    for tok in ln.split()[1:]:
                        if ':' in tok:
                            a, b = tok.split(':', 1)
                            out[int(a)] = float(b)
        return out
    if run.scn_before and run.scn_after:
        return levels(run.scn_before), levels(run.scn_after)
    return None


def describe(run_info):
    """One line about a run for --list: what the logs say in their LOAD and END lines (only those lines are read)."""
    loads, ends, mission = 0, [], ''
    first_real = ''
    for path in run_info['files'].values():
        n = 0
        with io.open(path, encoding='utf-8', errors='replace') as f:
            for ln in f:
                if ln.startswith('BEGIN '):
                    n += 1
                    d = kv(ln)
                    if not mission and d.get('mission') not in (None, 'none'):
                        mission = d['mission']
                    if not first_real and d.get('real'):
                        first_real = d['real']
                elif ln.startswith('END '):
                    ends.append(num(kv(ln), 'met'))
        loads = max(loads, n)
    return mission, loads, (max(ends) if ends else None), first_real


def make_report(run_info, vessel, args, mission_arg, assumed_mission_ok=True):
    """Builds the report of a run: @return (html text, run)."""
    run = Run(vessel, run_info, args.before, args.after)
    mission, assumed = mission_arg or run.mission_in_log, False
    for scn in (args.after, args.before):
        if not mission and scn:
            mission = scenario_mission(scn)
    if not mission and assumed_mission_ok:
        mission = scenario_mission(os.path.join(ORBITER, 'Scenarios', '(Current state).scn'))
        info = mission_info(mission) if mission else None
        if info and info['vehicle'] and not info['vehicle'].startswith(vessel):
            mission = ''  # the last saved scenario is of another orbiter: it is not the mission of this run
        assumed = bool(mission)
    return build_html(run, mission, assumed, scenario_levels(run)), run


def write_pdf(base):
    base = os.path.abspath(base)  # Edge makes no pdf for a relative path
    # an own profile: with the profile in use by a running Edge the command is handed over to it and no pdf is made
    profile = tempfile.mkdtemp(prefix='ssv_report_edge_')
    before = os.path.getmtime(base + '.pdf') if os.path.exists(base + '.pdf') else 0.0
    subprocess.run([EDGE, '--headless=new', '--disable-gpu', '--no-pdf-header-footer', '--user-data-dir=' + profile, '--print-to-pdf=' + base + '.pdf',
                    'file:///' + (base + '.html').replace('\\', '/')], check=True, timeout=180,
                   creationflags=subprocess.IDLE_PRIORITY_CLASS | subprocess.CREATE_NO_WINDOW)  # the lowest priority: the pdf must not slow the PC down
    # Edge may return before the file is written
    for _ in range(PDF_WAIT_S * 2):
        if os.path.exists(base + '.pdf') and os.path.getmtime(base + '.pdf') > before:
            break
        time.sleep(0.5)
    shutil.rmtree(profile, ignore_errors=True)
    return os.path.exists(base + '.pdf') and os.path.getmtime(base + '.pdf') > before


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--logs', default=DEFAULT_LOGS)
    ap.add_argument('--vessel', default='')
    ap.add_argument('--session', default='latest', help='the identifier of a run (the beginning of it is enough) or latest')
    ap.add_argument('--mission', default='')
    ap.add_argument('--before', default='')
    ap.add_argument('--after', default='')
    ap.add_argument('--out', default='', help='the folder of the report (default: the folder of the run, or <logs>/reports for the runs of the older builds)')
    ap.add_argument('--pdf', action='store_true')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--quiet', action='store_true', help='no text on the screen (the game starts the program with it)')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    found = scan(a.logs)
    vessels = [a.vessel] if a.vessel else sorted(found)
    cands = [(r['mtime'], v, r) for v in vessels for r in found.get(v, [])]
    if a.list:
        for _, vessel, r in sorted(cands, key=lambda c: c[0]):
            mission, loads, end, real = describe(r)
            print('%-14s %-9s %-9s %-7s %s  %s' % (r['id'], vessel, mission or '-', ('%d load%s' % (loads, '' if loads == 1 else 's')) if not r['legacy'] else 'legacy',
                                                  ('last MET ' + met_str(end)) if end is not None else '', ', '.join('%s %d KB' % (k, os.path.getsize(v) // 1024) for k, v in sorted(r['files'].items()))))
        return 0
    if a.session != 'latest':
        cands = [c for c in cands if c[2]['id'].upper().startswith(a.session.upper())]
    if not cands:
        print('no run found in %s' % a.logs)
        return 1
    cands.sort(key=lambda c: c[0])
    _, vessel, run_info = cands[-1]
    text, run = make_report(run_info, vessel, a, a.mission)
    folder = a.out or (os.path.join(a.logs, 'reports') if run_info['legacy'] else os.path.dirname(next(iter(run_info['files'].values()))))
    os.makedirs(folder, exist_ok=True)
    # one report per run (and vessel): a later report of the same run replaces it
    base = os.path.join(folder, ('%s_%s_debrief' % (vessel, run_info['id'])) if run_info['legacy'] else '%s_debrief' % vessel)
    events_name = os.path.basename(base) + '_events.html'
    with io.open(base + '.html', 'w', encoding='utf-8', newline='\n') as f:
        f.write(text.replace(EVENTS_PLACEHOLDER, events_name))
    if run.detail != 'brief' and run.events:
        with io.open(base + '_events.html', 'w', encoding='utf-8', newline='\n') as f:
            f.write(events_html(run, '%s: complete log of events' % (run.vessel,), 'SSV-EV-%s-%s' % (run.vessel.upper(), run.session['id']), os.path.basename(base) + '.html'))
    say = (lambda *args: None) if a.quiet else print
    say(base + '.html')
    if a.pdf:
        if not os.path.exists(EDGE):
            say('Edge is not installed: only the html is made')
        elif not write_pdf(base):
            say('Edge made no pdf')
            return 1
        else:
            say(base + '.pdf')
    return 0


def self_test():
    """Checks the parts of the report that do not depend on a flight: the parts of a run, the rollbacks, the stitching of the times, the start in the middle of the flight."""
    import contextlib
    root = tempfile.mkdtemp(prefix='ssv_report_test_')
    ok = True

    def check(cond, text):
        nonlocal ok
        if not cond:
            print('FAIL: ' + text)
            ok = False

    def put(path, lines):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with io.open(path, 'w', encoding='utf-8', newline='\n') as f:
            f.write('\n'.join(lines) + '\n')

    rid = 'A1B2C3D4E5F6'
    rot = os.path.join(root, rid, 'Discovery_rot.log')
    # part 1: the time of the simulation 0..300 is MET -540..-240; the player ends there. Part 2 continues (loads the save of the end: simt 0 is MET -240).
    # Part 3 loads an earlier state (MET -400): a rollback, and what part 1 and 2 did after MET -400 is left out.
    lines = ['# comment', 'BEGIN run=%s vessel=Discovery mission=STS-31 new=1 simt=0.00 mjd=1.0 met=-540.0 mm=101 stage=ascent mass=2044721 real=2026-11-11T10:00:00' % rid]
    lines += ['ROT simt=%.2f acc=1.0 mass=2044721' % t for t in (10, 100, 300)]
    lines += ['END simt=300.00 mjd=1.0 met=-240.0']
    lines += ['BEGIN run=%s vessel=Discovery mission=STS-31 new=0 simt=0.00 mjd=1.0 met=-240.0 mm=101 stage=ascent mass=2044721 real=2026-11-11T11:00:00' % rid]
    lines += ['ROT simt=%.2f acc=1.0 mass=2000000' % t for t in (50, 100)]
    lines += ['END simt=100.00 mjd=1.0 met=-140.0']
    lines += ['BEGIN run=%s vessel=Discovery mission=STS-31 new=0 simt=0.00 mjd=1.0 met=-400.0 mm=101 stage=ascent mass=2044721 real=2026-11-11T12:00:00' % rid]
    lines += ['ROT simt=%.2f acc=1.0 mass=2044000' % t for t in (20, 40)]
    put(rot, lines)
    ls, loads, rollbacks = load_log(rot)
    times = [float(re.search(r'simt=(-?[0-9.]+)', ln).group(1)) for ln in ls]
    check(len(loads) == 3, 'three loads, got %d' % len(loads))
    check(len(rollbacks) == 1 and abs(rollbacks[0]['to_t'] + 400.0) < 1e-6 and abs(rollbacks[0]['from_t'] + 140.0) < 1e-6, 'one rollback from -140 to -400, got %r' % rollbacks)
    check(times == sorted(times), 'the times are in order: %r' % times)
    # part 1 gives MET -530, -440 and -240, part 2 -190 and -140; the rollback to -400 leaves out what is at -400 or later; part 3 gives -380 and -360
    check(times == [-530.0, -440.0, -380.0, -360.0], 'the path that was flown last: %r' % times)
    # a log that begins on the pad: the MET is 0 until the liftoff, the lines after it have the MET; the times before the liftoff are counted back (negative), and the DAP log that begins later agrees
    pad = os.path.join(root, 'E1B2C3D4E5F6', 'Discovery_rot.log')
    put(pad, ['BEGIN run=E1B2C3D4E5F6 new=1 simt=0.00 met=0.0 real=2026-11-11T10:00:00', 'ROT simt=100.00 mass=1', 'ROT simt=600.00 mass=1', 'NAV simt=700.00 met=160.0 alt=1', 'END simt=800.00 met=260.0'])
    ls3, loads3, _ = load_log(pad)
    times3 = [float(re.search(r'simt=(-?[0-9.]+)', ln).group(1)) for ln in ls3]
    check(times3 == [-440.0, 60.0, 160.0], 'the pad part is counted back from the MET of its later lines: %r' % times3)
    check(abs(loads3[0]['met_t'] + 540.0) < 1e-6, 'the MET of the BEGIN of the pad part is -540, got %r' % loads3[0]['met_t'])
    # With NAV mode changes, gaps in sampled mass and the ET release cannot
    # replace the full ascent with just its last segment or fake payload events.
    ascent_dir = os.path.join(root, 'STS1-regression')
    ascent_rot = os.path.join(ascent_dir, 'Columbia_rot.log')
    ascent_nav = os.path.join(ascent_dir, 'Columbia_nav.log')
    put(ascent_rot, ['ROT simt=%d mass=%d' % (t, mass) for t, mass in
                     ((-20, 2000000), (0, 1990000), (120, 1000000), (128, 700000),
                      (300, 400000), (525, 150000), (536, 150000), (544, 100000), (600, 100000))])
    put(ascent_nav, ['MM simt=0.04 met=0.0 from=101 to=102 stage=ascent',
                     'MM simt=128.71 met=128.6 from=102 to=103 stage=ascent',
                     'MM simt=543.26 met=543.2 from=103 to=104 stage=ascent'])
    regression = Run('Columbia', {'id': 'STS1-regression', 'files': {'rot': ascent_rot, 'nav': ascent_nav}}, '', '')
    check(regression.ascent is not None and abs(regression.ascent['dur'] - 543.22) < 0.01 and not regression.payload_steps,
          'MM transitions bound ascent and exclude staging from payload steps')
    # The full acceptance dataset is local and is not redistributed with the repository.
    ascent_telemetry = os.path.join(ascent_dir, 'Columbia_ascent_telemetry.log')
    put(ascent_telemetry, [
        'ASC simt=10.5 met=10.5 gpc=5 mm=103 clock_met=15.5 can=1 sample_valid=1 history_ready=1 sample_met=15.0 pred1_horizon_s=30 pred1_v_fps=2040 pred1_h_ft=3090 pred1_visible=1 pred2_horizon_s=60 pred2_v_fps=4000 pred2_h_ft=5000 pred2_visible=0 tgo_valid=1 tgo_s=34.0',
        'ASC simt=11.0 met=11.0 gpc=5 mm=103 clock_met=16.0 can=1 sample_valid=1 history_ready=1 sample_met=15.0 pred1_horizon_s=30 pred1_v_fps=2040 pred1_h_ft=3090 pred1_visible=1 pred2_horizon_s=60 pred2_v_fps=4000 pred2_h_ft=5000 pred2_visible=0 tgo_valid=1 tgo_s=34.0',
        'ASC_TRUTH simt=39.5 met=39.5 mm=103 vi_fps=1980 alt_ft=2980',
        'ASC_TRUTH simt=40.5 met=40.5 mm=103 vi_fps=2020 alt_ft=3020',
        'ASC_EVENT simt=45.0 met=45.0 gpc=5 kind=MECO_STATE can=1 cmd=1 confirmed=0 init=0',
        'ASC_EVENT simt=46.0 met=46.0 kind=SSME_ZERO levels_pct=0,0,0',
        'ASC_TRUTH simt=46.5 met=46.5 mm=103 vi_fps=25000 alt_ft=300000 radius_m=6400000 fpa_deg=0.5 apsides_valid=1 apo_m=500000 per_m=100000'])
    guidance = Run('Columbia', {'id': 'ascent-telemetry', 'files': {'nav': ascent_telemetry}}, '', '')
    groups, tgo = guidance.ascent_prediction_diagnostics()
    check(groups[('5', '103', 30)]['v'] == [40.0] and groups[('5', '103', 30)]['h'] == [90.0],
          'distinct predictor epoch, BFS clock offset, and interpolation of physical truth')
    check(groups[('5', '103', 60)]['hidden'] == 1 and groups[('5', '103', 60)]['skipped'] == 1,
          'hidden marker whose horizon crosses cutoff is excluded from error statistics')
    check(tgo['5'] == [0.5, 0.0] and 'First physical sample after zero thrust' in section_ascent_telemetry(guidance),
          'TGO checked against command, physical tailoff reported separately')
    acceptance_dir = os.environ.get('SSV_STS1_REGRESSION_DIR')
    if acceptance_dir:
        files = {k: os.path.join(acceptance_dir, 'Columbia_' + k + '.log') for k in ('rot', 'nav', 'dap', 'hyd', 'eps', 'rcs', 'oms')}
        check(all(os.path.isfile(path) for path in files.values()), 'complete STS-1 acceptance dataset')
        if all(os.path.isfile(path) for path in files.values()):
            acceptance = Run('Columbia', {'id': 'B0F73305DE98', 'files': files}, '', '')
            check(acceptance.ascent is not None and abs(acceptance.ascent['t0'] - 0.04) < 0.1 and
                  abs(acceptance.ascent['dur'] - 543.22) < 0.2 and not acceptance.payload_steps,
                  'STS-1: liftoff at MET zero, full ascent and no false payload events')
            check(acceptance.rcs_sampled is not None and acceptance.rcs_sampled['np'] == 6893 and
                  acceptance.rcs_sampled['nv'] == 2400 and abs(acceptance.rcs_sampled['kg'] - 142.3) < 0.1,
                  'STS-1: sampled tank depletion and firings match the RCS log')
            check(len(acceptance.burns) == 2 and all(b.get('fuel_source') == 'OMS tanks' for b in acceptance.burns) and
                  abs(acceptance.burns[0]['t0'] - 641.21) < 0.2 and abs(acceptance.burns[1]['t0'] - 2654.71) < 0.2,
                  'B0F73305DE98: both actual ignition events and measured tank fuel')
    current_dir = os.environ.get('SSV_STS1_AA_REGRESSION_DIR')
    if current_dir:
        files = {k: os.path.join(current_dir, 'Columbia_' + k + '.log') for k in ('rot', 'nav', 'dap', 'hyd', 'eps', 'rcs', 'oms')}
        check(all(os.path.isfile(path) for path in files.values()), 'complete AA080FB07295 acceptance dataset')
        if all(os.path.isfile(path) for path in files.values()):
            acceptance = Run('Columbia', {'id': 'AA080FB07295', 'files': files}, '', '')
            check(len(acceptance.burns) == 2 and all(b.get('fuel_source') == 'OMS tanks' for b in acceptance.burns) and
                  abs(acceptance.burns[0]['t0'] - 641.412) < 0.1 and abs(acceptance.burns[1]['t0'] - 2649.401) < 0.1 and
                  abs(acceptance.burns[0]['dm'] - 1682.4) < 0.2 and abs(acceptance.burns[1]['dm'] - 1334.3) < 0.2 and
                  not any(a['system'] == 'OMS' for a in acceptance.anomalies),
                  'AA080FB07295: exactly two actual OMS burns, no fabricated OMS anomaly')
            check(any(sg.get('kind') == 'unclassified' and 1650 < sg['t0'] < 1670 for sg in acceptance.segments),
                  'AA080FB07295: unexplained vehicle mass loss remains visible without labeling it an OMS burn')
    # Synthetic true ignition, false mass-only burn and a real isolated tank leak.
    oms_path = os.path.join(ascent_dir, 'test_oms.log')
    rcs_path = os.path.join(ascent_dir, 'test_rcs.log')
    rot_path = os.path.join(ascent_dir, 'test_oms_rot.log')
    put(oms_path, ['EVENT simt=100.00 op=IGNITION_DETECTED thr_l=1 thr_r=1',
                   *['OMS simt=%d thr_l=1 thr_r=1' % t for t in range(100, 130)],
                   'EVENT simt=130.00 op=CUTOFF', *['OMS simt=%d thr_l=0 thr_r=0' % t for t in range(130, 411)]])
    put(rcs_path, ['RCS simt=%d loms=%.1f roms=%.1f omsrcs_l=0 omsrcs_r=0' % (t, l, r) for t,l,r in
                   [(90,1000,1000),(160,739,739),(190,739,739),(340,739,739),(350,739,739),(410,709,739)]])
    put(rot_path, ['ROT simt=%d mass=%.1f' % (t, 100000-max(0,min(t-100,30))*17.4-max(0,min(t-200,130))*8) for t in range(90,411)])
    measured = Run('Columbia', {'id': 'oms-evidence', 'files': {'oms': oms_path, 'rcs': rcs_path, 'rot': rot_path}}, '', '')
    check(len(measured.burns) == 1 and measured.burns[0]['t0'] == 100 and measured.burns[0]['dur'] == 30 and
          abs(measured.burns[0]['dm'] - 522) < 0.001, 'actual ignition/cutoff and separate tank measurements take priority')
    check(any(x.get('kind') == 'unclassified' and x['t0'] == 200 for x in measured.segments), 'mass-only loss is not an OMS burn')
    check(any(a['title'] == 'OMS tank depletion without engine thrust' for a in measured.anomalies), 'true unexplained OMS tank depletion is reported')
    put(oms_path, ['EVENT simt=100 op=IGNITION_DETECTED thr_l=1 thr_r=1', 'OMS simt=101 thr_l=1 thr_r=1',
                   'EVENT simt=102 op=CUTOFF', 'OMS simt=102 thr_l=1 thr_r=1', 'OMS simt=103 thr_l=0 thr_r=0'])
    tail = Run('Columbia', {'id': 'oms-cutoff-tail', 'files': {'oms': oms_path}}, '', '')
    check(len(tail.burns) == 1 and tail.burns[0]['t1'] == 102 and not tail.burns[0]['dv_known'],
          'cutoff tail does not start a second burn and missing mass does not imply zero delta-V')
    put(oms_path, ['BEGIN simt=0 met=100 new=1', 'END simt=50 met=150',
                   'BEGIN simt=0 met=150 new=0', 'END simt=50 met=200',
                   'BEGIN simt=0 met=120 new=0', 'EVENT simt=20 op=IGNITION_DETECTED thr_l=1 thr_r=1',
                   *['OMS simt=%d thr_l=1 thr_r=1' % t for t in range(20,40)], 'EVENT simt=40 op=CUTOFF', 'END simt=50 met=170'])
    rollback_burn = Run('Columbia', {'id': 'oms-rollback', 'files': {'oms': oms_path}}, '', '')
    check(len(rollback_burn.burns) == 1 and rollback_burn.burns[0]['t0'] == 140 and rollback_burn.burns[0]['t1'] == 160,
          'discarded load boundary must not split a burn in the surviving trajectory')
    reset_path = os.path.join(ascent_dir, 'Columbia_rcs.log')
    put(reset_path, ['BEGIN simt=0.0 met=100.0 new=1',
                     'RCS simt=0.0 met=100.0 frcs=10 lrcs=10 rrcs=10 n_p=0 n_v=0',
                     'RCS simt=60.0 met=160.0 frcs=9 lrcs=10 rrcs=10 n_p=4 n_v=1',
                     'BEGIN simt=0.0 met=170.0 new=0',
                     'RCS simt=60.0 met=230.0 frcs=8 lrcs=10 rrcs=10 n_p=8 n_v=2'])
    reset_run = Run('Columbia', {'id': 'rcs-reset', 'files': {'rcs': reset_path}}, '', '')
    check(reset_run.rcs_sampled is not None and reset_run.rcs_sampled['np'] == 12 and reset_run.rcs_sampled['nv'] == 3 and
          reset_run.rcs_sampled['oms_kg'] is None, 'RCS counter reset with no orbit DAP record and missing OMS fields')
    # a crash: no END in the part before; a load only a little before the last line is not a rollback, a load far before it is
    crash = os.path.join(root, 'B1B2C3D4E5F6', 'Discovery_rot.log')
    put(crash, ['BEGIN run=B1B2C3D4E5F6 new=1 simt=0.00 met=0.0 real=2026-11-11T10:00:00', 'ROT simt=100.00 mass=1', 'BEGIN run=B1B2C3D4E5F6 new=0 simt=0.00 met=80.0 real=2026-11-11T10:10:00',
                'ROT simt=10.00 mass=1', 'BEGIN run=B1B2C3D4E5F6 new=0 simt=0.00 met=20.0 real=2026-11-11T10:20:00'])
    _, l2, rb2 = load_log(crash)
    check(len(rb2) == 1 and abs(rb2[0]['to_t'] - 20.0) < 1e-6, 'without END: 80 after 100 is not a rollback, 20 after 90 is: %r' % rb2)
    # an old log (no LOAD): the times are kept
    old = os.path.join(root, 'Discovery_rot_20261101_160428.log')
    put(old, ['ROT simt=5.00 mass=1', 'ROT simt=10.00 mass=1'])
    ol, oloads, orb = load_log(old)
    check(len(ol) == 2 and not oloads and not orb and 'simt=10.00' in ol[1], 'old log kept as it is')
    # the runs of a folder: the folder of a run, and the flat files of the older builds
    found = scan(root)
    ids = sorted(r['id'] for r in found.get('Discovery', []))
    check(ids == sorted([rid, 'B1B2C3D4E5F6', 'E1B2C3D4E5F6', '20261101_160428']), 'runs found: %r' % ids)
    check(any(r['id'] == rid and not r['legacy'] for r in found['Discovery']) and any(r['legacy'] for r in found['Discovery']), 'legacy flag')
    # the whole report of a run whose record begins late (on orbit): the placeholder is there, and the sessions and the rollback are in the report
    run_dir = os.path.join(root, 'C1B2C3D4E5F6')
    t = 0.0
    put(os.path.join(run_dir, 'Discovery_rot.log'), ['BEGIN run=C1B2C3D4E5F6 vessel=Discovery mission=STS-31 new=1 simt=0.00 mjd=1.0 met=20000.0 mm=201 stage=on-orbit mass=106000 real=2026-11-11T10:00:00']
        + ['ROT simt=%d acc=1.0 w=0,0,0 mass=%d pmi=1,1,1 cog=0,0,0' % (t, 106000 if t < 100 else 95122) for t in range(0, 600, 10)] + ['END simt=600.00 mjd=1.0 met=20600.0',
           'BEGIN run=C1B2C3D4E5F6 vessel=Discovery mission=STS-31 new=0 simt=0.00 mjd=1.0 met=20300.0 mm=201 stage=on-orbit mass=106000 real=2026-11-11T11:00:00']
        + ['ROT simt=%d acc=1.0 w=0,0,0 mass=95122 pmi=1,1,1 cog=0,0,0' % t for t in range(0, 300, 10)])
    # the log of the flight: an entry that ends on the runway of Kennedy
    nav = ['BEGIN run=C1B2C3D4E5F6 vessel=Discovery mission=STS-31 new=1 simt=0.00 met=20000.0 mm=304 stage=deorbit-entry mass=100000 real=2026-11-11T10:00:00',
           'MM simt=0.00 met=20000.0 acc=1.0 from=0 to=304 stage=deorbit-entry']
    for i in range(8):
        nav.append('NAV simt=%d.00 met=%d.0 acc=1.0 mm=304 lat=28.7 lon=-80.8 alt=%d vrel=%d vgnd=%d mach=1.0 q=%d alpha=10.0 slip=0.0 bank=0.0 pitch=5.0 heading=330.0 gamma=-3.0 vz=-20.0 load=%.2f mass=100000 apo=0 per=0' % (
            10 * i, 20000 + 10 * i, 9000 - 1000 * i, 300 - 25 * i, 300 - 25 * i, 5000 - 500 * i, 1.0 + 0.1 * i))
    nav += ['PAYLOAD simt=20.00 met=20020.0 op=attach latch=RMS name=HST mass=10878', 'ARM simt=30.00 met=20030.0 sy=1.0 sp=2.0 ep=3.0 wp=4.0 wy=5.0 wr=6.0 payload=HST', 'ARM simt=40.00 met=20040.0 sy=2.0 sp=3.0 ep=4.0 wp=5.0 wy=6.0 wr=7.0 payload=HST',
            'PAYLOAD simt=70.00 met=20070.0 op=release latch=RMS name=HST mass=10878']
    nav += ['TOUCHDOWN simt=80.00 met=20080.0 lat=28.62100 lon=-80.69200 heading=330.0 pitch=-1.5 bank=0.3 gs=96.0 tas=96.0 sink=1.3 mass=100000 wow=011 rwy=KSC_15 x_ft=2000.0 y_ft=-12.0',
            'STOP simt=170.00 met=20170.0 lat=28.60800 lon=-80.68400 heading=330.0 mass=100000 x_ft=7500.0 y_ft=-8.0', 'END simt=170.00 met=20170.0']
    put(os.path.join(run_dir, 'Discovery_nav.log'), nav)
    found = scan(root)
    info = next(r for r in found['Discovery'] if r['id'] == 'C1B2C3D4E5F6')

    class Args:
        before = after = ''
    text, run = make_report(info, 'Discovery', Args, '', assumed_mission_ok=False)
    check(run.mission_in_log == 'STS-31', 'the mission is the one of the log')
    check(run.td is not None and run.stop is not None and run.entry_t == 20000.0, 'the touchdown, the stop and the beginning of the entry are found')
    check(run.td is not None and site_name(run.td['lat'], run.td['lon'])[0].startswith('Kennedy'), 'the site of the touchdown is Kennedy')
    check(1000.0 < distance_m(run.td['lat'], run.td['lon'], run.stop['lat'], run.stop['lon']) < 2500.0, 'the rollout is about 1.6 km')
    check(abs(distance_m(0.0, 0.0, 0.0, 1.0) - 111195.0) < 100.0, 'one degree of the equator is 111 km')
    check(abs(keas(0.5 * 1.225 * 100.0 ** 2) - 100.0 * KT_PER_MS) < 1e-6, 'the equivalent airspeed of a dynamic pressure')
    check('Entry, approach and landing' in text and 'Kennedy Space Center' in text, 'the entry and the landing are in the report')
    check(len(run.payload_steps) == 1 and abs(run.payload_steps[0]['dm'] - 10878.0) < 1.0 and run.ascent is None, 'the Hubble is let go: a step of 10878 kg, which is not the ascent')
    check('Deploy the Hubble Space Telescope' in text and '>Done<' in text, 'the objective of the mission is done by the arm (the log of the latches)')
    check(len(run.payload_ops) == 2 and len(run.arm) == 2 and 'the steps against the real flight' in text and 'held by the arm for' in text, 'the page of the mission has the steps and the time the arm held the payload')
    check(not [e for e in run.events if e.get('src') == 'mass'], 'the step of the mass is not shown twice when the latches wrote the operation')
    # an alarm that is on and off at every step is one line of the complete log, and the other events stay
    chatter = [{'t': 100.0 + 0.01 * i, 'system': 'EPS', 'text': 'MAIN BUS UNDERVOLTS C/W %s (MNA %.2f V)' % ('ON' if i % 2 == 0 else 'OFF', 10.0 + (i % 7))} for i in range(200)]
    other = [{'t': 50.0, 'system': 'MM', 'text': 'Major mode 201'}, {'t': 300.0, 'system': 'EPS', 'text': 'SWITCH MN BUS TIE A ON'}, {'t': 301.0, 'system': 'EPS', 'text': 'SWITCH MN BUS TIE A ON'}]
    fake = types.SimpleNamespace(events=other + chatter, detail='full', met=lambda tt: 'T%.2f' % tt, t_begin=lambda: 0.0)
    rows_c, n_c, joined_c = event_rows(fake)
    check(n_c == 203 and len(rows_c) == 4 and joined_c == 198, 'the chatter of 200 events is two lines (on and off) with the count, the other events are kept: %d lines' % len(rows_c))
    check(sum('repeated 100 times' in r[2] for r in rows_c) == 2 and [r[2] for r in rows_c].count('SWITCH MN BUS TIE A ON') == 1, 'the count of the repeats is in the line; a repeated line outside a burst is shown once')
    fake.detail = 'brief'
    check(event_rows(fake) == ([], 0, 0), 'the brief report has no log of the events')
    check('Touchdown point in runway coordinates' in text and 'KSC 15' in text and 'left of the centerline' in text, 'the point on the runway is in the report')
    check(abs(run.td['x_ft'] - 2000.0) < 1e-9 and 'along the runway' in run.rollout_text(), 'the rollout is along the runway axis when the runway coordinates are there')
    check(run.partial_start and run.entry is not None and run.entry['stage'] == 'on-orbit', 'the run begins on orbit: partial start with the stage of the entry')
    check('CONFIDENTIAL' in text and 'Record begins at' in text, 'the placeholder is in the report')
    check(len(run.session_rows) == 2 and run.session_rows[1]['kind'] == 'Rollback' and len(run.rollbacks) == 1, 'two sessions, the second is a rollback')
    check('Rollback' in text and 'Sessions / rollbacks' in text, 'the rollback is in the report')
    check(run.met0 == 0.0 and abs(run.t_end - 20600.0 + 0.0) < 400.0, 'the times are MET, the end is where the last path ends (MET %.0f)' % run.t_end)
    check('Off-nominal situations and probable causes' in text and 'class="offnom"' in text, 'the section of the off-nominal situations is there')
    check('<h4>Docking with' not in text and '>DOCK<' not in text, 'a flight without a docking has no page of the docking')
    check(any(a['kind'] == 'no_end' for a in run.anomalies), 'the record that ends without the line END is an anomaly')
    # a flight to Mir: the events of the docking port against the real STS-76, a hard landing with every limit exceeded and the causes that the logs show
    dock_dir = os.path.join(root, 'D1B2C3D4E5F6')
    day = 86400.0
    t_ring, t_cap, t_und = day + 3600 + 30 * 60, day + 18 * 3600 + 37 * 60 + 15, 6 * day + 16 * 3600 + 54 * 60 + 59
    put(os.path.join(dock_dir, 'Atlantis_rot.log'), ['BEGIN run=D1B2C3D4E5F6 vessel=Atlantis mission=STS-76 new=1 simt=0.00 mjd=1.0 met=%.1f mm=201 stage=on-orbit mass=100000 real=2026-11-11T10:00:00' % t_ring]
        + ['ROT simt=%d acc=%d mass=100000' % (10 * i, 20 if i > 50 else 1) for i in range(0, 100)] + ['END simt=%.2f met=%.1f' % (1000, t_ring + 1000)])
    land = ['BEGIN run=D1B2C3D4E5F6 vessel=Atlantis mission=STS-76 new=1 simt=0.00 met=%.1f mm=304 stage=deorbit-entry mass=100000 real=2026-11-11T10:00:00' % t_ring,
            'DOCK simt=%.2f met=%.1f event=ring-out target=none' % (0, t_ring), 'DOCK simt=%.2f met=%.1f event=capture target=Mir' % (t_cap - t_ring, t_cap),
            'DOCK simt=%.2f met=%.1f event=hard-mate target=Mir' % (t_cap - t_ring + 600, t_cap + 600), 'DOCK simt=%.2f met=%.1f event=undock target=Mir' % (t_und - t_ring, t_und)]
    land += ['GUID simt=%.2f met=%.1f keas=%.1f' % (900 + i, t_ring + 900 + i, 230.0) for i in range(3)]
    land += ['TOUCHDOWN simt=%.2f met=%.1f lat=28.62100 lon=-80.69200 heading=330.0 pitch=16.0 bank=0.3 gs=118.0 tas=118.0 sink=3.2 mass=100000 wow=011 rwy=KSC_15 x_ft=500.0 y_ft=-80.0' % (1000, t_ring + 1000),
             'END simt=%.2f met=%.1f' % (1000, t_ring + 1000)]
    put(os.path.join(dock_dir, 'Atlantis_nav.log'), land)
    info2 = next(r for r in scan(root)['Atlantis'] if r['id'] == 'D1B2C3D4E5F6')
    text2, run2 = make_report(info2, 'Atlantis', Args, '', assumed_mission_ok=False)
    check('<h4>Docking with Mir' in text2 and 'later than the real flight' in text2 and 'The vehicles were docked for' in text2, 'the docking page has the steps, the times against the real flight and the time docked')
    check('Dock with Mir' in text2 and '>Done<' in text2, 'the objective of the docking is done')
    check(not has_payload_content(run2, 'STS-76') and 'Hubble Space Telescope deployment' not in text2 and 'Joints of the arm' not in text2, 'no page of a payload on a flight without a payload')
    kinds = sorted(a['kind'] for a in run2.anomalies)
    check('td_range' in kinds and 'td_lateral' in kinds and 'td_sink' in kinds and 'td_speed' in kinds and 'td_pitch' in kinds, 'the five limits of the landing are exceeded: %r' % kinds)
    check(len(next(a for a in run2.anomalies if a['kind'] == 'td_lateral')['causes']) == 2, 'a lateral error has two causes to check: the lateral error and the wind')
    sink = next(a for a in run2.anomalies if a['kind'] == 'td_sink')
    check(any(c['supported'] and 'High airspeed' in c['cause'] for c in sink['causes']) and any((not c['supported']) and c['cause'] == 'Wind' for c in sink['causes']), 'the fast touchdown is a supported cause, the wind is not known')
    check(sink['causes'][0]['supported'], 'the causes that the logs support come first')
    check('ground_contact' in kinds and run2.stop is None and 'Ground contact outside landing criteria' in text2 and '>Landed' not in text2,
          'legacy ground impact is not a successful landing')
    land[-2] = land[-2].replace('TOUCHDOWN', 'GROUND_CONTACT') + ' reason=off_selected_runway'
    land[-1:-1] = ['BEV simt=990.00 met=0 kind=AUTH can_p=1 can_b=0 eng=0 trk=1 active_gpc=1',
                   'BEV simt=991.00 met=0 kind=AUTH can_p=1 can_b=0 eng=0 trk=0 active_gpc=1',
                   'BEV simt=992.00 met=0 kind=AUTH can_p=0 can_b=1 eng=1 trk=0 active_gpc=5',
                   'STOP simt=1001.00 met=0 lat=28.621 lon=-80.692']
    put(os.path.join(dock_dir, 'Atlantis_nav.log'), land)
    text3, run3 = make_report(info2, 'Atlantis', Args, '', assumed_mission_ok=False)
    check(run3.td['reason'] == 'off_selected_runway' and run3.stop is None and run3.touchdown is None and '>Landed' not in text3,
          'explicit ground contact cannot turn into a touchdown or completed rollout')
    check(len(run3.authority) == 3 and any(e['text'] == 'BFS tracking ended' for e in run3.events) and any(e['text'] == 'BFS engaged' for e in run3.events),
          'tracking loss and engage transitions are present in the report')
    land = [line for line in land if not line.startswith(('GROUND_CONTACT ', 'STOP '))]
    land[-1:-1] = ['TOUCHDOWN simt=995.0 met=0 lat=28.621 lon=-80.692 heading=330 pitch=8 bank=0 gs=105 tas=105 sink=1 mass=100000 wow=011 rwy=KSC_15 x_ft=2000 y_ft=0',
                   'ROLLOUT_INCOMPLETE simt=999.0 met=0 reason=off_selected_runway']
    put(os.path.join(dock_dir, 'Atlantis_nav.log'), land)
    text4, run4 = make_report(info2, 'Atlantis', Args, '', assumed_mission_ok=False)
    check(run4.touchdown is not None and run4.stop is None and any(a['kind'] == 'rollout_incomplete' for a in run4.anomalies) and '>Landed and stopped' not in text4,
          'incomplete rollout cannot be reported as a successful stop')
    land = [line.replace('x_ft=2000 y_ft=0', 'x_ft=nan y_ft=0') for line in land if not line.startswith('ROLLOUT_INCOMPLETE ')]
    land[-1:-1] = ['STOP simt=999.0 met=0 lat=28.621 lon=-80.692 rwy=KSC_15 x_ft=3000 y_ft=0']
    put(os.path.join(dock_dir, 'Atlantis_nav.log'), land)
    text5, run5 = make_report(info2, 'Atlantis', Args, '', assumed_mission_ok=False)
    check(run5.td['reason'] == 'unverified_runway' and run5.stop is None and run5.touchdown is None,
          'non-finite legacy touchdown coordinates cannot establish a landing')
    shutil.rmtree(root, ignore_errors=True)
    print('flight-report self test: %s' % ('passed' if ok else 'FAILED'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
