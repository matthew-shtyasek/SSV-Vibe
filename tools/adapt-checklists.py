"""Append manually selected fork procedures to the upstream XLS workbooks.

Requires xlrd 2.x and xlutils/xlwt. Use the original upstream workbooks as inputs
and regenerate into Doc/SSV/Checklists when updating the upstream data revision.
"""
from pathlib import Path
import argparse
import re
import xlrd
from xlutils.copy import copy


def row(text, panel='', item='', position='', info='', kind=''):
    return [text, '', '', panel, '', '', '', info, item, position, int(bool(item)), '', '', '', kind]


def switch(panel, name, position, info='Check the actual switch and system response; confirm indications separately.'):
    return row(f'{name} - {position}', panel, f'{panel}:{name}', position, info, 'ACTION')


def system(text, panel, name, target='', info='', kind='CHECK'):
    # A blank target is an indication for manual interpretation, never auto-completed.
    if name == 'MM' and target:
        target = 'MM' + target  # preserve label rather than numeric switch position
    result = row(text, panel, f'SYS:{name}', target, info, kind)
    result[10] = int(bool(target))
    return result


PROCEDURES = {
    'Fork Prelaunch': [row('Verify mission file and launch targeting', info='Use mission-specific PDF and I-loads. Confirm planned OMS Assist and launch configuration.'),
                       row('Verify GPC and display configuration', 'O6', info='Check the mission checklist and DPS indications.'),
                       row('Review nominal EPS configuration', 'R1'),
                       *[switch('R1', f'ESS BUS SOURCE FC {i}', 'ON') for i in range(1, 4)],
                       row('Confirm prelaunch APU/HYD readiness', 'R2', info='Use Fork APU HYD Start at the prescribed time, not before.'),
                       row('Confirm crew and launch commit conditions', info='Use mission PDF and monitor launch sequence.')],
    'Fork Ascent MECO ET': [row('Monitor flight guidance and engine status', 'DPS'),
                           system('Confirm SRB separation', 'DPS', 'SRB', 'SEPARATED'),
                           row('Confirm MECO and transition sequence', 'DPS'),
                           system('Confirm ET release and separation translation', 'DPS', 'ET', '', 'Verify physical separation, MM104 and rates. Do not command extra jets solely to match guidance DV.'),
                           system('Verify attitude rates and RCS availability', 'DAP', 'RCS_FEED', '', 'Check rates, jet feed and mission-specific jet isolation.')],
    'Fork Post Insertion': [system('Confirm stable attitude and rates', 'DAP', 'DAP', '', 'Check the commanded attitude, actual rates and appropriate DAP mode.'),
                           row('Verify ET umbilical doors and MPS status', 'R2'),
                           row('Review planned OMS insertion maneuver', 'GNC'),
                           row('Check orbit state and propellant quantities', 'DPS'),
                           row('Configure orbit systems per mission PDF', info='Reconfigure software/GPCs, payload bay doors and radiators, fuel cell purge and cabin as applicable.')],
    'Fork OMS Maneuver': [row('Confirm maneuver type and mission target', 'GNC', info='Verify standard versus direct insertion. For direct insertion enter OPS 105 after ET separation; for standard insertion complete planned OMS-1 in OPS 104 before selecting OPS 105. Use the mission burn plan, no generic TIG or DV.'),
                          row('Verify loaded TIG, target and guidance', 'DPS'),
                          system('Confirm OMS configuration and DAP', 'DAP', 'DAP', '', 'Verify the mission-specific OMS selection, DAP and loaded burn data.'),
                          system('Monitor ignition, attitude and VGO', 'DPS', 'OMS_THRUST', '', 'Compare indicated actual engine thrust with the planned engine selection; check attitude and VGO.'),
                          system('Confirm cutoff and residuals', 'DPS', 'OMS_THRUST', '', 'Confirm cutoff after the burn and assess residuals; thrust alone does not establish burn success.'),
                          row('Review resulting orbit and propellant quantities')],
    'Fork Orbit Operations': [system('Verify nominal EPS and fuel cell indications', 'R1', 'FUEL_CELLS', '', 'Confirm bus voltage, loads and that the cell configuration matches the mission.'),
                              system('Verify RCS quantity, DAP mode and attitude', 'A6U', 'RCS_FEED', '', 'Check propellant quantities, actual feed, DAP and rates.'),
                              row('Confirm PLB doors and radiator configuration', 'R13L'),
                              row('Review CCTV monitor power and brightness', 'A3'),
                              system('If RMS installed, verify arm status and payload constraints', 'A8U', 'RMS_EE', '', 'Use the mission PDF and PDRS display; check stow/latches, EE and payload constraints.')],
    'Fork EPS Nominal': [row('Nominal three-cell configuration only', 'R1', info='For degraded power use Procedures_checklist_RU.pdf and EPS indications.'),
                         *[switch('R1', f'ESS BUS SOURCE FC {i}', 'ON') for i in range(1, 4)],
                         system('Check main, essential and AC bus indications', 'F9', 'EPS_DC', '', 'Check DC and each AC phase on F9; compare with planned configuration.'),
                         system('Check fuel cell loads, reactants and warnings', 'DPS', 'FUEL_CELLS', '', 'Check current, reactants, temperatures and warnings separately.'),
                         row('Review powerdown requirement if a fuel cell is lost', info='Use the mission-specific two-cell/powerdown procedure and verify actual bus, AC phase and fuel-cell load indications.')],
    'Fork APU HYD Start': [row('At the mission-specified APU start point', 'R2', info='Perform boiler and hydraulic readiness steps in the mission PDF.'),
                          *[switch('R2', f'APU CNTLR PWR {i}', 'ON') for i in range(1, 4)],
                          *[switch('R2', f'APU FUEL TK VLV {i}', 'OPEN') for i in range(1, 4)],
                          *[switch('R2', f'HYD MAIN PUMP PRESS {i}', 'LOW') for i in range(1, 4)],
                          row('Verify boiler supply, controller and water', 'R2'),
                          *[switch('R2', f'APU OPERATE {i}', 'START/RUN') for i in range(1, 4)],
                          system('Confirm actual APU speeds and temperatures', 'DPS', 'APU_SPEED', '', 'Verify temperatures and speed indications; all speeds must be within the modeled caution limits in nominal operation.'),
                          system('Verify low hydraulic pressure before selecting normal pressure', 'R2', 'HYD_PRESS', '', 'In a nominal start verify LO indications on all three systems, select NORM at the prescribed time, then verify HI indications.'),
                          system('Confirm actual hydraulic pressures and leak status', 'DPS', 'HYD_PRESS', '', 'Check pressures for the selected pump mode and inspect leak status.')],
    'Fork Deorbit Entry': [row('Verify mission-specific deorbit solution', 'GNC', info='Complete the mission Deorbit Prep timeline, including payload bay door closure and DPS configuration; verify landing site, TIG and target.'),
                           system('Verify RCS, OMS and DAP configuration', 'DAP', 'RCS_FEED', '', 'Verify the planned DAP, feed isolation and OMS selection.'),
                           row('Complete planned APU/HYD and cabin preparation', 'R2'),
                           system('Verify deorbit ignition, VGO and cutoff', 'DPS', 'OMS_THRUST', '', 'Confirm actual thrust, attitude, VGO and residuals per the deorbit plan.'),
                           row('Confirm entry interface and OPS mode', 'DPS', info='Monitor the transition from deorbit coast to entry guidance and the subsequent TAEM and approach/landing modes.'),
                           system('Monitor hydraulic power, guidance and energy', 'DPS', 'HYD_PRESS', '', 'Monitor pressure, guidance and energy continuously.')],
    'Fork Approach Landing': [row('Confirm landing runway and guidance', 'HUD'),
                              system('Confirm hydraulic pressure and APU operation', 'DPS', 'HYD_PRESS', '', 'Use HYD and APU indications; degraded system procedures remain manual.'),
                              row('Monitor TAEM, approach and speedbrake', 'HUD'),
                              row('Arm and deploy landing gear per mission procedure', 'F6/F8'),
                              row('Confirm touchdown and gear indications', 'HUD'),
                              row('If installed, use drag chute per procedure', 'F3/F4'),
                              row('Verify safe rollout and braking')],
    'Fork Postlanding Safing': [row('Confirm vehicle stopped and safe', 'F6/F8', info='Confirm wheel stop before beginning the applicable Entry Checklist post-landing procedures.'),
                               row('Complete APU/HYD shutdown per mission procedure', 'R2'),
                               system('Confirm APU speed, fuel valves and pressures', 'DPS', 'APU_SPEED', '', 'Check actual rundown, fuel valves and hydraulic pressure after the planned shutdown.'),
                               row('Review EPS load and ground configuration', 'R1'),
                               row('Save scenario and retain flight report')],
    'Fork Nominal System Checks': [row('Select only for planned three-cell, all-jets and three-APU normal configuration', info='Review the mission PDF first. AUTO only checks the labeled indication; confirm loads, temperatures, leak status and failure procedures manually.'),
                                   system('Main and essential DC buses above low-voltage limits', 'F9', 'EPS_DC', 'ABOVE LOW LIMIT'),
                                   system('All AC bus phases available', 'F9', 'EPS_AC', 'ALL PHASES'),
                                   system('Three fuel cells running without modeled faults', 'R1', 'FUEL_CELLS', 'ALL RUNNING'),
                                   system('All RCS jets available with propellant feed', 'O7/O8', 'RCS_FEED', 'ALL JETS AVAILABLE'),
                                   row('Confirm three APUs are required and normal pressure is selected before next checks', 'R2'),
                                   system('Three APU speeds within operating limits', 'DPS', 'APU_SPEED', 'ALL IN RANGE'),
                                   system('Three hydraulic systems above 2800 psi', 'DPS', 'HYD_PRESS', 'ALL >=2800 PSI'),
                                   row('Confirm APU temperatures and valve, leak and hydraulic indications separately', 'DPS')],
    'Fork OMS Dual Engine': [row('Use only for a mission-planned two-engine OMS-1, OMS-2 or later burn', info='Use the mission-specific TIG, target, attitude, trim and propellant configuration. Single-engine and RCS alternatives require their own procedures.'),
                            row('Confirm mission burn setup and enable per checklist', 'DPS'),
                            system('Verify actual thrust from both OMS engines', 'DPS', 'OMS_THRUST', 'BOTH'),
                            row('Monitor guidance, attitude, VGO and engine performance until cutoff', 'DPS'),
                            system('Verify neither OMS engine is currently producing thrust', 'DPS', 'OMS_THRUST', 'NONE', 'Absence of thrust alone does not establish cutoff or maneuver completion.'),
                            row('Check residuals and achieved orbit; complete mission-specific safing', 'DPS')],
    'Fork DAP LVLH Check': [row('Use only when the mission calls for LVLH attitude hold', 'DAP'),
                           system('Orbit DAP confirms LVLH mode', 'DAP', 'DAP', 'LVLH'),
                           row('Verify actual attitude, rates and DAP profile for the mission', 'DPS')],
    'Fork RMS EE Rigid Check': [row('Use only during the prescribed RMS rigidization verification', 'A8U', info='If RMS installed, verify grapple and all payload, latch and clearance constraints per PDRS procedure.'),
                               system('Verify actual end effector rigid indication', 'A8U', 'RMS_EE', 'RIGID'),
                               row('Confirm capture, payload and arm status on PDRS displays', 'A8U')],
}


def nested(name, info='', timed=False):
    step = system(name + ' (PRO / FAIL)', 'GNC', 'OMS_GUIDANCE', '', info) if timed else row(name + ' (PRO / FAIL)', info=info)
    step[11] = name
    return step


def wait(seconds, text, panel='R2', info=''):
    step = row(text, panel, info=info, kind='CHECK')
    step[1], step[2] = seconds, 'LAST_ITEM_RELATIVE'
    return step


def manual_action(text, panel, item='', position='', info=''):
    step = row(text, panel, item, position, info, 'ACTION')
    step[10] = 0
    return step


def apu_start():
    return [row('At mission APU start point; verify boiler water and supply', 'R2', info='Nominal countdown uses T-5 min. Confirm crew and launch commit conditions.'),
            *[switch('R2',f'BOILER PWR {i}','ON') for i in range(1,4)],
            *[switch('R2',f'BOILER CNTLR/HTR {i}','A') for i in range(1,4)],
            *[switch('R2',f'BOILER N2 SUPPLY {i}','ON') for i in range(1,4)],
            *[switch('R2',f'APU CNTLR PWR {i}','ON') for i in range(1,4)],
            *[switch('R2',f'APU FUEL TK VLV {i}','OPEN') for i in range(1,4)],
            *[switch('R2',f'HYD MAIN PUMP PRESS {i}','LOW') for i in range(1,4)],
            *[switch('R2',f'APU OPERATE {i}','START/RUN') for i in range(1,4)],
            system('Verify actual APU speeds in range', 'DPS','APU_SPEED','ALL IN RANGE','Confirm temperatures and warning status separately.', 'GATE'),
            system('Verify actual low hydraulic pressure', 'DPS','HYD_PRESS','ALL LOW RANGE','Check LO pressure on all systems before NORM.', 'GATE'),
            *[switch('R2',f'HYD MAIN PUMP PRESS {i}','NORM') for i in range(1,4)],
            system('Verify all actual hydraulic pressures', 'DPS','HYD_PRESS','ALL >=2800 PSI','Check temperatures, leaks and launch readiness.', 'GATE')]


def apu_shutdown():
    return [system('Wait for actual MPS dump/stow completion', 'DPS', 'MPS_DUMP', 'COMPLETE', 'Nominal MPS dump and stow must complete before APU shutdown. The modeled dump may take longer than the historical timing. For a preinitialized orbit scenario verify actual stow manually.', 'GATE'),
            row('Verify MPS/TVC isolation - historical R4 check', 'R4', info='R4 isolation valves are not modeled; verify engine stow and guidance status.'),
            *[switch('R2', f'APU AUTO SHUT DOWN {i}', 'ENABLE') for i in range(1,4)],
            *[switch('R2', f'BOILER CNTLR/HTR {i}', 'OFF') for i in range(1,4)],
            *[switch('R2', f'APU OPERATE {i}', 'OFF') for i in range(1,4)],
            system('Verify actual APU speeds rundown and hydraulic pressure', 'DPS', 'APU_SPEED', '', 'Check APU speeds, HYD pressure and expected shutdown warnings.'),
            manual_action('Acknowledge MASTER ALARM after identifying expected shutdown', 'F2/F4', info='Investigate unexpected faults. Press MASTER ALARM after identifying the warning.'),
            *[switch('R2', f'APU FUEL TK VLV {i}', 'CLOSE') for i in range(1,4)],
            *[switch('R2', f'APU CNTLR PWR {i}', 'ON') for i in range(1,4)],
            row('Verify HYD MAIN PUMP PRESS switches remain NORM', 'R2', kind='CHECK'),
            *[switch('R2', f'BOILER N2 SUPPLY {i}', 'OFF') for i in range(1,4)],
            *[switch('A12', f'APU HEATER GAS GEN/FUEL PUMP {i}', 'A AUTO') for i in range(1,4)],
            system('Verify APU rundown and actual HYD pressures', 'DPS', 'HYD_PRESS', '', 'Confirm expected rundown, remaining pressure and no unexplained faults.')]


def mps_safing():
    return [system('Wait for actual MPS dump completion', 'DPS', 'MPS_DUMP', 'COMPLETE', 'Do not power down engines while the nominal automatic dump or stow is in progress.', 'GATE'),
            *[switch('R2', 'MPS ENGINE POWER ' + name, 'OFF') for name in ('LEFT AC2','LEFT AC3','CTR AC1','CTR AC2','RIGHT AC3','RIGHT AC1')],
            *[switch('R2', f'MPS He ISOLATION {bank} {engine}', 'GPC') for bank in ('A','B') for engine in ('LEFT','CTR','RIGHT')],
            switch('R2', 'MPS PNEUMATICS He ISOL', 'GPC'),
            *[switch('R2', f'MPS He INTERCONNECT {engine}', 'GPC') for engine in ('LEFT','CTR','RIGHT')],
            row('Confirm MPS vacuum inerting and safing indications', 'DPS', info='Nominal automatic vacuum inerting is modeled. Historical R4 vent/fill-drain controls are not modeled.')]


def et_doors():
    return [switch('R2','ET UMBILICAL DOOR MODE','GPC/MAN', 'Only after MPS safing and when TIG permits; if required, defer via FAIL on parent.'),
            switch('R2','ET UMBILICAL DOOR CENTERLINE LATCH','STOW'),
            wait(6, 'Verify centerline latch talkback STOW', info='Allow 12 s if operating on one motor; actual indication must agree.'),
            switch('R2','ET UMBILICAL DOOR CENTERLINE LATCH','GND'),
            *[switch('R2', f'ET UMBILICAL DOOR {side} LATCH','RELEASE') for side in ('LEFT','RIGHT')],
            row('Verify both door latches released', 'R2', kind='CHECK'),
            *[switch('R2', f'ET UMBILICAL DOOR {side} DOOR','CLOSE') for side in ('LEFT','RIGHT')],
            wait(24, 'Verify both door talkbacks CLOSED', info='Allow 48 s on one motor. Confirm actual indications before latch commands.'),
            *[switch('R2', f'ET UMBILICAL DOOR {side} LATCH','LATCH') for side in ('LEFT','RIGHT')],
            wait(6, 'Verify both latch talkbacks LATCHED', info='Allow 12 s on one motor. Actual position is required.'),
            *[switch('R2', f'ET UMBILICAL DOOR {side} {device}','OFF') for device in ('LATCH','DOOR') for side in ('LEFT','RIGHT')],
            switch('R2','ET UMBILICAL DOOR MODE','GPC'),
            row('Verify closed and latched indications after mode GPC', 'R2', kind='CHECK')]


def plbd_open(ku=False):
    result = [row('Verify planned opening attitude and thermal conditions', 'DPS', info='Use UNIV PTG mission target and actual attitude; hold the required attitude. Confirm GO for doors.', kind='CHECK'),
              manual_action('GNC OPS 201 only if still MM106','C2 LH',info='If already MM201, skip repeat command.'),
              manual_action('IDP/CRT 2 MAJ FUNC - SM','C2',info='Use the SM CRT for the following commands.'),
              manual_action('SM OPS 201 PRO if needed, then OPS 202 PRO','C2 RH',info='Verify SM PL BAY DOORS page. Skip command if already in target mode.'),
              switch('R13L','PL BAY DOOR','STOP'),
              manual_action('SM ITEM 1 EXEC - AC POWER ON','C2 RH',info='Verify AC POWER ON star; skip if already set.'),
              manual_action('SM ITEM 3 EXEC - AUTO MODE SEL if no star','C2 RH',info='ITEM 3 toggles auto mode with door switch STOP. Verify AUTO MODE SEL star.'),
              *[switch('R13L',f'PL BAY MECH PWR SYS {i}','ON') for i in (1,2)],
              *[switch('R13L',f'PL BAY DOOR SYS {i}','ENABLE') for i in (1,2)],
              switch('R13L','PL BAY DOOR','OPEN'), row('Wait for actual open door and latch talkbacks','R13L',kind='CHECK'),
              switch('R13L','PL BAY DOOR','STOP'),
              *[switch('R13L',f'RADIATOR LATCH CONTROL SYS {side}','RELEASE') for side in ('A','B')],
              row('Wait for both radiator latch RELEASE indications','R13L',kind='CHECK'),
              *[switch('R13L',f'RADIATOR LATCH CONTROL SYS {side}','OFF') for side in ('A','B')],
              *[switch('R13L',f'RADIATOR CONTROL SYS {side}','DEPLOY') for side in ('A','B')],
              row('Wait for actual radiator deployed talkbacks','R13L',kind='CHECK'),
              *[switch('R13L',f'RADIATOR CONTROL SYS {side}','OFF') for side in ('A','B')]]
    if ku:
        result += [switch('R13L','KU ANTENNA DIRECT STOW','OFF'), switch('R13L','KU ANTENNA','DEPLOY'), row('Confirm actual Ku antenna deployment','R13L',kind='CHECK')]
    result += [row('Verify no active unexpected warnings','DPS',kind='CHECK')]
    return result

def oms_setup(first):
    mode = '104' if first else '105'
    initial = 'Verify automatic MM104 (no OPS 104 PRO)' if first else 'If MM104 select OPS 105 PRO; verify MM105'
    return [system(initial,'GNC','MM',mode,'Verify ET separated. For direct insertion, OPS105 only from MM104; standard insertion completes OMS-1 first.', 'CHECK' if first else 'ACTION'),
            system('Check preloaded mission TIG and engine selection; LOAD promptly', 'GNC','OMS_GUIDANCE','', 'MNVR shows mission I-loads. Verify selected engines and targeting; do not enter generic values.'),
            manual_action('ITEM 22 EXEC - LOAD now','GNC',info='LOAD computes burn attitude and VGO from selected mission solution.'),
            system('Verify computed target, TIG and burn attitude', 'GNC','OMS_GUIDANCE','', 'Compare MNVR attitude/target to mission. Proceed directly to attitude command.'),
            system('C3 DAP B / PRI / DISC RATE all three axes', 'C3','DAP_B_PRI','READY', 'Select B, PRI and ROLL/PITCH/YAW DISC RATE. SSV default B1 is 0.5 deg/s for OMS burns; A1 is 0.2. Verify actual rate. Historical STS-1 used manual PRI/PULSE preorientation.', 'ACTION'),
            system('C3 DAP AUTO', 'C3','DAP','AUTO','Establish AUTO before ITEM27; avoid FREE unless manual preorientation is required.', 'ACTION'),
            system('ITEM 27 EXEC - command attitude immediately', 'GNC','OMS_ORIENT','', 'Start now; INFO shows angle, rate, minimum turn time and TTIG. Use the existing B profile, not a changed I-load.', 'ACTION'),
            manual_action('ITEM 23 EXEC - TIMER','GNC',info='Start timer after LOAD and attitude command; verify time remaining.'),
            switch('F6','ADI ATTITUDE','INRTL'), switch('F8','ADI ATTITUDE','INRTL'),
            switch('F6','FLT CNTLR POWER','ON'), switch('F8','FLT CNTLR POWER','ON'),
            switch('R2','MPS PRPLT DUMP SEQUENCE','GPC', 'Check actual dump configuration. Do not stop a nominal automatic dump.'),
            system('Check attitude progress and time remaining','DAP','OMS_ORIENT','', 'When manual preorientation is needed, use PRI/PULSE per mission and compare ADI with CRT; return to B/PRI/AUTO and ITEM27. Low margin requires immediate action.'),
            ]


def oms_burn(first):
    mode, next_mode = ('104','105') if first else ('105','106')
    return [system('Verify selected OMS engines, propellant and actual feed', 'DPS','RCS_FEED','', 'Check OMS selected engines, chamber/feed pressures and mission conditions on GNC SYS SUMM 2; verify tank/He isolation.'),
            manual_action('Selected LEFT OMS ENG - ARM/PRESS or retain armed','C3','C3:OMS ENG LEFT','ARM/PRESS','For standard insertion armed at T-30; retain if selected. If required arm at prescribed time, promptly if less than 120 s. Skip only unselected engine.'),
            manual_action('Selected RIGHT OMS ENG - ARM/PRESS or retain armed','C3','C3:OMS ENG RIGHT','ARM/PRESS','For standard insertion armed at T-30; retain if selected. If required arm at prescribed time, promptly if less than 120 s. Skip only unselected engine.'),
            system('Verify actual burn attitude within 5 deg', 'GNC','OMS_ATT','WITHIN 5 DEG','Cross-check ADI INRTL with MNVR and DAP. If unsafe follow mission contingencies; never modify TIG or force higher DAP rate.', 'GATE'),
            system('TIG-15 s: EXEC to command burn', 'GNC','OMS_EXEC','COMMANDED', 'Verify selected engines, live TIG, target and pressure. Press EXEC in permitted window; wait for actual command acceptance.', 'ACTION_GATE'),
            system('Monitor actual ignition and OMS thrust', 'DPS','OMS_THRUST','', 'Monitor Pc, VGO, attitude and guidance. Wait for actual cutoff.'),
            system('WAIT - actual OMS cutoff and zero engine thrust', 'DPS','OMS_CUTOFF','COMPLETE', 'Wait until guidance reports BurnCompleted AND both engine thrust levels are zero. Do not use absence of thrust before ignition as cutoff.', 'GATE'),
            manual_action('OMS ENG LEFT - OFF after actual cutoff','C3','C3:OMS ENG LEFT','OFF','Verify actual cutoff and residual VGO before action.'),
            manual_action('OMS ENG RIGHT - OFF after actual cutoff','C3','C3:OMS ENG RIGHT','OFF','Verify actual cutoff and residual VGO before action.'),
            row('Verify achieved orbit, VGO residuals and attitude', 'GNC',kind='CHECK'),
            switch('F6','FLT CNTLR POWER','OFF'), switch('F8','FLT CNTLR POWER','OFF'),
            system(f'If MM{mode} select OPS {next_mode} PRO; verify MM{next_mode}', 'GNC','MM',next_mode, 'Only after actual cutoff and mission residual checks. If already in target mode skip the command.', 'ACTION')]


def oms_insertion(first, apu='APU Shutdown', doors='ET Umbilical Doors'):
    steps = oms_setup(first)
    if not first:
        steps += [nested(apu,'After setup and start of maneuver, PRO if enough time to complete before TIG. FAIL defers until actual OMS-2 completion.',True),
                  nested('MPS Power Down','Only after actual dump/stow; PRO if time permits. FAIL defers until actual OMS-2 completion.',True),
                  nested(doors,'Only after MPS safing, PRO if time permits. FAIL defers until actual OMS-2 completion.',True)]
    return steps + oms_burn(first)


PHASE_EVENTS = {'Prelaunch readiness':'MISSION_TIME', 'Ascent and separation':'LIFTOFF',
                'Post insertion and coast':'COAST_MODE', 'Orbit operations':'ORBIT_OPS_MODE',
                'Deorbit preparation':'DEORBIT_MODE', 'Entry preparation':'ENTRY_MODE',
                'Landing and rollout':'LANDING_MODE', 'Postlanding safing':'TOUCHDOWN'}
PHASE_PROCEDURES = {
    'Prelaunch readiness': PROCEDURES['Fork Prelaunch'] + [system('Verify actual DC and AC supply', 'F9', 'EPS_DC', '', 'Verify voltage, AC phases and fuel cells; check launch conditions.')],
    'Ascent and separation': PROCEDURES['Fork Ascent MECO ET'] + [system('Prepare insertion targeting immediately at MM104', 'GNC', 'OMS_GUIDANCE', '', 'Check time remaining before optional MPS/door tasks.')],
    'Post insertion and coast': [row('Confirm OMS-2 cutoff and enter OPS 106 if in MM105', 'GNC', info='Do not repeat if MM106; examine residual VGO and achieved insertion orbit.'),
        system('COAST: residual RCS corrections only if required', 'GNC', 'OMS_GUIDANCE', '', 'In MM106 no OMS burn EXEC. Use DAP and manual translation for residuals per mission tolerance; verify actual VGO and achieved orbit.'),
        system('Check APU rundown and hydraulic pressure', 'DPS', 'APU_SPEED', '', 'If shutdown remains due, complete APU/HYD checklist; monitor pressure and acknowledge expected master alarm after identifying cause.'),
        row('Complete MPS powerdown and ET umbilical closure if pending', 'R2', info='Confirm MPS dump completed; use MPS Power Down and ET Umbilical Doors when applicable. Check door/latch talkbacks.'),
        system('Verify DAP and stable rates', 'DAP', 'DAP', '', 'Review mission attitude mode and rates.'),
        system('OPS 201 PRO from MM106; verify MM201', 'GNC', 'MM', '201', 'After coast and insertion checks, select OPS 201. Reconfigure displays and SM according to installed GPC simulation.')],
    'Orbit operations': [system('Verify EPS DC and AC phases', 'F9', 'EPS_DC', '', 'Check bus voltages and AC phases; review fuel cell loads.'),
        system('Verify fuel cells and reactants', 'DPS', 'FUEL_CELLS', '', 'Confirm temperatures, reactants and warnings.'),
        system('Verify RCS feed and DAP', 'DAP', 'RCS_FEED', '', 'Select mission attitude profile; monitor actual rates.'),
        row('Prepare payload bay doors on SM OPS 202 if required', 'DPS', info='Confirm PLBD control STOP before selecting auto mode. Verify actual door and latch indications. Use installed mission payload procedures.'),
        row('Perform planned payload/RMS or docking tasks only if installed', 'A8U', info='Use mission-specific constraints. Confirm payload clearance and end effector status before motion.'),
        row('At planned deorbit preparation select OPS 301 PRO', 'GNC', info='When ready, from MM202 first return to MM201; OPS 301 is allowed only from MM201. Use NAV Deorbit preparation early for payload and targeting checks. Do not select early merely to advance the checklist.')],
    'Deorbit preparation': [*PROCEDURES['Fork Deorbit Entry'][:3], row('From MM202 return to MM201; select OPS 301 when ready', 'GNC', info='If already MM301 skip command. Verify payload doors, landing site, targeting and deorbit timing.'), row('Select OPS 302 PRO from MM301; LOAD and TIMER', 'GNC', info='Verify mission TIG/target on MNVR. ITEM 22 EXEC, verify computed target, ITEM 23 EXEC; select AUTO and ITEM 27 for attitude. Arm selected OMS engines at mission time and EXEC in permissible TIG window.'), PROCEDURES['Fork Deorbit Entry'][3], row('After actual cutoff and residual check, OPS 303 PRO', 'GNC', info='Only from MM302. Verify entry targeting and guidance; do not advance solely to satisfy the checklist.')],
    'Entry preparation': [*PROCEDURES['Fork Deorbit Entry'][4:], row('Monitor guidance transition to MM304 then MM305', 'GNC', info='Follow entry/TAEM guidance and mission landing cue card; verify current major mode before any command.')],
    'Landing and rollout': PROCEDURES['Fork Approach Landing'],
    'Postlanding safing': PROCEDURES['Fork Postlanding Safing'],
}

def adapt(source, destination, panel_root):
    original = xlrd.open_workbook(source, formatting_info=True)
    book = copy(original)
    group = original.sheet_by_name('GROUPS')
    group_table = book.get_sheet(original.sheet_names().index('GROUPS'))
    group_table.write(0, 10, 'Repeat policy')
    headers = original.sheet_by_index(1).row_values(0) + ['Semantic']
    if source.name == 'SSV Default Checklist.xls':
        # Upstream test groups remain available manually, never auto-start in real missions.
        for i in range(1, group.nrows):
            group_table.write(i, 5, 0)
            group_table.write(i, 6, 1)
    panels = {p.stem[5:]: p.read_text(encoding='latin-1') for p in panel_root.glob('Panel*.cpp')}
    mapped = manual = indication_manual = 0
    for index, sheet in enumerate(original.sheets()):
        if sheet.name == 'GROUPS':
            continue
        target = book.get_sheet(index)
        for i in range(1, sheet.nrows):
            if sheet.ncols <= 9 or not sheet.cell_value(i, 8):
                continue
            item = str(sheet.cell_value(i, 8))
            if ':' not in item:
                matches = [panel for panel, source in panels.items() if re.search(r'"'+re.escape(item)+r'"', source, re.I)]
                if len(matches) == 1:
                    target.write(i, 8, f'{matches[0]}:{item}')
                    mapped += 1
                else:
                    target.write(i, 8, '')
                    target.write(i, 9, '')
                    target.write(i, 10, 0)
                    old_info = str(sheet.cell_value(i, 7))
                    target.write(i, 7, ('Manual check: ' + item + '. ' + old_info)[:255])
                    manual += 1
                    continue
            # Reaching the scheduled TIG or cutoff cannot be inferred from a
            # switch already being in ARM or OFF when a procedure is opened early.
            text = str(sheet.cell_value(i, 0))
            if 'OMS ENG' in text and re.search(r'\b(?:TIG|CUTOFF)\b', text, re.I):
                target.write(i, 10, 0)
                target.write(i, 7, 'Verify actual maneuver timing and status on MNVR before the switch action; then confirm manually.')
            # A switch command and an independent indication in the same item
            # cannot be completed merely by observing the switch position.
            text = str(sheet.cell_value(i, 0))
            info = str(sheet.cell_value(i, 7))
            if sheet.cell_value(i, 10) and (re.search(r'\b(?:tb|talkbacks?|ready lt)\b', text, re.I)
                                           or re.search(r'\b(?:tb|talkbacks?|check|verify|confirm)\b', info, re.I)):
                target.write(i, 10, 0)
                indication_manual += 1
    # Mission-specific insertion sequence. A scheduled offer never interrupts an
    # active procedure; the short post-MECO procedure must not call safing first.
    names = {str(group.cell_value(i, 0)): i for i in range(1, group.nrows)}
    standard = 'OMS-1 Burn' in names
    def schedule(name, event):
        if name in names:
            index = names[name]
            for col, value in ((1, 0), (2, 0), (3, event), (5, 1)):
                group_table.write(index, col, value)
    def replace(name, index, values):
        page = book.get_sheet(original.sheet_names().index(name))
        for col, value in enumerate(values):
            page.write(index, col, value)
    def replace_sheet(name, items):
        sheet = original.sheet_by_name(name)
        replace(name, 0, headers)
        for index in range(1, max(sheet.nrows, len(items)+1)):
            replace(name, index, items[index-1] if index <= len(items) else [''] * 15)
    if 'T-5 APU Start' in names:
        replace('T-5 APU Start', 4, system('Wait for actual LO hydraulic pressure on all systems','DPS','HYD_PRESS','ALL LOW RANGE','Verify original LO/GREEN indications and no leaks.', 'GATE'))
        replace('T-5 APU Start', 5, system('Wait for actual APU speeds in operating range','DPS','APU_SPEED','ALL IN RANGE','Verify original APU/HYD READY talkbacks separately.', 'GATE'))
        replace('T-5 APU Start', 9, system('Verify actual normal hydraulic pressure on all systems','DPS','HYD_PRESS','ALL >=2800 PSI','Check HI/GREEN and temperatures, leak and warning status separately.', 'GATE'))
    schedule('OMS-1 Burn', 'OMS1_MODE')
    schedule('OMS-2 Burn', 'OMS2_MODE' if standard else 'OMS1_MODE')
    schedule('Post OMS 2', 'OMS2_COMPLETE')
    if 'Post MECO' in names:
        steps = [row('Monitor MECO guidance and main engine shutdown lights', 'DPS', kind='CHECK'),
                 switch('F6','ADI ATTITUDE','INRTL'), switch('F8','ADI ATTITUDE','INRTL'),
                 row('Prepare C3 DAP B / PRI / DISC RATE for MM104', 'C3', info='DAP is available upon MM104. Prepare the controls; load and start attitude immediately after separation.',kind='CHECK')]
        if standard:
            steps += [row('Verify selected OMS ENG remain ARM/PRESS from T-30', 'C3', info='Nominal standard insertion: selected engines remain armed. OFF only after actual cutoff or contingency.',kind='CHECK')]
        else:
            steps += [manual_action(f'If no OMS-1 required: OMS ENG {side} - OFF', 'C3',f'C3:OMS ENG {side}','OFF','Only after confirming direct insertion and no required OMS-1.') for side in ('LEFT','RIGHT')]
        steps += [system('Verify actual ET separation', 'DPS','ET','SEPARATED','Confirm separation and rates. Do not duplicate automatic separation translation.'), nested('OMS-1 Burn' if standard else 'OMS-2 Burn','PRO opens time-critical insertion card on MM104; skip only if no burn required.')]
        replace_sheet('Post MECO',steps)
    for name in ('OMS-1 Burn', 'OMS-2 Burn'):
        if name in names:
            replace_sheet(name, oms_insertion(name == 'OMS-1 Burn'))
    if 'OMS 2 Burn Setup' in names:
        schedule('OMS 2 Burn Setup', 'OMS1_MODE')
        if 'Ascent Procedures' in names:
            book.get_sheet(original.sheet_names().index('Ascent Procedures')).write(14, 11, '')
            replace('Ascent Procedures', 11, system('Verify post-ET separation translation and safe rates', 'GNC', 'ET', '', 'Check actual ET separation and guidance. Do not duplicate the automatic separation translation. Perform additional translation only if the mission or contingency requires it.'))
        replace('Post OMS 1 ET Photo', 3, row('ET photo maneuver only if planned and time permits', 'DAP', info='Direct insertion has no separate OMS-1 TIG. Do not interrupt OMS-2 orientation unless the mission calls for a photo maneuver.'))
        replace('Post OMS 1 ET Photo', 5, row('Confirm actual insertion status and MPS dump', 'GNC', info='Report only a maneuver actually performed; direct insertion has no separate OMS-1.'))
        replace('OMS 2 Burn', 2, system('Verify actual TIG and timer on MNVR', 'GNC', 'OMS_GUIDANCE', '', 'ITEM 23 after successful LOAD. Use live time remaining.'))
        replace('OMS 2 Burn', 8, row('Verify mission gimbal trim and engine selection', 'GNC', info='Compare MNVR trim and engine selection to the mission I-load. No generic values.'))
        for idx in (11, 12, 15, 16):
            book.get_sheet(original.sheet_names().index('OMS 2 Burn')).write(idx,10,0)
        replace('OMS 2 Burn', 13, system('TIG-15 s: EXEC; verify actual ignition', 'GNC', 'OMS_GUIDANCE', '', 'Confirm live TIG, selected engines, attitude and VGO. Monitor thrust through actual cutoff.'))
        replace('OMS 2 Burn', 14, system('Monitor actual OMS thrust, VGO and cutoff', 'GNC', 'OMS_THRUST', '', 'Confirm actual thrust, chamber pressure and residuals.'))
        if 'T-25 OPS 1 Load' in names:
            replace('T-25 OPS 1 Load', 10, row('Verify MM101; OPS 101 PRO only if not already in MM101', 'DPS', info='Use SPEC 99 fault display as required; skip repeated mode entry.'))
        if 'T-32 PASS BFS Xfer Prep' in names:
            replace('T-32 PASS BFS Xfer Prep', 6, row('Historical GPC memory transfer - review only', 'DPS', info='ITEM 25 is not modeled in SSV GPC MEMORY. Skip the historical command; verify display/GPC configuration.'))
        replace('Config GPCs for OPS 2', 8, row('GPC 3: select intended CRT then verify memory configuration', 'DPS', info='GPC/CRT 3/n EXEC uses the desired powered CRT number n (1-4); historical CONFIG 45/46/47 only if implemented and required.'))
        replace('Config GPCs for OPS 2', 14, row('SM GPC 4: select intended powered CRT and verify configuration', 'DPS', info='GPC/CRT 4/n EXEC uses intended CRT n (1-4). Verify SM display before configuration.'))
        replace('Config GPCs for OPS 2', 41, row('Historical GPC error log reset - review only', 'DPS', info='ITEM 48 is not implemented in the simulated GPC MEMORY; use displayed fault indications.'))
        replace('OMS 2 Burn Setup', 1, system('If MM104 select OPS 105 PRO; verify MM105', 'GNC', 'MM', '105', 'Direct insertion: confirm no separate OMS-1 is planned. If already MM105 do not reenter OPS 105.'))
        replace('OMS 2 Burn Setup', 2, system('Review preloaded OMS-2 TIG, trim and target', 'GNC', 'OMS_GUIDANCE', '', 'Use I-loads and MNVR; change trim only if mission plan requires. ITEM 6 +P -LY +RY EXEC, angles in degrees.'))
        replace('OMS 2 Burn Setup', 3, row('ITEM 22 EXEC (LOAD); verify target; ITEM 23 EXEC (TIMER)', 'GNC', info='Confirm computed TIG, attitude and VGO after LOAD.'))
        replace('OMS 2 Burn Setup', 4, system('DAP AUTO / PRI / DISC; ITEM 27 EXEC now', 'DAP', 'OMS_ORIENT', '', 'Start attitude maneuver now. If time permits use NAV APU HYD Shutdown and FES Htr; CLOSE returns here. Complete MPS work before doors; defer optional tasks if TIG is near.'))
        replace('OMS 2 Burn Prep and Mnvr', 8, system('Verify AUTO maneuver already active; ITEM 27 if needed', 'DAP', 'OMS_ORIENT', '', 'Do not delay the maneuver until this point. Only command ITEM 27 if loaded and not yet commanding the burn attitude.'))
        replace('Config GPCs for OPS 2', 5, system('Verify MM106; select SPEC 0 GPC MEMORY as needed', 'GNC', 'MM', '106', 'OPS 106 PRO only from MM105. Skip repeated command if MM106.'))
        replace('Post OMS 2', 10, system('If MM105 select OPS 106 PRO; verify MM106', 'GNC', 'MM', '106', 'After actual cutoff and residual check. MM106 COAST is for RCS residual trim, not another OMS burn.'))
        if 'FES Htr and OPS 105' in names:
            replace('FES Htr and OPS 105', 17, system('If needed, OPS 105 PRO only from MM104', 'GNC', 'MM', '', 'If OMS-2 setup was completed early do not repeat it. If past MM105, skip this historical mode entry and retain the current mode.'))
    extras = dict(PROCEDURES)
    apu_name = 'APU HYD Shutdown' if 'APU HYD Shutdown' in names else 'APU Shutdown'
    doors_name = 'ET Umbilical Door Closure' if 'ET Umbilical Door Closure' in names else 'ET Umbilical Doors'
    for name, items in ((apu_name, apu_shutdown()), ('MPS Power Down', mps_safing()), (doors_name, et_doors())):
        if name in names:
            replace_sheet(name, items)
            group_table.write(names[name], 3, '')
            group_table.write(names[name], 5, 0)
            group_table.write(names[name], 6, 1)
            group_table.write(names[name], 10, 'ONCE')
        else:
            extras[name] = items
    if 'OMS 2 Burn Setup' in names:
        setup = oms_setup(False) + [nested(apu_name,'PRO after attitude command if time permits; FAIL defers to OMS-2 cutoff.',True), nested('MPS Power Down','PRO only after dump; FAIL defers to cutoff.',True), nested(doors_name,'PRO only after MPS safing; FAIL defers to cutoff.',True), nested('OMS 2 Burn','Proceed with arm, EXEC and actual cutoff checks.')]
        replace_sheet('OMS 2 Burn Setup', setup)
        replace_sheet('OMS 2 Burn', oms_burn(False))
        replace_sheet('OMS 2 Burn Prep and Mnvr', [system('Verify loaded maneuver and attitude command', 'GNC','OMS_ORIENT','', 'If not set, open OMS 2 Burn Setup before burn.'), nested('OMS 2 Burn','Review burn card when ready.')])
        replace('Ascent Procedures', 14, nested('OMS 2 Burn Setup','Direct insertion: prioritize early LOAD and ITEM 27.'))
    if not ({'OMS-2 Burn', 'OMS 2 Burn Setup'} & names.keys()):
        if destination.stem in ('STS-101','STS-31'):
            extras['Insertion Burn Setup'] = [system('Direct insertion: OPS 105 PRO from MM104','GNC','MM','105','Verify ET separation and no OMS-1 in mission plan.', 'ACTION')]
        else:
            extras['Insertion Burn Setup'] = [row('Confirm standard or direct insertion in mission plan','GNC',info='Standard: PRO the OMS-1 child. Direct: FAIL the OMS-1 child and continue to MM105.'), nested('OMS-1 Burn','PRO if planned OMS-1; FAIL for direct insertion.'), system('If MM104 select OPS 105 PRO; verify MM105','GNC','MM','105','If already MM105 skip repeated command.', 'ACTION')]
            extras['OMS-1 Burn'] = oms_insertion(True)
        extras['OMS-2 Followup'] = oms_insertion(False)
        extras['APU HYD Start'] = apu_start()
        extras['OMS and boiler readiness'] = [manual_action('Selected OMS ENG LEFT - ARM/PRESS at prescribed time','C3','C3:OMS ENG LEFT','ARM/PRESS','Confirm planned engine selection and pressure; for user missions use mission timing.'), manual_action('Selected OMS ENG RIGHT - ARM/PRESS at prescribed time','C3','C3:OMS ENG RIGHT','ARM/PRESS','Confirm planned engine selection and pressure; for user missions use mission timing.'), *[switch('R2',f'BOILER N2 SUPPLY {i}','ON') for i in range(1,4)]]
    extras.update(PHASE_PROCEDURES)
    plbd = next((name for name in ('PLB Doors','PLB Doors and Ku','Config for PLBD Ops') if name in names), None)
    if plbd is None:
        plbd = 'Payload bay doors and radiators'
        extras[plbd] = plbd_open()
    else:
        group_table.write(names[plbd], 10, 'ONCE')
        if 'Open PLBDs' in names:
            group_table.write(names['Open PLBDs'], 10, 'ONCE')
        else:
            replace_sheet(plbd, plbd_open('Ku' in plbd))
    extras['Orbit operations'] = [*PHASE_PROCEDURES['Orbit operations'][:3], nested(plbd,'PRO if mission requires opening payload bay. FAIL if mission does not require opening; confirm payload and thermal constraints.'), *PHASE_PROCEDURES['Orbit operations'][4:]]
    extras['Deferred safing'] = [nested(apu_name,'Complete pending APU/HYD shutdown.'), nested('MPS Power Down','Complete pending MPS safing before doors.'), nested(doors_name,'Complete pending ET umbilical closure.')]
    extras['Post insertion and coast'] = [*PHASE_PROCEDURES['Post insertion and coast'][:2], nested(apu_name,'If complete this step returns immediately; otherwise continue shutdown.'), nested('MPS Power Down','Complete pending MPS safing.'), nested(doors_name,'Complete pending ET umbilical closure.'), *PHASE_PROCEDURES['Post insertion and coast'][4:]]
    for i, (name, items) in enumerate(extras.items(), group.nrows):
        event = PHASE_EVENTS.get(name, '')
        if name == 'Insertion Burn Setup': event = 'OMS1_MODE'
        if name in ('APU HYD Start','OMS and boiler readiness'): event = 'MISSION_TIME'
        if name == 'Deferred safing': event = 'OMS2_COMPLETE'
        if name == 'OMS-2 Followup': event = 'OMS2_MODE'
        if name == 'Prelaunch readiness' and ('Post MECO' in names or 'OMS 2 Burn Setup' in names): event = ''
        if name == 'Ascent and separation' and ('Post MECO' in names or 'OMS 2 Burn Setup' in names): event = ''
        if name == 'Post insertion and coast' and 'Post OMS 2' in names: event = 'COAST_MODE'
        for column, value in enumerate([name, -1800 if name in ('Prelaunch readiness','OMS and boiler readiness') else (-300 if name == 'APU HYD Start' else 0), 1800 if name in ('Prelaunch readiness','OMS and boiler readiness') else (300 if name == 'APU HYD Start' else 0), event, 'SSV-VIBE', int(bool(event)), 1, 0, '', 0, 'ONCE' if name in ('APU Shutdown','APU HYD Shutdown','MPS Power Down','ET Umbilical Doors','ET Umbilical Door Closure') else '']):
            group_table.write(i, column, value)
        page = book.add_sheet(name)
        for column, value in enumerate(headers):
            page.write(0, column, value)
        for line, item in enumerate(items, 1):
            for column, value in enumerate(item):
                page.write(line, column, value)
    book.save(str(destination))
    return mapped, manual, indication_manual


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('upstream_checklists', type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    dest = root / 'Doc/SSV/Checklists'
    panels = root / 'Orbitersdk/Space Shuttle Vessel/OV/vc'
    totals = [0, 0, 0]
    for source in sorted(args.upstream_checklists.glob('*.xls')):
        result = adapt(source, dest / source.name, panels)
        totals = [a + b for a, b in zip(totals, result)]
    # STS-101 and STS-31 use generic, manually selected groups; no other mission's
    # historical target, time schedule or I-load is assigned to them.
    for mission in ('STS-101', 'STS-31'):
        adapt(args.upstream_checklists / 'SSV Default Checklist.xls', dest / (mission + '.xls'), panels)
    print(f'Unqualified controls mapped: {totals[0]}; left manual: {totals[1]}; independent indications manual: {totals[2]}')


if __name__ == '__main__':
    main()
