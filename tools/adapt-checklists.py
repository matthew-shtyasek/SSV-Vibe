"""Append manually selected fork procedures to the upstream XLS workbooks.

Requires xlrd 2.x and xlutils/xlwt. Use the original upstream workbooks as inputs
and regenerate into Doc/SSV/Checklists when updating the upstream data revision.
"""
from pathlib import Path
import argparse
import re
import xlrd
from xlutils.copy import copy
from bfs_checklist_procedures import build_bfs_procedures


def row(text, panel='', item='', position='', info='', kind=''):
    return [text, '', '', panel, '', '', '', info, item, position, int(bool(item) and kind not in ('CHECK','GATE')), '', '', '', kind]


def switch(panel, name, position, info='Check the actual switch and system response; confirm indications separately.'):
    return row(f'{name} - {position}', panel, f'{panel}:{name}', position, info, 'ACTION')


def system(text, panel, name, target='', info='', kind='CHECK'):
    # A blank target is an indication for manual interpretation, never auto-completed.
    if name == 'MM' and target:
        target = 'MM' + target  # preserve label rather than numeric switch position
    result = row(text, panel, f'SYS:{name}', target, info, kind)
    result[10] = int(bool(target) and kind in ('ACTION','ACTION_GATE'))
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
    step[10] = int(bool(item and position))
    return step


def dps_action(text, mode, command, info='', kind='ACTION', function='GNC'):
    keys = ', '.join(key for part in command.split() for key in (list(part) if part.isdigit() else [part]))
    panel = 'CRT1/2 GNC' if function == 'GNC' else 'CRT4 SM'
    return row(text, panel, f'DPS:{function}:{mode}:{command}', 'DONE', f'{panel}: press {keys}. {info}', kind)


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


def apu_shutdown(mission):
    # STS-1 JSC-12800 Ascent Checklist 3-10 and STS-8 Ascent Checklist PDF p.15
    # retain controller power. The STS-126/STS-135 post-MECO cards turn it off.
    early = mission in ('STS-1', 'STS-3', 'STS-8')
    heaters = ([row('Historical R2 FUEL PUMP/VLV COOL A AUTO','R2',info='STS-1 and STS-8 FDF cooling control is not modeled. It is not the A12 heater.',kind='CHECK')]
               if early else [switch('A12', f'APU HEATER TANK/FUEL LINE/H2O SYS {i}A', 'AUTO', 'Confirm switch position; thermal response of this heater is not modeled.') for i in range(1,4)])
    boiler = 'BOILER CNTLR/HTR' if early else 'BOILER PWR'
    return [system('Wait for actual MPS dump/stow completion', 'DPS', 'MPS_DUMP', 'COMPLETE', 'Nominal MPS dump and stow must complete before APU shutdown. The modeled dump may take longer than the historical timing. For a preinitialized orbit scenario verify actual stow manually.', 'GATE'),
            row('Verify MPS/TVC isolation - historical R4 check', 'R4', info='R4 isolation valves are not modeled; verify engine stow and guidance status.'),
            *[switch('R2', f'APU AUTO SHUT DOWN {i}', 'ENABLE') for i in range(1,4)],
            *[switch('R2', f'{boiler} {i}', 'OFF') for i in range(1,4)],
            *[step for i in range(1,4) for step in ([wait(5, 'Allow rundown interval before next APU',info='Observe actual rundown and indications.')] if i > 1 and not early else []) + [switch('R2', f'APU OPERATE {i}', 'OFF')]],
            system('Verify actual APU speeds rundown and hydraulic pressure', 'DPS', 'APU_SPEED', '', 'Check APU speeds, HYD pressure and expected shutdown warnings. Before controller power OFF wait for HYD below 200 psi.'),
            manual_action('Acknowledge MASTER ALARM after identifying expected shutdown', 'F2/F4', info='Investigate unexpected faults. Press MASTER ALARM after identifying the warning.'),
            *[switch('R2', f'APU FUEL TK VLV {i}', 'CLOSE') for i in range(1,4)],
            *([] if early else [system('Verify HYD pressure below 200 psi before controller OFF','DPS','HYD_PRESS','','Confirm each actual hydraulic pressure is below 200 psi and APU rundown is as expected.','CHECK')]),
            *[switch('R2', f'APU CNTLR PWR {i}', 'ON' if early else 'OFF', 'Early OFT/STS-8 shutdown retains controller power; later checklist switches it off. Confirm actual hydraulic rundown first.') for i in range(1,4)],
            row('Verify HYD MAIN PUMP PRESS switches remain NORM', 'R2', kind='CHECK'),
            *[switch('R2', f'BOILER N2 SUPPLY {i}', 'OFF') for i in range(1,4)],
            *heaters,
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
              dps_action('GNC OPS 201 only if still MM106','106','OPS 201 PRO','If already MM201 skip repeat command.'),
              switch('A12A2','IDP/CRT 4 MAJ FUNC','SM','Use CRT4 SM and the aft keyboard for the following commands.'),
              dps_action('SM OPS 201 PRO if SM still MM0','0','OPS 201 PRO','If already SM MM201 or 202, skip repeat command.',function='SM'),
              dps_action('SM OPS 202 PRO from SM MM201','201','OPS 202 PRO','If already SM MM202, skip repeat command. Verify PL BAY DOORS primary page.',function='SM'),
              switch('R13L','PL BAY DOOR','STOP'),
              dps_action('SM ITEM 1 EXEC - AC POWER ON','202','ITEM 1 EXEC','PL BAY DOORS page. Verify AC POWER ON star; skip if already set.',function='SM'),
              dps_action('SM ITEM 3 EXEC - AUTO MODE SEL if no star','202','ITEM 3 EXEC','PL BAY DOORS page. ITEM 3 toggles AUTO with control STOP. Skip if AUTO MODE SEL star already displayed.',function='SM'),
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

def rms_activate():
    # Mission-specific STS-8 and STS-31 checklists, phases 4-5.
    return [row('Verify open payload doors, clear arm path and mission GO','A8U',kind='CHECK'),
            row('Power RMS CCTV and select wrist/elbow view on monitor A3','R14/A7U',info='Close RMS camera/PTU and illuminator breakers, TV controllers/monitors; A7U TV control unit and RMS camera power ON, select RMS camera to MON 1.',kind='ACTION'),
            *[switch('R13L',f'PL BAY MECH PWR SYS {i}','ON') for i in (1,2)],
            row('Raise PORT RMS COVER','A8A2',kind='ACTION'), switch('A8A2','PORT RMS RETENTION LATCHES','RELEASE'),
            row('Wait for retention latch talkback REL (8-18 s)','A8A2',kind='CHECK'),
            switch('A8A2','PORT RMS RETENTION LATCHES','OFF'), switch('A8A2','PORT RMS','DEPLOY'),
            row('Wait for actual RMS DPY (34-68 s)','A8A2',kind='CHECK'),
            switch('A8A2','PORT RMS','OFF'), switch('A8A2','RMS SELECT','PORT'), switch('A8A2','RMS POWER','PRIMARY'),
            row('Release shoulder brace; verify REL','A8A1',info='Pull the lever and hold toward PORT for about 9 s. Confirm the brace talkback; acknowledge expected reach-limit alarm after identifying it.',kind='ACTION'),
            row('On SM MM201/202, SPEC 94 PRO','DPS',info='Select PORT RMS on PDRS CONTROL. ITEM 5 EXEC only if I/O OFF. Verify I/O ON.',kind='ACTION'),
            row('MODE SINGLE and press ENTER; PARAMETER JOINT ANGLE','A8A1',kind='ACTION'),
            row('Drive shoulder pitch above +2.6 deg, elbow below -2.4 deg','A8A1',info='Select each joint and use SINGLE/DIRECT DRIVE, positive shoulder and negative elbow. Verify SOFT STOP and REACH LIM extinguish before selecting END EFF.',kind='ACTION'),
            row('MODE END EFF, ENTER; EE mode AUTO','A8A1',kind='ACTION')]


def rms_stow():
    return [row('Verify arm empty and payloads safely retained or separated','A8U',kind='CHECK'),
            row('Bring arm to pre-cradle; select SINGLE (ENTER) or DIRECT','A8A1',info='Use JOINT ANGLE indications, all six joints 0.0 +/-0.1 deg. END EFF stops at soft limits; use SINGLE/DIRECT for the final degrees.',kind='ACTION'),
            row('Verify all three READY FOR LATCH talkbacks','A8A2',kind='CHECK'),
            switch('A8A2','PORT RMS RETENTION LATCHES','LATCH'), row('Wait for LAT talkback (8-18 s)','A8A2',kind='CHECK'),
            switch('A8A2','PORT RMS RETENTION LATCHES','OFF'), switch('A8A2','PORT RMS','STOW'),
            row('Wait for actual STO (34-68 s)','A8A2',kind='CHECK'),
            switch('A8A2','PORT RMS','OFF'), switch('A8A2','RMS SELECT','OFF'), row('Close PORT RMS COVER','A8A2',kind='ACTION')]


def retention_latches(count, position):
    indication = 'REL' if position == 'RELEASE' else 'LAT'
    return [*[switch('A6U',f'PAYLOAD RETENTION LOGIC POWER SYS {i}','ON') for i in (1,2)],
            row('PAYLOAD SELECT - 1; verify selected payload','A6U',kind='ACTION'),
            *[switch('A6U',f'PAYLOAD RETENTION LATCHES {i}',position) for i in range(1,count+1)],
            row(f'Wait for all {count} installed latches {indication}','A6U',info='Allow approximately 30 s, or 60 s on one motor. Verify actual talkbacks and SM DISP 97 PL RETENTION, then return to primary display.',kind='CHECK'),
            *[switch('A6U',f'PAYLOAD RETENTION LATCHES {i}','OFF') for i in range(1,count+1)]]


def grapple_payload(payload):
    return [row(f'Use wrist CCTV and align EE with {payload} grapple fixture','A8U',info='Align within the modeled 10.2 cm and 10 deg capture tolerances. Use vernier control; avoid time acceleration and obstacles.',kind='ACTION'),
            switch('A8A1','END EFFECTOR MODE','AUTO'), row('Ctrl+Enter: command grapple','A8A1',kind='ACTION'),
            system('Verify actual EE capture, close and rigid indications','A8A1','RMS_EE','','Verify CAPTURE as well as CLOSE/RIGID. If capture did not occur, Ctrl+Backspace, back away and retry.'),
            *retention_latches(5,'RELEASE')]


def ius_deployment():
    # STS-26R mission checklist, phases 4-7, and implemented IUS/ASE controls.
    return [row('Verify TDRS-C/IUS-7 fitted, bay clearance and release plan','L10',kind='CHECK'),
            row('L10 PANEL MODE PRIMARY; verify power and indicators','L10',kind='ACTION'),
            row('GNC SPEC 33 PRO; enable REL NAV if required','DPS',info='ITEM 1 EXEC only if RNDZ NAV not enabled; ITEM 4 selects filtered vector. Historical IUS state transfer itself is not modeled.',kind='ACTION'),
            switch('L10_IUS','TILT TABLE ACTUATOR DRIVE ENABLE PRI 1','INTERMEDIATE'), *[switch('R13L',f'PL BAY MECH PWR SYS {i}','ON') for i in (1,2)],
            *retention_latches(2,'RELEASE'), row('L10 hold TILT TABLE ACTUATOR MOTION PRI 1 RAISE until accepted','L10',kind='ACTION'),
            row('Wait for intermediate position near 28 deg and motion stopped','L10',kind='CHECK'), switch('L10_IUS','TILT TABLE ACTUATOR DRIVE ENABLE PRI 1','OFF'),
            row('GNC UNIV PTG: establish calculated release attitude','DPS',info='Use actual mission deployment plan and target orbit from Mission Editor. Do not select an arbitrary attitude or deployment time.',kind='CHECK'),
            manual_action('UMBILICALS ENA PRI - ENA then UMBILICALS REL PRI - REL','L10',info='Verify released talkbacks and actual disconnected umbilicals. If unsuccessful, do not raise past the safe limit.'),
            switch('L10_IUS','UMBILICALS ENA PRI','OFF'), switch('L10_IUS','TILT TABLE ACTUATOR DRIVE ENABLE PRI 1','MAXIMUM'),
            row('Hold RAISE until commanded; wait for 58 deg','L10',kind='ACTION'), switch('L10_IUS','TILT TABLE ACTUATOR DRIVE ENABLE PRI 1','OFF'),
            row('Verify actual 58 deg, release attitude and GO for deployment','L10',kind='CHECK'),
            manual_action('PYRO BUS PRI ON; IUS DEPLOYMENT ENA PRI ENA','L10',info='Confirm available release circuit and safe conditions.'),
            manual_action('At planned release: IUS DEPLOYMENT DPY PRI DEPLOY','L10',info='Irreversible release. Verify physical separation on CCTV/external view and follow planned separation maneuver.'),
            switch('L10_IUS','IUS DEPLOYMENT ENA PRI','OFF'), switch('L10_IUS','PYRO BUS PRI','OFF'),
            row('Safely separate orbiter from IUS; lower empty table to stow','L10',info='Use mission-calculated separation and recontact avoidance. Select PRIMARY DRIVE/LOWER, confirm safe stowed position before bay closure.',kind='ACTION')]


def docking(target):
    # STS-76 and STS-126 rendezvous/APDS cards adapted to installed ODS.
    return [row(f'Confirm {target} target, mission rendezvous plan and bay clearance','DPS',kind='CHECK'),
            row('A6U aft controls powered; establish planned rendezvous attitude','A6U',kind='ACTION'),
            row('Verify GNC MM201; SPEC 33 PRO; RNDZ NAV ENA if needed','DPS',info='From MM202 select OPS201; if already MM201 do not repeat it. Select the actual target first. ITEM 1 EXEC only if not enabled; confirm range, rate and vector.',kind='ACTION'),
            row('Select Ku rendezvous radar and verify acquisition','A7U',info='Confirm antenna deployed and radar range in SPEC33; do not approach with invalid navigation.',kind='CHECK'),
            row('A7A3 SYSTEM POWER MN A/B ON (hold); PSU POWER A/B ON','A7A3',kind='ACTION'),
            *[switch('A8A3',f'CONTROL PANEL POWER {name}','ON') for name in ('A','B','C')],
            *[switch('A8A3',f'HEATERS/DCU POWER {name}','ON') for name in ('H1','H2/DCU','H3/DCU')],
            *[switch('A8A3',f'APDS POWER {name}','ON') for name in ('ADS','BDS','CDS')],
            row('Press APDS POWER ON; verify ring aligned and hooks open','A8A3',kind='ACTION'), row('SM DISP 167: verify DOCKING STATUS','DPS',kind='CHECK'),
            row('APDS CIRC PROT OFF; RING OUT; wait actual extension','A8A3',kind='ACTION'), row('Verify ring ready; APDS POWER OFF then ON','A8A3',kind='CHECK'),
            row('Approach target along planned corridor; monitor range/rate','A6U',info='Use VERN, pulse translation and rendezvous/DAP as planned. Near final 30 ft approach at about 0.1 ft/s only when aligned and cleared. NO-GO for failed power, capture or damping.',kind='ACTION'),
            row('Verify actual INITIAL CONTACT then CAPTURE','A8A3',kind='CHECK'), row('SM167 monitor damping and petal positions stable 60 s','DPS',kind='CHECK'),
            row('After damping off and petal stable 30 s, FIXER OFF','A8A3',kind='ACTION'),
            row('RING IN; wait ring aligned, then continue to READY TO HOOK','A8A3',info='Monitor SM167 motor command and petal position. Follow actual state, do not issue commands against a moving or unaligned ring.',kind='ACTION'),
            row('Verify both hook sets CLOSED and interface sealed','A8A3',info='CLOSE HOOKS only when READY TO HOOK and not closing automatically. Confirm actual rigid docking before unloading capture latches.',kind='CHECK'),
            row('Perform latch unload and final ring retraction','A8A3',info='CIRC PROT OFF, RING OUT briefly to unload, POWER ON, OPEN LATCHES, RING IN; verify FINAL POSITION then POWER OFF.',kind='ACTION'),
            row('Verify hard dock; safing and hatch leak checks','DPS',info='Use actual docked state and pressure. Crew transfer and full station habitat procedures are not implemented.',kind='CHECK')]


def mission_orbit_cards(mission):
    if mission == 'STS-1':
        return {'OFT-1 flight tests': [row('Verify DFI pallet remains secured; no RMS or deployable payload','PLB',kind='CHECK'), row('Door operation test only if planned; verify latches and thermal limits','R13L',kind='CHECK'), row('Monitor C&W, EPS, propellants and planned thermal attitude','DPS',info='DFI is passive in SSV. Nominal STS-1 flight test measurements cannot be reproduced by opening a payload control page.',kind='CHECK')]}
    if mission == 'STS-3':
        return {'OFT-3 orbit and RMS review': [row('Verify DFI pallet and installed RMS; OSS-1 is absent','PLB',info='Mission JSON installs the port RMS but only passive DFI payloads. Real OSS-1 operations are unavailable.',kind='CHECK'), row('Monitor thermal attitude, EPS, C&W and consumables','DPS',kind='CHECK'), row('RMS test only if desired using actual arm clearance and no payload','A8U',info='Do not attempt historical OSS-1 grapple with the simulated DFI pallet.',kind='CHECK')]}
    if mission == 'STS-8':
        return {'RMS activation': rms_activate(), 'PFTA operations': [*grapple_payload('PFTA'), row('Raise payload slowly clear; run planned FCS/RMS test in PL mode','A8A1',info='Move within clear path only; monitor ADI and RCS response. Real LSS damping and exact AUTO 1-4 trajectories are not simulated/verified.',kind='ACTION'), row('Return PFTA accurately to bay support; verify ready to latch','A6U',kind='CHECK'), *retention_latches(5,'LATCH'), row('After actual retention, Ctrl+Backspace release EE','A8A1',kind='ACTION'), row('Repeat with alternate fixture only for planned test','A8A1',kind='CHECK')], 'RMS stow': rms_stow()}
    if mission == 'STS-26R':
        return {'IUS TDRS deployment': ius_deployment()}
    if mission == 'STS-31':
        return {'RMS activation': rms_activate(), 'HST deployment': [row('HST Deploy MFD: HST MAIN POWER ACT after venting and GO','MFD',kind='ACTION'), *grapple_payload('HST'), row('HST Deploy MFD: HST INTERNAL POWER ACT before lifting clear','MFD',info='Switch to internal power while still retained by orbiter and verify actual HST state. This is irreversible.',kind='ACTION'), row('Lift HST slowly clear; use HST Deploy MFD for arrays and antennas','MFD',info='Wait for each action to complete and read any actual BLOCKED reason. Confirm safe deployment attitude.',kind='ACTION'), row('Verify release conditions and HST internal power','MFD',kind='CHECK'), manual_action('Ctrl+Backspace release HST; move arm clear and separate orbiter','A8A1',info='Irreversible. Confirm physical separation; use planned RCS separation without time acceleration.'), row('HST Deploy MFD: APERTURE DOOR only after release and GO','MFD',info='Check actual Sun angle and state. Monitor HST independently.',kind='ACTION')], 'RMS stow': rms_stow()}
    if mission in ('STS-76','STS-101'):
        target = 'Mir' if mission == 'STS-76' else 'ISS'
        return {f'{target} rendezvous and docking': docking(target), f'{target} departure': [row('Complete planned hatch leak/safing and verify station departure GO','A8A3',kind='CHECK'), row('Prepare APDS power and planned undocking attitude','A8A3',info='Verify safe corridor, active rendezvous navigation and actual station configuration.',kind='CHECK'), row('APDS OPEN HOOKS when cleared; monitor physical separation','A8A3',kind='ACTION'), row('Back away using planned relative trajectory; confirm safe range/rate','A6U',kind='ACTION'), row('Safing: verify actual APDS and RCS condition before deorbit','DPS',kind='CHECK')]}
    if mission == 'STS-107':
        return {'SPACEHAB operations': [row('Verify Spacehab, tunnel, FREESTAR and OARE remain secured','PLB',kind='CHECK'), row('Monitor thermal attitude, consumables, EPS and C&W each crew shift','DPS',info='Real experiments have no working electronics in SSV. No RMS or ODS operations are applicable.',kind='CHECK')]}
    return {}


def oms_setup(first):
    mode = '104' if first else '105'
    initial = ([system('Verify automatic MM104 (no OPS 104 PRO)','GNC','MM','104','Verify ET separated and standard insertion requires OMS-1.','GATE')] if first else
               [dps_action('If MM104 select OPS 105 PRO','104','OPS 105 PRO','Use GNC keyboard. If already MM105, PRO to skip repeat command. Standard insertion completes OMS-1 first.'), system('Verify actual MM105','GNC','MM','105','Confirm ET physically separated; verify insertion guidance.','GATE')])
    return [*initial,
            system('Check preloaded mission TIG and engine selection; LOAD promptly', 'GNC','OMS_GUIDANCE','', 'MNVR shows mission I-loads. Verify selected engines and targeting; do not enter generic values.'),
            dps_action('ITEM 22 EXEC - LOAD now',mode,'ITEM 22 EXEC','LOAD computes burn attitude and VGO from selected mission solution.'),
            system('Verify computed target, TIG and burn attitude', 'GNC','OMS_GUIDANCE','', 'Compare MNVR attitude/target to mission. Proceed directly to attitude command.'),
            *[row(f'C3 DAP {label}','C3',f'C3:C3_PBI{number}','SELECTED','Verify DAP selection.','ACTION') for label,number in (('B',2),('PRI',10),('ROLL DISC RATE',16),('PITCH DISC RATE',17),('YAW DISC RATE',18))],
            system('Verify B / PRI / DISC RATE and actual rate', 'C3','DAP_B_PRI','READY', 'SSV default B1 is 0.5 deg/s for OMS burns; A1 is 0.2. Verify actual rate. Historical STS-1 used manual PRI/PULSE preorientation.', 'CHECK'),
            row('C3 DAP AUTO','C3','C3:C3_PBI3','SELECTED','Establish AUTO before ITEM27; avoid FREE unless manual preorientation is required.','ACTION'),
            dps_action('ITEM 27 EXEC - command attitude immediately',mode,'ITEM 27 EXEC','Start now; next INFO shows angle, rate, minimum turn time and TTIG. Use the existing B profile, not a changed I-load.'),
            dps_action('ITEM 23 EXEC - TIMER',mode,'ITEM 23 EXEC','Start timer after LOAD and attitude command; verify time remaining.'),
            switch('F6','ADI ATTITUDE','INRTL'), switch('F8','ADI ATTITUDE','INRTL'),
            switch('R2','MPS PRPLT DUMP SEQUENCE','GPC', 'Check actual dump configuration. Do not stop a nominal automatic dump.'),
            system('Check attitude progress and time remaining','DAP','OMS_ORIENT','', 'Manual preorientation requires powered F6/F8 controllers, PRI/PULSE and ADI/CRT comparison. Return to B/PRI/AUTO and ITEM27. Low margin requires immediate action.'),
            ]


def oms_burn(first, mission=''):
    mode, next_mode = ('104','105') if first else ('105','106')
    return [system('Verify selected OMS engines, propellant and actual feed', 'DPS','RCS_FEED','', 'Check OMS selected engines, chamber/feed pressures and mission conditions on GNC SYS SUMM 2; verify tank/He isolation.'),
            switch('F6','FLT CNTLR POWER','ON'), switch('F8','FLT CNTLR POWER','ON'),
            row('Confirm actual TIG and which engines should arm now','GNC',info='Arm selected engines at planned TIG-2 min, promptly if less than 120 s. If already armed, retain selected engines. PRO skips unselected engine only.',kind='CHECK'),
            row('Selected LEFT OMS ENG - ARM/PRESS or retain armed','C3','C3:OMS ENG LEFT','ARM/PRESS','After preceding condition check; PRO skips only unselected engine.','ACTION'),
            row('Selected RIGHT OMS ENG - ARM/PRESS or retain armed','C3','C3:OMS ENG RIGHT','ARM/PRESS','After preceding condition check; PRO skips only unselected engine.','ACTION'),
            system('Verify actual burn attitude within 5 deg', 'GNC','OMS_ATT','WITHIN 5 DEG','Cross-check ADI INRTL with MNVR and DAP. If unsafe follow mission contingencies; never modify TIG or force higher DAP rate.', 'GATE'),
            system('Verify live TIG and command window before EXEC','GNC','OMS_GUIDANCE','','Verify selected engines, target and pressure. Wait for permissible TIG window, normally -15 seconds.','CHECK'),
            dps_action('TIG-15 s: EXEC to command burn',mode,'EXEC','Use GNC keyboard. Wait for actual accepted command; monitor real thrust and residuals.','ACTION_GATE'),
            system('Monitor actual ignition and OMS thrust', 'DPS','OMS_THRUST','', 'Monitor Pc, VGO, attitude and guidance. Wait for actual cutoff.'),
            system('WAIT - actual OMS cutoff and zero engine thrust', 'DPS','OMS_CUTOFF','COMPLETE', 'Wait until guidance reports BurnCompleted AND both engine thrust levels are zero. Do not use absence of thrust before ignition as cutoff.', 'GATE'),
            row('OMS ENG LEFT - OFF after actual cutoff','C3','C3:OMS ENG LEFT','OFF','Verify actual cutoff and residual VGO before action.','ACTION'),
            row('OMS ENG RIGHT - OFF after actual cutoff','C3','C3:OMS ENG RIGHT','OFF','Verify actual cutoff and residual VGO before action.','ACTION'),
            row('Verify achieved orbit, VGO residuals and attitude', 'GNC',kind='CHECK'),
            *([] if first and mission == 'STS-1' else [switch('F6','FLT CNTLR POWER','OFF')]), switch('F8','FLT CNTLR POWER','OFF'),
            dps_action(f'If MM{mode} select OPS {next_mode} PRO',mode,f'OPS {next_mode} PRO','Use GNC keyboard only after actual cutoff and mission residual checks. If already in target mode, PRO to skip repeat command.'),
            system(f'Verify actual MM{next_mode}','GNC','MM',next_mode,'Verify selected major mode.','GATE')]


def oms_insertion(first, apu='APU Shutdown', doors='ET Umbilical Doors', mission=''):
    steps = oms_setup(first)
    if not first:
        steps += [nested(apu,'After setup and start of maneuver, PRO if enough time to complete before TIG. FAIL defers until actual OMS-2 completion.',True),
                  nested('MPS Power Down','Only after actual dump/stow; PRO if time permits. FAIL defers until actual OMS-2 completion.',True),
                  nested(doors,'Only after MPS safing, PRO if time permits. FAIL defers until actual OMS-2 completion.',True)]
    return steps + oms_burn(first, mission)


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
        dps_action('OPS 201 PRO from MM106','106','OPS 201 PRO','After coast and insertion checks, select OPS 201 on GNC keyboard. If already MM201 skip repeat command.'), system('Verify actual MM201','GNC','MM','201','Reconfigure displays and SM according to installed GPC simulation.','GATE')],
    'Orbit operations': [system('Verify EPS DC and AC phases', 'F9', 'EPS_DC', '', 'Check bus voltages and AC phases; review fuel cell loads.'),
        system('Verify fuel cells and reactants', 'DPS', 'FUEL_CELLS', '', 'Confirm temperatures, reactants and warnings.'),
        system('Verify RCS feed and DAP', 'DAP', 'RCS_FEED', '', 'Select mission attitude profile; monitor actual rates.'),
        row('Prepare payload bay doors on SM OPS 202 if required', 'DPS', info='Confirm PLBD control STOP before selecting auto mode. Verify actual door and latch indications. Use installed mission payload procedures.'),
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
    # Upstream smoke-test pages are available manually only in every mission.
    for i in range(1, group.nrows):
        if str(group.cell_value(i,0)) in ('HUD Power Test','Liftoff Event Test'):
            group_table.write(i, 3, '')
            group_table.write(i, 5, 0)
            group_table.write(i, 6, 0)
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
            if re.search(r'^\s*(?:CHECK|VERIFY|MONITOR|WAIT|CONFIRM|ENSURE)\b|\s-\s*(?:CHECK|VERIFY)\b', text, re.I):
                target.write(i, 10, 0)
                target.write(i, 14, 'CHECK')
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
    for old, reserved in (('HUD Power Test','Reserved legacy HUD'), ('Liftoff Event Test','Reserved legacy liftoff')):
        if old in names:
            replace_sheet(old,[row('Retired diagnostic card. CLOSE or PRO to continue.',kind='CHECK')])
            group_table.write(names[old],0,reserved)
            book.get_sheet(original.sheet_names().index(old)).name = reserved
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
            replace_sheet(name, oms_insertion(name == 'OMS-1 Burn',mission=destination.stem))
    if 'OMS 2 Burn Setup' in names:
        schedule('OMS 2 Burn Setup', 'OMS1_MODE')
        replace('Ingress Switch Check',301,row('Check actual TK5 cryogenic indications','DPS',info='The Endeavour A15 panel in this mission has no TK5 heater controls; use applicable cryogenic indications.',kind='CHECK'))
        for idx in range(302,305):
            replace('Ingress Switch Check',idx,['']*15)
        replace('Ingress Switch Check',374,row('Verify mission cryogenic configuration','DPS',info='STS-126 has no cryogenic pallet; pallet tanks 10-13 are not installed.',kind='CHECK'))
        for idx in range(375,390):
            replace('Ingress Switch Check',idx,['']*15)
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
            replace('T-32 PASS BFS Xfer Prep', 5, row('Historical GPC memory transfer - review only', 'DPS', info='ITEM 25 is not modeled in SSV GPC MEMORY. Skip the historical command; verify display/GPC configuration.',kind='CHECK'))
        for idx in (2,3,9,17,19,26,27,28):
            replace('Config GPCs for OPS 2',idx,row('Historical GPC memory/file configuration - review only','DPS',info='The simplified SSV GPC does not implement these memory configuration, BFS mode or TFL transfer commands. Verify the intended CRT mode/display, then continue.',kind='CHECK'))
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
    for name, items in ((apu_name, apu_shutdown(destination.stem)), ('MPS Power Down', mps_safing()), (doors_name, et_doors())):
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
        replace_sheet('OMS 2 Burn', oms_burn(False,destination.stem))
        replace_sheet('OMS 2 Burn Prep and Mnvr', [system('Verify loaded maneuver and attitude command', 'GNC','OMS_ORIENT','', 'If not set, open OMS 2 Burn Setup before burn.'), nested('OMS 2 Burn','Review burn card when ready.')])
        replace('Ascent Procedures', 14, nested('OMS 2 Burn Setup','Direct insertion: prioritize early LOAD and ITEM 27.'))
    if not ({'OMS-2 Burn', 'OMS 2 Burn Setup'} & names.keys()):
        if destination.stem in ('STS-101','STS-31'):
            extras['Insertion Burn Setup'] = [dps_action('Direct insertion: OPS 105 PRO from MM104','104','OPS 105 PRO','Verify ET separation and no OMS-1 in mission plan. If already MM105 skip repeat command.'),system('Verify actual MM105','GNC','MM','105','Confirm insertion guidance.','GATE')]
        else:
            extras['Insertion Burn Setup'] = [row('Confirm standard or direct insertion in mission plan','GNC',info='Standard: PRO the OMS-1 child. Direct: FAIL the OMS-1 child and continue to MM105.'), nested('OMS-1 Burn','PRO if planned OMS-1; FAIL for direct insertion.'), dps_action('If MM104 select OPS 105 PRO','104','OPS 105 PRO','If already MM105 skip repeated command.'),system('Verify actual MM105','GNC','MM','105','Confirm insertion guidance.','GATE')]
            extras['OMS-1 Burn'] = oms_insertion(True,mission=destination.stem)
        extras['OMS-2 Followup'] = oms_insertion(False,mission=destination.stem)
        extras['APU HYD Start'] = apu_start()
        extras['OMS and boiler readiness'] = [manual_action('Selected OMS ENG LEFT - ARM/PRESS at prescribed time','C3','C3:OMS ENG LEFT','ARM/PRESS','Confirm planned engine selection and pressure; for user missions use mission timing.'), manual_action('Selected OMS ENG RIGHT - ARM/PRESS at prescribed time','C3','C3:OMS ENG RIGHT','ARM/PRESS','Confirm planned engine selection and pressure; for user missions use mission timing.'), *[switch('R2',f'BOILER N2 SUPPLY {i}','ON') for i in range(1,4)]]
    extras.update(PHASE_PROCEDURES)
    ascent_monitor = [row('At liftoff confirm major mode 102 and guidance AUTO','DPS',kind='CHECK'),
                      row('Monitor roll program, chamber pressure and throttle schedule','DPS',info='Use actual mission trajectory and Pc; monitor rate, guidance and engine warning indications. Do not copy another mission throttle schedule.',kind='CHECK'),
                      system('Verify actual SRB separation and second-stage flight','DPS','SRB','SEPARATED','Confirm separation and stable flight; monitor MM103 and engine status.','GATE'),
                      row('Monitor OMS assist if enabled by mission I-load','DPS',info='Actual assist configuration and thrust are mission-specific. Do not command a separate burn solely for ascent checklist.',kind='CHECK'),
                      row('Monitor ascent guidance, achieved velocity and MECO','DPS',info='Confirm engine shutdown and safe rates from actual indications; proceed only after MECO.',kind='CHECK')]
    # The compact upstream missions already have a separate Post MECO procedure.
    extras['Ascent and separation'] = ascent_monitor if 'Post MECO' in names else [*ascent_monitor,
        system('Verify actual ET separation','DPS','ET','SEPARATED','Confirm automatic separation, safe rates and MM104.','GATE'),
        row('Prepare insertion targeting immediately at MM104','GNC',info='Open the insertion procedure; verify planned standard/direct insertion and perform LOAD and attitude command promptly.',kind='CHECK')]
    mission_cards = mission_orbit_cards(destination.stem)
    if source.name == 'SSV Default Checklist.xls' and destination.stem == 'SSV Default Checklist':
        mission_cards = {'RMS activation': rms_activate(), 'RMS stow': rms_stow(), 'ODS rendezvous and docking': docking('selected station')}
    plbd = next((name for name in ('PLB Doors','PLB Doors and Ku','Config for PLBD Ops') if name in names), None)
    if plbd is None:
        plbd = 'Payload bay doors and radiators'
        extras[plbd] = plbd_open(destination.stem in ('STS-101','STS-31'))
    else:
        group_table.write(names[plbd], 10, 'ONCE')
        if 'Open PLBDs' in names:
            group_table.write(names['Open PLBDs'], 10, 'ONCE')
        else:
            replace_sheet(plbd, plbd_open('Ku' in plbd))
    mission_sequence = [nested(name,'PRO when the mission calls for this operation. FAIL to defer; the card remains available through NAV.') for name in mission_cards]
    if destination.stem == 'SSV Default Checklist':
        for step in mission_sequence:
            step[8] = 'CFG:RMS' if step[11].startswith('RMS') else 'CFG:ODS'
            step[10] = 0
    if destination.stem == 'STS-126':
        # Native mission cards are linked explicitly, without replaying payload actions automatically.
        mission_sequence = [nested(name, 'PRO when the mission plan requires this; FAIL to defer to NAV.') for name in ('Go for Orbit Ops','Aft Flt Station for Rndz','Docking Mech Initialization','Docking Mech Powerup','Docking Prep','Docking Sequence') if name in names]
        mission_sequence += [row('OBSS hand-offs only when the station arm is actually available','A8U',info='Mission JSON installs the OBSS at starboard pedestals. Native OBSS and ROEU pages are available in NAV. Station manipulator and complete EVA operations may be unavailable.',kind='CHECK'), nested('Configure for Separation','When cleared for departure; FAIL to defer.')]
    extras['Orbit operations'] = [*PHASE_PROCEDURES['Orbit operations'][:3], nested(plbd,'PRO if mission requires opening payload bay. FAIL if mission does not require opening; confirm payload and thermal constraints.'), *mission_sequence, *PHASE_PROCEDURES['Orbit operations'][4:]]
    extras['Deferred safing'] = [nested(apu_name,'Complete pending APU/HYD shutdown.'), nested('MPS Power Down','Complete pending MPS safing before doors.'), nested(doors_name,'Complete pending ET umbilical closure.')]
    extras['Post insertion and coast'] = [*PHASE_PROCEDURES['Post insertion and coast'][:2], nested(apu_name,'If complete this step returns immediately; otherwise continue shutdown.'), nested('MPS Power Down','Complete pending MPS safing.'), nested(doors_name,'Complete pending ET umbilical closure.'), *PHASE_PROCEDURES['Post insertion and coast'][4:]]
    extras.update(mission_cards)  # preserve previous group indices used by save/load
    if source.name == 'SSV Default Checklist.xls':
        extras['MPS launch preparation'] = [row('Verify MPS readiness at prescribed countdown point','R2',kind='CHECK'),
                    *[switch('R2',f'MPS He ISOLATION {bank} {engine}','OPEN') for bank in ('A','B') for engine in ('LEFT','CTR','RIGHT')],
                    switch('R2','MPS PNEUMATICS He ISOL','OPEN'), row('Confirm actual main propulsion pressure and nominal launch readiness','DPS',kind='CHECK')]
    if 'T-2m30 Clear CW and Suit' not in names:
        extras['Final launch readiness'] = [system('Verify actual hydraulic pressure before launch','DPS','HYD_PRESS','ALL >=2800 PSI','Check temperatures, warnings and hydraulic leaks.','GATE'),
                 system('Verify all actual APU speeds','DPS','APU_SPEED','ALL IN RANGE','Confirm ready indications and no unexpected faults.','GATE'),
                 row('Confirm MM101, flight computers, launch AUTO and actual C&W','DPS',info='Do not reenter OPS101 if already active. Verify both displays and identify alarms before acknowledging.',kind='CHECK'),
                 row('At launch commit confirm mission GO and monitor sequencer','DPS',kind='CHECK')]
    extras.update(build_bfs_procedures())  # appended after all legacy groups so existing group indices stay unchanged
    for i, (name, items) in enumerate(extras.items(), group.nrows):
        event = PHASE_EVENTS.get(name, '')
        if name == 'Insertion Burn Setup': event = 'OMS1_MODE'
        if name in ('APU HYD Start','OMS and boiler readiness'): event = 'MISSION_TIME'
        if name in ('MPS launch preparation','Final launch readiness'): event = 'MISSION_TIME'
        if name == 'Deferred safing': event = 'OMS2_COMPLETE'
        if name == 'OMS-2 Followup': event = 'OMS2_MODE'
        if name == 'Prelaunch readiness' and ('Post MECO' in names or 'OMS 2 Burn Setup' in names): event = ''
        if name == 'Ascent and separation' and 'OMS 2 Burn Setup' in names: event = ''
        if name == 'Post insertion and coast' and 'Post OMS 2' in names: event = 'COAST_MODE'
        time, deadline = {'Prelaunch readiness':(-1800,1800),'OMS and boiler readiness':(-1800,1800),'APU HYD Start':(-300,300),'MPS launch preparation':(-960,120),'Final launch readiness':(-150,150)}.get(name,(0,0))
        for column, value in enumerate([name, time, deadline, event, 'SSV-VIBE', int(bool(event)), 1, 0, '', 0, 'ONCE' if name in ('APU Shutdown','APU HYD Shutdown','MPS Power Down','ET Umbilical Doors','ET Umbilical Door Closure') else '']):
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
