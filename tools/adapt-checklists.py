"""Append manually selected fork procedures to the upstream XLS workbooks.

Requires xlrd 2.x and xlutils/xlwt. Use the original upstream workbooks as inputs
and regenerate into Doc/SSV/Checklists when updating the upstream data revision.
"""
from pathlib import Path
import argparse
import re
import xlrd
from xlutils.copy import copy


def row(text, panel='', item='', position='', info=''):
    return [text, '', '', panel, '', '', '', info, item, position, int(bool(item)), '', '', '']


def switch(panel, name, position, info='Check the actual switch and system response; confirm indications separately.'):
    return row(f'{name} - {position}', panel, f'{panel}:{name}', position, info)


def system(text, panel, name, target='', info=''):
    # A blank target is an indication for manual interpretation, never auto-completed.
    if name == 'MM' and target:
        target = 'MM' + target  # preserve label rather than numeric switch position
    result = row(text, panel, f'SYS:{name}', target, info)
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


def oms_insertion(first, standard):
    mode = '104' if first else '105'
    initial = 'Verify automatic MM104; no OPS 104 PRO' if first else 'If MM104 select OPS 105 PRO; verify MM105'
    next_mode = '105' if first else '106'
    items = [system(initial, 'GNC', 'MM', mode, 'Verify ET physically separated. Confirm mission insertion profile; OPS 105 only from MM104 after a planned OMS-1, or for direct insertion.'),
            system('Review mission I-load TIG, engine selection and target', 'GNC', 'OMS_GUIDANCE', '', 'MNVR shows the preloaded TIG and targeting parameters. Verify against the mission plan; do not enter a generic time, delta-V or roll angle.'),
            row('ITEM 22 EXEC - LOAD', 'GNC', info='LOAD computes burn attitude and VGO from the selected mission solution. If already loaded, verify it matches the intended burn.'),
            system('Verify computed target, TIG, attitude and VGO', 'GNC', 'OMS_GUIDANCE', '', 'Check MNVR and engine selection; use INFO for live TTIG and VGO in ft/s.'),
            row('ITEM 23 EXEC - TIMER', 'GNC', info='Start timer after LOAD; verify time remaining on MNVR.'),
            row('DAP - AUTO / PRI / DISC RATE', 'C3', info='Establish AUTO for immediate burn-attitude maneuver. Do not select FREE unless a manual maneuver is specifically needed.'),
            system('ITEM 27 EXEC - begin AUTO maneuver now', 'GNC', 'OMS_ORIENT', '', 'Start as early as possible. INFO shows actual attitude error and minimum turn time; START NOW indicates little time to settle.'),
            row('Check MPS propellant dump configuration', 'R2', info='Verify MPS PRPLT DUMP SEQUENCE GPC and actual dump status per mission. Do not stop a nominal automatic dump or power down early.'),
            system('Check maneuver progress and time remaining', 'DAP', 'OMS_ORIENT', '', 'Manual preorientation only if needed and safe per mission; CDR/PLT controller power ON, INRTL ADI, FREE/PRI/PULSE for manual maneuver, then AUTO and ITEM 27 again.'),
            switch('F6', 'ADI ATTITUDE', 'INRTL'), switch('F8', 'ADI ATTITUDE', 'INRTL'),
            row('Set event timer for actual TIG', 'GNC', info='Use MNVR time-to-go; verify the timer agreed with ITEM 23.'),
            system('Verify RCS feed and DAP operation', 'DAP', 'RCS_FEED', '', 'Check available jets and actual attitude rates.'),
            row('Confirm selected engines and OMS feed/pressure', 'O8', info='Check GNC SYS SUMM 2 and mission engine selection; single-engine burns need only selected engine armed.'),
            system('Verify attitude error and remaining TIG', 'DAP', 'OMS_ORIENT', '', 'If insufficient time, review guidance and procedure; do not change targets or accelerate DAP just to satisfy checklist.'),
            row('Defer APU/HYD safing and ET doors if TIG is near', 'R2', info='OMS-1 priority. After OMS-1 or direct insertion, prepare OMS-2 and establish AUTO first. If time permits use NAV APU Shutdown, then MPS Power Down, then ET Umbilical Doors; CLOSE resumes this card. If not, defer.'),
            row('TIG-2 min: selected LEFT OMS ENG ARM/PRESS', 'C3', 'C3:OMS ENG LEFT', 'ARM/PRESS', 'Only if selected and actual pressure conditions are met; if less than 120 s remain, arm promptly after LOAD and attitude command. Verify manually.'),
            row('TIG-2 min: selected RIGHT OMS ENG ARM/PRESS', 'C3', 'C3:OMS ENG RIGHT', 'ARM/PRESS', 'Only if selected and actual pressure conditions are met; if less than 120 s remain, arm promptly after LOAD and attitude command. Verify manually.'),
            system('TIG-15 s: EXEC; monitor actual ignition and cutoff', 'GNC', 'OMS_GUIDANCE', '', 'Press EXEC in the permitted window. Monitor real engine thrust, VGO, attitude and cutoff; no automatic confirmation from switch position.'),
            row('After actual cutoff: OMS ENG LEFT - OFF', 'C3', 'C3:OMS ENG LEFT', 'OFF', 'Verify cutoff and residuals before safing.'),
            row('After actual cutoff: OMS ENG RIGHT - OFF', 'C3', 'C3:OMS ENG RIGHT', 'OFF', 'Verify cutoff and residuals before safing.'),
            switch('F6', 'FLT CNTLR POWER', 'OFF'), switch('F8', 'FLT CNTLR POWER', 'OFF'),
            system(f'If MM{mode} select OPS {next_mode} PRO; verify MM{next_mode}', 'GNC', 'MM', next_mode, 'Only after actual cutoff and mission residual checks. If already in target mode skip the command.')]
    for idx in (16, 17, 19, 20):
        items[idx][10] = 0  # time/cutoff and engine selection require manual confirmation
    return items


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
    headers = original.sheet_by_index(1).row_values(0)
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
    schedule('OMS-1 Burn', 'OMS1_MODE')
    schedule('OMS-2 Burn', 'OMS2_MODE' if standard else 'OMS1_MODE')
    schedule('Post OMS 2', 'OMS2_COMPLETE')
    if 'Post MECO' in names:
        replace('Post MECO', 9, system('Check live insertion TIG; prioritize MNVR', 'GNC', 'OMS_GUIDANCE', '', 'OMS-1 may be imminent. In MM104 load the burn and begin AUTO maneuver before optional safing. For direct insertion select MM105.'))
        replace('Post MECO', 10, row('Continue to insertion burn procedure', 'GNC', info='Keep APU/HYD available until planned shutdown. Do MPS dump configuration before OMS-1; defer doors until after OMS-1 and only if time permits.'))
    if 'APU Shutdown' in names:
        schedule('APU Shutdown', 'OMS2_COMPLETE')
        # Early safing is a crew-selected interruption of the OMS-2 card only
        # after targeting and attitude maneuver are established.
        page = book.get_sheet(original.sheet_names().index('APU Shutdown'))
        page.write(original.sheet_by_name('APU Shutdown').nrows-1, 11, '')
    if 'ET Umbilical Doors' in names:
        # Do not power down MPS as a consequence of door closure. MPS powerdown
        # and doors are separately selected after the time-critical targeting.
        book.get_sheet(original.sheet_names().index('ET Umbilical Doors')).write(original.sheet_by_name('ET Umbilical Doors').nrows-1, 11, '')
    for name in ('OMS-1 Burn', 'OMS-2 Burn'):
        if name not in names:
            continue
        first = name == 'OMS-1 Burn'
        for index, values in enumerate(oms_insertion(first, standard), 1):
            replace(name, index, values)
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
    # Generic and user-defined missions have no borrowed TIG or target. Their
    # insertion procedure asks the crew to establish the profile explicitly.
    extras = dict(PROCEDURES)
    if not ({'OMS-2 Burn', 'OMS 2 Burn Setup'} & names.keys()):
        if destination.stem in ('STS-101', 'STS-31'):
            extras['Insertion Burn Setup'] = [system('Direct insertion: OPS 105 PRO from MM104', 'GNC', 'MM', '105', 'Verify ET separation and no OMS-1 in the mission plan. If already MM105 do not reenter it.')]
        else:
            extras['Insertion Burn Setup'] = [row('Confirm standard or direct insertion in mission plan', 'GNC', info='Standard: retain MM104 and continue to planned OMS-1 steps below. Direct: after ET separation enter OPS 105 PRO from MM104 and CLOSE this procedure; OMS-2 Followup will be offered. Never reenter the current major mode.'), *oms_insertion(True, True)]
        extras['OMS-2 Followup'] = oms_insertion(False, True)
    if 'MPS Power Down' not in names and 'OMS 2 Burn Setup' not in names:
        extras['MPS Power Down'] = [row('Confirm MECO and scheduled MPS dump complete', 'R2', info='Inspect actual MPS indications before powerdown. MPS PRPLT DUMP SEQUENCE normally GPC. Do not stop a nominal dump.'), *[switch('R2', f'MPS He ISOLATION {bank} {engine}', 'GPC') for bank in ('A','B') for engine in ('LEFT','CTR','RIGHT')], switch('R2','MPS PNEUMATICS He ISOL','GPC'), row('Confirm actual MPS safing indications', 'DPS')]
        extras['ET Umbilical Doors'] = [row('If MPS safing complete and TIG permits, close doors', 'R2', info='Defer until after OMS-2 if time is insufficient.'), switch('R2','ET UMBILICAL DOOR MODE','GPC/MAN'), switch('R2','ET UMBILICAL DOOR CENTERLINE LATCH','STOW'), row('Confirm centerline latches stowed', 'R2'), *[switch('R2', f'ET UMBILICAL DOOR {side} LATCH','RELEASE') for side in ('LEFT','RIGHT')], row('Confirm both latches released', 'R2'), *[switch('R2', f'ET UMBILICAL DOOR {side} DOOR','CLOSE') for side in ('LEFT','RIGHT')], row('Confirm both doors closed', 'R2'), *[switch('R2', f'ET UMBILICAL DOOR {side} LATCH','LATCH') for side in ('LEFT','RIGHT')], row('Confirm both latches engaged', 'R2'), *[switch('R2', f'ET UMBILICAL DOOR {side} {device}','OFF') for device in ('LATCH','DOOR') for side in ('LEFT','RIGHT')], switch('R2','ET UMBILICAL DOOR MODE','GPC')]
        extras['APU HYD Start'] = PROCEDURES['Fork APU HYD Start'][:-1] + [*[switch('R2',f'HYD MAIN PUMP PRESS {i}','NORM') for i in range(1,4)], PROCEDURES['Fork APU HYD Start'][-1]]
        extras['APU Shutdown'] = [row('When mission allows, confirm no further APU/HYD operation needed', 'R2'), *[switch('R2',f'HYD MAIN PUMP PRESS {i}','LOW') for i in range(1,4)], *[switch('R2',f'APU OPERATE {i}','OFF') for i in range(1,4)], *[switch('R2',f'APU FUEL TK VLV {i}','CLOSE') for i in range(1,4)], system('Confirm actual APU rundown and pressure decay','DPS','APU_SPEED','', 'Check actual speeds, hydraulic pressure and warnings. Identify expected alarm then acknowledge MASTER ALARM if required.')]
    extras.update(PHASE_PROCEDURES)
    if 'ET Umbilical Doors' in original.sheet_names():
        sheet = original.sheet_by_name('ET Umbilical Doors')
        target = book.get_sheet(original.sheet_names().index(sheet.name))
        # The existing first row is a timing advisory. Preserve its index and
        # require the MAN position before any of the manual door commands.
        if sheet.nrows > 1 and 'If time allows' in str(sheet.cell_value(1, 0)):
            target.write(1, 0, 'ET UMBILICAL DOOR MODE - GPC/MAN')
            target.write(1, 7, 'If time allows before OMS-2, otherwise after OMS-2. Select GPC/MAN before manual door/latch commands; check actual talkbacks.')
            target.write(1, 8, 'R2:ET UMBILICAL DOOR MODE')
            target.write(1, 9, 'GPC/MAN')
            target.write(1, 10, 1)
    for name in ('APU Shutdown', 'APU HYD Shutdown'):
        if name not in original.sheet_names():
            continue
        sheet = original.sheet_by_name(name)
        target = book.get_sheet(original.sheet_names().index(name))
        # Defer the call to the existing next procedure until actual shutdown
        # indications and acknowledgment of normal alarms have been checked.
        last = sheet.nrows - 1
        next_group = '' if name == 'APU Shutdown' else (sheet.cell_value(last, 11) if sheet.ncols > 11 else '')
        if next_group:
            target.write(last, 11, '')
        additions = [system('Confirm actual APU rundown and pressure decay', 'DPS', 'APU_SPEED', '', 'Check APU speed and HYD pressure indications; follow any unexpected caution or warning.'),
                     row('Acknowledge MASTER ALARM if required', 'F2/F4', info='After identifying the expected hydraulic shutdown warning, acknowledge the master alarm. Investigate active unexpected faults; do not suppress them.')]
        additions[-1][11] = next_group
        for i, item in enumerate(additions, sheet.nrows):
            for col, value in enumerate(item):
                target.write(i, col, value)
    for i, (name, items) in enumerate(extras.items(), group.nrows):
        event = PHASE_EVENTS.get(name, '')
        if name == 'Insertion Burn Setup': event = 'OMS1_MODE'
        if name == 'APU HYD Start': event = 'MISSION_TIME'
        if name == 'APU Shutdown': event = 'OMS2_COMPLETE'
        if name == 'OMS-2 Followup': event = 'OMS2_MODE'
        if name == 'Prelaunch readiness' and ('Post MECO' in names or 'OMS 2 Burn Setup' in names): event = ''
        if name == 'Ascent and separation' and ('Post MECO' in names or 'OMS 2 Burn Setup' in names): event = ''
        if name == 'Post insertion and coast' and 'Post OMS 2' in names: event = 'COAST_MODE'
        for column, value in enumerate([name, -1800 if name == 'Prelaunch readiness' else (-300 if name == 'APU HYD Start' else 0), 1800 if name == 'Prelaunch readiness' else (300 if name == 'APU HYD Start' else 0), event, 'SSV-VIBE', int(bool(event)), 1, 0, '', 0]):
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
