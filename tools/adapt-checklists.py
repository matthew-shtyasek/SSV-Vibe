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
    # Mission-specific insertion sequence. These are software mode events,
    # not invented historical TIGs. The GNC solution supplies actual burn data.
    names = {str(group.cell_value(i, 0)): i for i in range(1, group.nrows)}
    schedule = {'OMS-1 Burn': 'OMS1_MODE', 'OMS-2 Burn': 'OMS2_MODE' if 'OMS-1 Burn' in names else 'OMS1_MODE',
                'OMS 2 Burn Setup': 'OMS1_MODE', 'Post OMS 2': 'OMS2_COMPLETE'}
    for name, event in schedule.items():
        if name in names:
            index = names[name]
            for col, value in ((1, 0), (2, 0), (3, event), (5, 1)):
                group_table.write(index, col, value)

    for name in ('OMS-1 Burn', 'OMS-2 Burn'):
        if name not in original.sheet_names():
            continue
        sheet = original.sheet_by_name(name)
        target = book.get_sheet(original.sheet_names().index(name))
        # Preserve the existing indices while replacing unsafe placeholders
        # with an explicit verification of the loaded mission GNC solution.
        for i in range(1, sheet.nrows):
            text = str(sheet.cell_value(i, 0))
            if text.startswith('ITEM 6 +'):
                target.write(i, 0, 'Verify mission OMS trim on MNVR')
                target.write(i, 7, 'Use the mission-specific trim and I-loads; compare with GNC and the mission procedure.')
            elif text.startswith('ITEM 10 +'):
                target.write(i, 0, 'Verify mission TIG on MNVR')
                target.write(i, 7, 'Use the mission I-load target and planned TIG. Do not enter a generic time.')
            elif text.startswith('ITEM 19 +'):
                target.write(i, 0, 'Verify the mission PEG-4 or delta-V target')
                target.write(i, 7, 'Verify targeting solution against the mission plan; do not use a generic delta-V estimate.')
            elif text.startswith('ITEM 23 EXEC'):
                target.write(i, 0, 'Verify loaded TIG and time remaining')
                target.write(i, 7, 'Use INFO for live TIG time remaining and residual VGO. Start maneuver preparation early.')
                target.write(i, 8, 'SYS:OMS_GUIDANCE')
            elif text.startswith('MANEUVER manually'):
                target.write(i, 7, 'Use INFO for actual attitude error and estimated turn time. Begin early; if turn time exceeds remaining TIG, reassess with mission guidance.')
                target.write(i, 8, 'SYS:OMS_ORIENT')
            elif 'TIG-15 s: EXEC' in text:
                target.write(i, 7, 'Verify actual attitude, TIG and target; press EXEC at the time prescribed by mission procedure. Monitor actual ignition, VGO and cutoff on MNVR before engine safing.')
                target.write(i, 8, 'SYS:OMS_GUIDANCE')
            elif text.startswith('OMS ENG') and 'burn complete' in text:
                target.write(i, 10, 0)
                target.write(i, 7, 'Confirm actual cutoff, VGO and residual error before the switch action; then confirm switch position manually.')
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
        next_group = sheet.cell_value(last, 11) if sheet.ncols > 11 else ''
        if next_group:
            target.write(last, 11, '')
        additions = [system('Confirm actual APU rundown and pressure decay', 'DPS', 'APU_SPEED', '', 'Check APU speed and HYD pressure indications; follow any unexpected caution or warning.'),
                     row('Acknowledge MASTER ALARM if required', 'F2/F4', info='After identifying the expected hydraulic shutdown warning, acknowledge the master alarm. Investigate active unexpected faults; do not suppress them.')]
        additions[-1][11] = next_group
        for i, item in enumerate(additions, sheet.nrows):
            for col, value in enumerate(item):
                target.write(i, col, value)
    for i, (name, items) in enumerate(PROCEDURES.items(), group.nrows):
        event = 'OMS2_COMPLETE' if name == 'Fork Post Insertion' and 'Post OMS 2' not in names else ('OMS1_MODE' if name == 'Fork OMS Maneuver' and not ({'OMS-2 Burn', 'OMS 2 Burn Setup'} & names.keys()) else '')
        for column, value in enumerate([name, 0, 0, event, 'SSV-VIBE', int(bool(event)), 1, 0, '', 0]):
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
