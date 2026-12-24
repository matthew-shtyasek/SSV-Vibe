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


PROCEDURES = {
    'Fork Prelaunch': [row('Verify mission file and launch targeting', info='Use mission-specific PDF and I-loads. Confirm planned OMS Assist and launch configuration.'),
                       row('Verify GPC and display configuration', 'O6', info='Check the mission checklist and DPS indications.'),
                       row('Review nominal EPS configuration', 'R1'),
                       *[switch('R1', f'ESS BUS SOURCE FC {i}', 'ON') for i in range(1, 4)],
                       row('Confirm prelaunch APU/HYD readiness', 'R2', info='Use Fork APU HYD Start at the prescribed time, not before.'),
                       row('Confirm crew and launch commit conditions', info='Use mission PDF and monitor launch sequence.')],
    'Fork Ascent MECO ET': [row('Monitor flight guidance and engine status', 'DPS'),
                           row('Confirm SRB separation by actual indications', 'DPS'),
                           row('Confirm MECO and transition sequence', 'DPS'),
                           row('Confirm ET release and separation translation', info='Verify physical separation and MM104. Do not command extra jets solely to match guidance DV.'),
                           row('Verify attitude rates and RCS availability', 'DAP')],
    'Fork Post Insertion': [row('Confirm stable attitude and rates', 'DAP'),
                           row('Verify ET umbilical doors and MPS status', 'R2'),
                           row('Review planned OMS insertion maneuver', 'GNC'),
                           row('Check orbit state and propellant quantities', 'DPS'),
                           row('Configure orbit systems per mission PDF')],
    'Fork OMS Maneuver': [row('Confirm maneuver type and mission target', 'GNC', info='Use the mission-specific OMS-1, OMS-2 or later burn plan; no generic TIG or DV is supplied.'),
                          row('Verify loaded TIG, target and guidance', 'DPS'),
                          row('Confirm OMS configuration and DAP', 'DAP'),
                          row('Monitor ignition, attitude and VGO', 'DPS'),
                          row('Confirm cutoff and residuals', 'DPS'),
                          row('Review resulting orbit and propellant quantities')],
    'Fork Orbit Operations': [row('Verify nominal EPS and fuel cell indications', 'R1'),
                              row('Verify RCS quantity, DAP mode and attitude', 'A6U'),
                              row('Confirm PLB doors and radiator configuration', 'R13L'),
                              row('Review CCTV monitor power and brightness', 'A3'),
                              row('If RMS installed, verify arm status and payload constraints', 'A8U', info='Use the mission PDF; no arm movement is initiated by the checklist.')],
    'Fork EPS Nominal': [row('Nominal three-cell configuration only', 'R1', info='For degraded power use Procedures_checklist_RU.pdf and EPS indications.'),
                         *[switch('R1', f'ESS BUS SOURCE FC {i}', 'ON') for i in range(1, 4)],
                         row('Check main, essential and AC bus indications', 'F9'),
                         row('Check fuel cell loads, reactants and warnings', 'DPS'),
                         row('Review powerdown requirement if a fuel cell is lost', info='Follow the documented powerdown procedure; do not assume three-cell configuration.')],
    'Fork APU HYD Start': [row('At the mission-specified APU start point', 'R2', info='Perform boiler and hydraulic readiness steps in the mission PDF.'),
                          *[switch('R2', f'APU CNTLR PWR {i}', 'ON') for i in range(1, 4)],
                          *[switch('R2', f'APU FUEL TK VLV {i}', 'OPEN') for i in range(1, 4)],
                          *[switch('R2', f'HYD MAIN PUMP PRESS {i}', 'LOW') for i in range(1, 4)],
                          row('Verify boiler supply, controller and water', 'R2'),
                          *[switch('R2', f'APU OPERATE {i}', 'START/RUN') for i in range(1, 4)],
                          row('Confirm actual APU speeds and temperatures', 'DPS'),
                          row('Set pressure mode at the proper phase', 'R2'),
                          row('Confirm actual hydraulic pressures and leak status', 'DPS')],
    'Fork Deorbit Entry': [row('Verify mission-specific deorbit solution', 'GNC'),
                           row('Verify RCS, OMS and DAP configuration', 'DAP'),
                           row('Complete planned APU/HYD and cabin preparation', 'R2'),
                           row('Verify deorbit ignition, VGO and cutoff', 'DPS'),
                           row('Confirm entry interface and OPS mode', 'DPS'),
                           row('Monitor hydraulic power, guidance and energy', 'DPS')],
    'Fork Approach Landing': [row('Confirm landing runway and guidance', 'HUD'),
                              row('Confirm hydraulic pressure and APU operation', 'DPS'),
                              row('Monitor TAEM, approach and speedbrake', 'HUD'),
                              row('Arm and deploy landing gear per mission procedure', 'F6/F8'),
                              row('Confirm touchdown and gear indications', 'HUD'),
                              row('If installed, use drag chute per procedure', 'F3/F4'),
                              row('Verify safe rollout and braking')],
    'Fork Postlanding Safing': [row('Confirm vehicle stopped and safe', 'F6/F8'),
                               row('Complete APU/HYD shutdown per mission procedure', 'R2'),
                               row('Confirm APU speed, fuel valves and pressures', 'DPS'),
                               row('Review EPS load and ground configuration', 'R1'),
                               row('Save scenario and retain flight report')],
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
    mapped = manual = 0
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
    for i, (name, items) in enumerate(PROCEDURES.items(), group.nrows):
        for column, value in enumerate([name, 0, 0, '', 'SSV-VIBE', 0, 1, 0, '', 0]):
            group_table.write(i, column, value)
        page = book.add_sheet(name)
        for column, value in enumerate(headers):
            page.write(0, column, value)
        for line, item in enumerate(items, 1):
            for column, value in enumerate(item):
                page.write(line, column, value)
    book.save(str(destination))
    return mapped, manual


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('upstream_checklists', type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    dest = root / 'Doc/SSV/Checklists'
    panels = root / 'Orbitersdk/Space Shuttle Vessel/OV/vc'
    totals = [0, 0]
    for source in sorted(args.upstream_checklists.glob('*.xls')):
        result = adapt(source, dest / source.name, panels)
        totals = [a + b for a, b in zip(totals, result)]
    # STS-101 and STS-31 use generic, manually selected groups; no other mission's
    # historical target, time schedule or I-load is assigned to them.
    for mission in ('STS-101', 'STS-31'):
        adapt(args.upstream_checklists / 'SSV Default Checklist.xls', dest / (mission + '.xls'), panels)
    print(f'Unqualified controls mapped: {totals[0]}; left manual: {totals[1]}')


if __name__ == '__main__':
    main()
