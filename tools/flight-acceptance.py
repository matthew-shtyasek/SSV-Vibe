"""Run unattended acceptance flights in a real, installed Orbiter 2024 (x86)."""
import argparse
import csv
import contextlib
import ctypes
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import time
import uuid
from types import SimpleNamespace


SCENARIOS = 'Space Shuttle Vessel/'
HISTORIC = SCENARIOS + 'Historic missions/'
TRAINING = SCENARIOS + 'Training scenarios/'
TESTING = SCENARIOS + 'Testing scenarios/'
# NASA STS-31 press kit, page 9, independent planned relative velocity and altitude.
STS31_WAYPOINTS = ((9, 160, 605), (15, 313, 2173), (28, 656, 7771), (51, 1155, 25972),
                   (59, 1321, 33823), (126, 4145, 159670), (246, 7153, 341470),
                   (513, 24768, 361988), (519, 24783, 366065))


def action(clock, target, command, *args):
    return (clock, target, command, *args)


def ascent(mission, warp, bfs=False):
    scenario = (TRAINING + 'BFS OPS 1 ascent tracking and engage training.scn' if bfs else
                HISTORIC + ('STS-1/STS-1 T-9 minutes.scn' if mission == 'STS-1' else 'STS-31/STS-31 Launch T-9 minutes.scn'))
    # Accelerate only the initial idle portion of countdown, then return to real time
    # before the T-6:15 crew preparation and keep it through liftoff.
    steps = [action('SIM', 1, 'WARP', 10), action('SIM', 160, 'WARP', 1)]
    # Shipped T-9 scenarios have APU controllers and fuel valves OFF. The R2 FDF
    # procedure starts all three APUs at T-5 and then selects normal pump pressure.
    # All selected controls are operated through their VC switch callbacks.
    for apu in (1, 2, 3):
        steps.extend(action('SIM', 165, 'PANEL', 'R2', f'{switch} {apu}', position, 1)
                     for switch, position in (('APU CNTLR PWR', 0), ('APU FUEL TK VLV', 0),
                                              ('HYD MAIN PUMP PRESS', 1), ('BOILER PWR', 0),
                                              ('BOILER N2 SUPPLY', 0), ('BOILER CNTLR/HTR', 0)))
    steps.extend(action('SIM', 240, 'PANEL', 'R2', f'APU OPERATE {apu}', 0, 1) for apu in (1, 2, 3))
    steps.extend(action('SIM', 252, 'PANEL', 'R2', f'HYD MAIN PUMP PRESS {apu}', 0, 1) for apu in (1, 2, 3))
    # The normal pump start and first HYD-02 check are completed at real time.
    # Use faster time during the intervening steady countdown, return to 1x before ignition.
    steps.extend([action('SIM', 300, 'WARP', 10), action('SIM', 510, 'WARP', 1)])
    steps.append(action('MET', 10, 'WARP', warp))
    for met in (63, 106, 122, 138, 300, 480):
        steps.append(action('MET', met, 'MDU', 4, 'BASE'))
        if bfs and met == 138:
            steps.extend([action('MET', 139, 'MDU', 6, 'ANY'), action('MET', 140, 'BFS'), action('MET', 155, 'PANEL', 'O6', 'GPC POWER 1 COVER', 0, 1),
                          action('MET', 156, 'PANEL', 'O6', 'GPC POWER 1', 1, 1)])
    result = dict(scenario=scenario, kind='ascent', mission=mission, warp=warp, gpc=5 if bfs else 1, actions=steps)
    if mission == 'STS-101' and not bfs:
        result['generated_launch'] = True
    return result


def entry(warp, bfs=False):
    steps = [action('SIM', 1, 'WARP', warp)]
    if bfs:
        steps.extend([action('SIM', 30, 'BFS'), action('SIM', 45, 'PANEL', 'O6', 'GPC POWER 1 COVER', 0, 1),
                      action('SIM', 46, 'PANEL', 'O6', 'GPC POWER 1', 1, 1)])
    steps.extend([action('SIM', 60, 'MDU', 4, 'BASE'), action('MM', 305, 'MDU', 4, 'BASE'),
                  action('AGL305', 610, 'WARP', 1), action('AGL305', 600, 'PANEL', 'F6', 'LANDING GEAR ARM COVER', 0, 1),
                  action('AGL305', 590, 'PANEL', 'F6', 'LANDING GEAR ARM', 6, 1),
                  action('AGL305', 580, 'PANEL', 'F6', 'LANDING GEAR ARM', 6, 0),
                  action('AGL305', 100, 'PANEL', 'F6', 'LANDING GEAR DN COVER', 0, 1),
                  action('AGL305', 92, 'PANEL', 'F6', 'LANDING GEAR DN', 6, 1),
                  action('AGL305', 90, 'PANEL', 'F6', 'LANDING GEAR DN', 6, 0),
                  action('CONTACT', 0, 'BRAKE', 1)])
    return dict(scenario=TRAINING + 'BFS OPS 3 entry takeover acceptance.scn', kind='landing', mission='STS-101',
                warp=warp, gpc=5 if bfs else 1, actions=steps)


def rms_case():
    steps = [action('SIM', 1, 'WARP', 1), action('SIM', 2, 'PANEL', 'A8A2', 'RMS POWER', 0, 1),
             action('SIM', 3, 'PANEL', 'A8A1', 'BRAKES', 1, 1), action('SIM', 4, 'ROTARY', 'A8A1', 'JOINT', 5),
             action('SIM', 5, 'ROTARY', 'A8A1', 'MODE', 9), action('SIM', 6, 'PANEL', 'A8A1', 'ENTER', 6, 1),
             action('SIM', 7, 'PANEL', 'A8A1', 'ENTER', 6, 0), action('SIM', 8, 'PANEL', 'A8A1', 'SINGLE/DIRECT DRIVE', 4, 1),
             action('SIM', 25, 'PANEL', 'A8A1', 'SINGLE/DIRECT DRIVE', 4, 0),
             action('SIM', 27, 'PANEL', 'A8A1', 'BRAKES', 0, 1), action('SIM', 28, 'ROTARY', 'A8A1', 'MODE', 10),
             action('SIM', 30, 'PANEL', 'A8A1', 'SINGLE/DIRECT DRIVE', 5, 1),
             action('SIM', 47, 'PANEL', 'A8A1', 'SINGLE/DIRECT DRIVE', 5, 0), action('SIM', 50, 'SAVE', '@CHECKPOINT@')]
    return dict(scenario=HISTORIC + 'STS-31/STS-31 HST on RMS.scn', kind='rms', mission='STS-31', warp=1, actions=steps)


def eps_case():
    steps = [action('SIM', 1, 'WARP', 10), action('SIM', 17, 'WARP', 1), action('SIM', 20, 'PANEL', 'R1', 'ESS BUS SOURCE FC 1', 1, 1),
             action('SIM', 22, 'WARP', 10), action('SIM', 46, 'WARP', 1), action('SIM', 50, 'PANEL', 'R1', 'ESS BUS SOURCE FC 1', 0, 1),
             action('SIM', 53, 'WARP', 10), action('SIM', 76, 'WARP', 1), action('SIM', 80, 'SAVE', '@CHECKPOINT@')]
    return dict(scenario=TESTING + 'ACCEPT EPS-PRI PL-HYD orbit.scn', kind='eps', mission='STS-31', warp=1, actions=steps)


def dps_case():
    steps = [action('SIM', 1, 'WARP', 1), action('SIM', 20, 'PANEL', 'C2', 'IDP/CRT 2 POWER', 1, 1),
             action('SIM', 22, 'WARP', 10), action('SIM', 80, 'WARP', 1),
             action('SIM', 85, 'PANEL', 'C2', 'IDP/CRT 2 POWER', 0, 1), action('SIM', 87, 'WARP', 10),
             action('SIM', 96, 'WARP', 1), action('SIM', 100, 'MDU', 5, 'ANY'), action('SIM', 102, 'WARP', 10), action('SIM', 126, 'WARP', 1),
             action('SIM', 130, 'PANEL', 'O6', 'GPC POWER 1 COVER', 0, 1), action('SIM', 131, 'PANEL', 'O6', 'GPC POWER 1', 1, 1),
             action('SIM', 144, 'PANEL', 'O6', 'GPC POWER 1', 0, 1), action('SIM', 150, 'PANEL', 'O6', 'GPC MODE 1', 1, 1),
             action('SIM', 151, 'PANEL', 'O6', 'IPL SOURCE', 1, 1), action('SIM', 152, 'PANEL', 'O6', 'IPL1', 6, 1),
             action('SIM', 153, 'PANEL', 'O6', 'IPL1', 6, 0), action('SIM', 165, 'PANEL', 'O6', 'GPC MODE 1', 2, 1),
             action('SIM', 167, 'WARP', 10), action('SIM', 190, 'WARP', 1),
             action('SIM', 195, 'PANEL', 'O6', 'GPC MODE 1', 0, 1), action('SIM', 210, 'SAVE', '@CHECKPOINT@')]
    return dict(scenario=TESTING + 'ACCEPT DPS-Avionics orbit.scn', kind='dps', mission='STS-31', warp=1, actions=steps)


def pyro_case(jettison):
    # Existing STS-8 Payload Latch Test starts with an unloaded, bent, deployed RMS.
    steps = [action('SIM', 1, 'WARP', 1), action('SIM', 2, 'PANEL', 'O17', 'MEC 1', 0, 1),
             action('SIM', 3, 'PANEL', 'O17', 'MEC 2', 0, 1), action('SIM', 4, 'PANEL', 'A8A2', 'RMS POWER', 0, 1),
             action('SIM', 5, 'PANEL', 'A8A1', 'BRAKES', 0, 1), action('SIM', 6, 'ROTARY', 'A8A1', 'JOINT', 5),
             action('SIM', 7, 'ROTARY', 'A8A1', 'MODE', 10), action('SIM', 8, 'PANEL', 'A8A1', 'SINGLE/DIRECT DRIVE', 4, 1),
             action('SIM', 18, 'PANEL', 'A8A1', 'SINGLE/DIRECT DRIVE', 4, 0),
             action('SIM', 22, 'PANEL', 'A14', 'PYRO PORT RMS ARM', 2, 1),
             action('SIM', 23, 'PANEL', 'A14', 'PYRO PORT RMS SHLDR', 0 if jettison else 1, 1),
             action('SIM', 26, 'PANEL', 'A14', 'PYRO PORT RMS SHLDR', 2, 1),
             action('SIM', 28, 'PANEL', 'A14', 'PYRO PORT RMS ARM', 0 if jettison else 1, 1),
             action('SIM', 29, 'PANEL', 'A14', 'PYRO PORT RMS SHLDR', 0 if jettison else 1, 1)]
    if jettison:
        # Jettison without a severed cable must be blocked. Perform guillotine first,
        # then arm and command separation of the already deployed shoulder.
        steps.extend([action('SIM', 33, 'PANEL', 'A14', 'PYRO PORT RMS SHLDR', 2, 1),
                      action('SIM', 34, 'PANEL', 'A14', 'PYRO PORT RMS ARM', 1, 1),
                      action('SIM', 35, 'PANEL', 'A14', 'PYRO PORT RMS SHLDR', 1, 1),
                      action('SIM', 37, 'PANEL', 'A14', 'PYRO PORT RMS ARM', 0, 1),
                      action('SIM', 38, 'PANEL', 'A14', 'PYRO PORT RMS SHLDR', 0, 1)])
    steps.extend([action('SIM', 40, 'PANEL', 'A8A2', 'RMS POWER', 2, 1), action('SIM', 43, 'PANEL', 'A8A2', 'RMS POWER', 0, 1),
                  action('SIM', 45, 'PANEL', 'A8A1', 'SINGLE/DIRECT DRIVE', 5, 1),
                  action('SIM', 53, 'PANEL', 'A8A1', 'SINGLE/DIRECT DRIVE', 5, 0), action('SIM', 57, 'SAVE', '@CHECKPOINT@')])
    return dict(scenario=TESTING + 'Payload Latch Test.scn', kind='pyro', mission='STS-8', warp=1, actions=steps, jettison=jettison)


CASES = {f'{mission.lower()}-pass-x{warp}': ascent(mission, warp) for mission in ('STS-1', 'STS-31', 'STS-101') for warp in (1, 10)}
CASES.update({f'sts-31-bfs-x{warp}': ascent('STS-31', warp, True) for warp in (1, 10)})
CASES.update({f'entry-{mode}-x{warp}': entry(warp, mode == 'bfs') for mode in ('pass', 'bfs') for warp in (1, 10)})
CASES['rms-hst-reload'] = rms_case()
CASES['eps-essential-source'] = eps_case()
CASES['dps-idp-ipl'] = dps_case()
CASES['rms-sts8-guillotine'] = pyro_case(False)
CASES['rms-sts8-jettison'] = pyro_case(True)
variable = ascent('STS-31', 1)
variable['actions'].extend([action('MET', 80, 'WARP', 10), action('MET', 165, 'WARP', 1)])
variable['actions'].sort(key=lambda step: (step[0] != 'SIM', step[1]))
variable['variable_warp'] = True
CASES['sts-31-pass-variable'] = variable
bounded_variable = ascent('STS-31', 2)
bounded_variable['actions'].extend([action('MET', 80, 'WARP', 4), action('MET', 165, 'WARP', 2), action('MET', 475, 'WARP', 1)])
bounded_variable['actions'].sort(key=lambda step: (step[0] != 'SIM', step[1]))
bounded_variable['required_warps'] = {1, 2, 4}
CASES['sts-31-pass-variable-step'] = bounded_variable
reload_ascent = ascent('STS-31', 10)
reload_ascent['reload_met'] = 180
CASES['sts-31-pass-reload'] = reload_ascent


def rms_verdict(rot, expected_actions):
    states = [row for tag, row in rot if tag == 'RMSSTATE']
    result = dict(status='FAIL', reason='missing RMS mode, motion or save evidence', metrics={})
    if not expected_actions or not states:
        return result
    # SSV_HST.cpp: mission HST empty mass is 10878 kg. A free arm cannot satisfy this test.
    if any(not (abs(number(row, 'mass_kg') - 10878) <= 1) for row in states):
        result['reason'] = 'HST mass not present throughout the RMS procedure'
        return result
    result['metrics']['payload_mass_kg'] = 10878
    def joint_angle(row):
        angles = row.get('angles', '').split(',')
        return number({'a': angles[5]}, 'a') if len(angles) == 6 else math.nan
    for mode, start, end, direction in ((9, 9, 24, 1), (10, 31, 46, -1)):
        section = [r for r in states if start <= number(r, 'simt') <= end and r.get('connected') == '1' and r.get('powered') == '1'
                   and r.get('active') == str(mode) and r.get('joint') == '5' and r.get('direct_plus' if direction == 1 else 'direct_minus') == '1']
        if len(section) < 2:
            result['reason'] = f'RMS mode {mode} did not engage or command was not delivered'
            return result
        delta = joint_angle(section[-1]) - joint_angle(section[0])
        if not math.isfinite(delta) or delta * direction < 0.05:
            result['reason'] = f'RMS mode {mode} commanded but joint did not move in requested direction'
            return result
        result['metrics'][f'mode_{mode}_delta_deg'] = delta
    result['metrics']['initial_angles'] = states[0].get('angles')
    result['metrics']['final_angles'] = states[-1].get('angles')
    result.update(status='PASS', reason='RMS SINGLE and DIRECT moved the selected loaded joint')
    return result


def systems_verdict(case, nav, eps_paths, expected_actions):
    result = dict(status='FAIL', reason='missing system action or telemetry', metrics={})
    if not expected_actions:
        return result
    lines = [line for path in eps_paths for line in path.read_text(encoding='utf-8', errors='replace').splitlines()]
    sys_rows = [r for tag, r in nav if tag == 'SYS']
    if case['kind'] == 'eps':
        samples = []
        for line in lines:
            match = re.match(r'^BUS t=([\d.]+) MN ([\d.]+) ([\d.]+) ([\d.]+) ESS ([\d.]+) ([\d.]+) ([\d.]+)', line)
            if match:
                samples.append(tuple(map(float, match.groups())))
        for name, lo, hi, powered in (('initial', 0, 18, True), ('disconnected', 25, 48, False), ('restored', 55, 80, True)):
            rows = [r for r in samples if lo <= r[0] <= hi]
            if not rows or not all((r[4] >= 24) == powered and min(r[5:7]) >= 24 for r in rows):
                result['reason'] = f'ESS1 voltage or redundant ESS supply invalid during {name}'
                return result
            result['metrics'][name + '_ess1_v'] = [min(r[4] for r in rows), max(r[4] for r in rows)]
        if not sys_rows or not all(r.get('run1') == '1' for r in sys_rows):
            result['reason'] = 'GPC1 did not remain operational during single ESS source loss'
            return result
    else:
        def mode_seen(lo, hi, **fields):
            rows = [r for r in sys_rows if lo <= number(r, 'simt') <= hi]
            return bool(rows) and all(all(r.get(key) == value for key, value in fields.items()) for r in rows)
        for lo, hi, fields in ((5, 120, {'run1': '1'}), (135, 142, {'run1': '0'}),
                               (146, 149, {'run1': '0'}), (200, 209, {'run1': '1', 'mm_p': '0'})):
            if not mode_seen(lo, hi, **fields):
                result['reason'] = f'GPC1 power/hold/IPL state invalid in interval {lo}-{hi} s'
                return result
        loads = [(float(m.group(1)), m.group(2)) for line in lines if (m := re.match(r'^LOAD t=([\d.]+) (.+?) V=', line))]
        def idp_present(lo, hi):
            return any(lo <= t <= hi and name in ('IDP 2', 'DEU/CRT 2') for t, name in loads)
        if not (idp_present(0, 18) and not idp_present(30, 80) and idp_present(100, 129) and any(30 <= t <= 80 for t, _ in loads)):
            result['reason'] = 'IDP2 load did not disappear and return at the scheduled power transitions'
            return result
    result.update(status='PASS', reason='requested system transitions measured in real Orbiter telemetry')
    return result


def pyro_verdict(case, rot, checkpoint, expected_actions):
    states = [r for tag, r in rot if tag == 'RMSSTATE']
    result = dict(status='FAIL', reason='missing RMS pyrotechnic or checkpoint evidence', metrics={})
    if not expected_actions or not states or not checkpoint.is_file():
        return result
    detached = [r for r in states if r.get('connected') == '0']
    disconnected_at = 0 if case.get('phase') == 'reload' else (40 if case['jettison'] else 33)
    if not detached or not all(r.get('connected') == '0' for r in states if number(r, 'simt') >= disconnected_at):
        result['reason'] = 'RMS connection was not irreversibly cut/separated'
        return result
    if not case.get('phase'):
        driving = [r for r in states if 9 <= number(r, 'simt') <= 17 and r.get('active') == '10' and r.get('direct_plus') == '1']
        if len(driving) < 2 or not (float(driving[-1]['angles'].split(',')[5]) - float(driving[0]['angles'].split(',')[5]) > 0.05):
            result['reason'] = 'RMS did not demonstrate DIRECT motion before pyrotechnic command'
            return result
        safe = [r for r in states if 23.5 <= number(r, 'simt') < 28]
        if not safe or any(r.get('connected') != '1' for r in safe):
            result['reason'] = 'RMS fired while its ARM lever was SAFE'
            return result
        if case['jettison']:
            premature = [r for r in states if 30 <= number(r, 'simt') < 33]
            if not premature or any(r.get('connected') != '1' for r in premature):
                result['reason'] = 'RMS separated before required guillotine cut'
                return result
        if not any(r.get('direct_minus') == '1' and number(r, 'simt') >= 45 for r in detached):
            result['reason'] = 'post-cut DIRECT command was not observed'
            return result
    angles = detached[0].get('angles', '')
    if not angles or any(r.get('angles') != angles for r in detached if number(r, 'simt') >= number(detached[0], 'simt') + 1):
        result['reason'] = 'disconnected joint angles changed'
        return result
    result['metrics']['joint_angles'] = [float(v) for v in angles.split(',')]
    saved = checkpoint.read_text(encoding='utf-8-sig', errors='replace')
    if case['jettison']:
        poses = re.findall(r'^\s*RMS_ANGLES\s+([^\r\n]+)', saved, re.M)
        if len(poses) != 1 or len(re.findall(r'^\S+:SSV_RMS_Jettisoned\s*$', saved, re.M)) != 1:
            result['reason'] = 'missing or duplicated detached RMS in saved scenario'
            return result
        expected = [float(v) for v in angles.split(',')]
        actual = [float(v) for v in poses[0].split()]
        if len(expected) != 6 or len(actual) != 6 or any(not math.isfinite(a-b) or abs(a-b) > 0.1 for a, b in zip(expected, actual)):
            result['reason'] = 'detached RMS pose differs from physical joint pose'
            return result
        result['metrics']['detached_angles'] = actual
    elif not all(int(r.get('cut', '0')) & 1 for r in detached):
        result['reason'] = 'shoulder cable cut latch not retained'
        return result
    result.update(status='PASS', reason='pyrotechnic interlock and saved disconnected RMS state observed')
    return result


def records(path):
    if not path.exists():
        return []
    result = []
    for line in path.read_text(encoding='utf-8', errors='replace').splitlines():
        tag, _, rest = line.partition(' ')
        fields = dict(re.findall(r'(\w+)=([^\s]+)', rest))
        result.append((tag, fields))
    return result


def number(row, field):
    try:
        return float(row.get(field, 'nan'))
    except ValueError:
        return math.nan


def target_apsides(params):
    # Earth reference used for prior dev.6 acceptance, metres and m/s.
    radius = 6371010.0
    mu = 3.986004418e14
    r = radius + params['MECOAlt']
    v = params['MECOVel']
    h = r * v * math.cos(math.radians(params['MECOFPA']))
    a = 1 / (2 / r - v * v / mu)
    e = math.sqrt(1 - h * h / (mu * a))
    return a * (1 + e) - radius, a * (1 - e) - radius


def prediction_metrics(nav):
    # Reuse the production Flight Report interpolation and stage/clock rules.
    spec = importlib.util.spec_from_file_location('ssv_flight_report', Path(__file__).with_name('flight-report.py'))
    report = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(report)
    rows = {tag: [dict(row, t=number(row, 'simt')) for kind, row in nav if kind == tag and math.isfinite(number(row, 'simt'))]
            for tag in ('ASC', 'ASC_TRUTH', 'ASC_EVENT')}
    loads = [{'met_t': number(row, 'simt')} for tag, row in nav if tag == 'BEGIN']
    context = SimpleNamespace(asc_guidance=rows['ASC'], asc_truth=rows['ASC_TRUTH'], asc_events=rows['ASC_EVENT'], loads_by_kind={'nav': loads})
    groups, tgo = report.Run.ascent_prediction_diagnostics(context)
    def rms(values):
        return math.sqrt(sum(x * x for x in values) / len(values)) if values else None
    return {'markers': [{'gpc': key[0], 'mm': key[1], 'horizon_s': key[2], 'samples': len(value['v']),
                          'max_error_fps': max(value['v'], default=None), 'max_error_ft': max(value['h'], default=None),
                          'rms_error_fps': rms(value['v']), 'rms_error_ft': rms(value['h']),
                          'hidden': value['hidden'], 'skipped': value['skipped']} for key, value in groups.items()],
            'tgo': {gpc: {'samples': len(values), 'max_error_s': max(values, default=None), 'rms_error_s': rms(values)} for gpc, values in tgo.items()}}


def historical_waypoints(truth, maximum_gap=2.0):
    # Interpolate at the published MET, never change the historical data to fit a flight.
    samples = sorted((number(r, 'met'), number(r, 'vrel_fps'), number(r, 'alt_ft')) for r in truth
                     if all(math.isfinite(number(r, k)) for k in ('met', 'vrel_fps', 'alt_ft')))
    comparisons = []
    for met, velocity, altitude in STS31_WAYPOINTS:
        comparison = dict(met=met, nasa_vrel_fps=velocity, nasa_alt_ft=altitude)
        for before, after in zip(samples, samples[1:]):
            if before[0] <= met <= after[0] and 0 < after[0] - before[0] <= maximum_gap:
                f = (met - before[0]) / (after[0] - before[0])
                comparison.update(vrel_error_fps=before[1] + f * (after[1] - before[1]) - velocity,
                                  alt_error_ft=before[2] + f * (after[2] - before[2]) - altitude)
                break
        comparisons.append(comparison)
    return comparisons


def reference_profile_metrics(nav, truth, case):
    reference_by_met = {}
    consistent = True
    for tag, row in nav:
        if tag != 'ASC_REF' or row.get('gpc') != str(case['gpc']):
            continue
        met = number(row, 'met')
        previous = reference_by_met.get(met)
        if previous is not None and previous != row:
            consistent = False
        reference_by_met[met] = row
    reference = [reference_by_met[met] for met in sorted(reference_by_met)]

    def altitude_at(rows, speed, velocity_key):
        for before, after in zip(rows, rows[1:]):
            a, b = number(before, velocity_key), number(after, velocity_key)
            if a <= speed <= b and b > a:
                f = (speed - a) / (b - a)
                return number(before, 'alt_ft') + f * (number(after, 'alt_ft') - number(before, 'alt_ft'))
        return None

    def summary(errors, count):
        return dict(samples=len(errors), available_samples=count,
                    max_abs_error_ft=max((abs(value) for value in errors), default=None),
                    rms_error_ft=math.sqrt(sum(value * value for value in errors) / len(errors)) if errors else None,
                    mean_signed_error_ft=sum(errors) / len(errors) if errors else None)

    def phase_reference(mode):
        if any('mm' in row for row in reference):
            return [row for row in reference if row.get('mm') == mode]
        return reference  # older reference logs have no planned-phase tag

    events = [row for tag, row in nav if tag == 'ASC_EVENT']
    command = next((row for row in events if row.get('kind') == 'MECO_STATE' and row.get('cmd') == '1'
                    and row.get('gpc') == str(case['gpc']) and row.get('init') != '1'), None)
    zero = next((row for row in events if row.get('kind') == 'SSME_ZERO' and command
                 and number(row, 'simt') >= number(command, 'simt')), None)
    terminal_met = number(zero, 'met') if zero else math.inf
    meco_met = number(command, 'met') if command else math.inf
    comparisons = []
    errors_by_phase = {}
    for mode, key, speeds in [('102', 'vrel_fps', range(500, 5000, 500)), ('103', 'vi_fps', range(5000, 26000, 1000))]:
        phase = [row for row in truth if row.get('mm') == mode and 0 <= number(row, 'met') <= terminal_met]
        planned_phase = phase_reference(mode)
        errors, final_errors = [], []
        final_count = 0
        for row in phase:
            near_meco = mode == '103' and meco_met - 30.0 <= number(row, 'met') <= terminal_met
            final_count += int(near_meco)
            planned = altitude_at(planned_phase, number(row, key), key)
            actual = number(row, 'alt_ft')
            if planned is not None and math.isfinite(actual) and math.isfinite(planned):
                error = actual - planned
                errors.append(error)
                if near_meco:
                    final_errors.append(error)
        errors_by_phase[mode] = summary(errors, len(phase))
        if mode == '103':
            errors_by_phase['last_30s_before_command_through_zero'] = summary(final_errors, final_count)
        for speed in speeds:
            planned = altitude_at(planned_phase, speed, key)
            actual = altitude_at(phase, speed, key)
            if planned is not None and actual is not None:
                comparisons.append(dict(axis=key, speed_fps=speed, nominal_alt_ft=planned,
                                        actual_alt_ft=actual, error_ft=actual - planned))
    result = dict(samples=len(reference), reload_profile_consistent=consistent, profile_vs_flight=comparisons,
                  planned_phase_tagged=any('mm' in row for row in reference), height_errors_by_phase=errors_by_phase)
    # Published points are independent validation inputs, outside the display and guidance algorithms.
    points = []
    if case['mission'] == 'STS-31':
        points = [(velocity, altitude) for _, velocity, altitude in STS31_WAYPOINTS[:6]]
    elif case['mission'] == 'STS-1':
        # STS-1 press kit p. 13 and JSC-17023 vol. II section 4.1, original datum.
        points = [(120000 / 3600 / 0.3048, 106 / 0.3048), (1036.2, 24335), (4625000 / 3600 / 0.3048, 49700 / 0.3048)]
    result['independent_plan_points'] = []
    for velocity, altitude in points:
        predicted = altitude_at(reference, velocity, 'vrel_fps')
        result['independent_plan_points'].append(dict(vrel_fps=velocity, nasa_alt_ft=altitude,
            nominal_alt_ft=predicted, error_ft=None if predicted is None else predicted - altitude))
    return result


def analyse(case, nav, expected_actions, mission):
    result = {'status': 'FAIL', 'reason': 'missing terminal evidence', 'metrics': {}}
    metrics = result['metrics']
    events = [row for tag, row in nav if tag == 'ASC_EVENT']
    systems = [row for tag, row in nav if tag == 'SYS']
    authority = [row for row in systems if row.get(f'can_{"b" if case["gpc"] == 5 else "p"}') == '1' and row.get('active_gpc') == str(case['gpc'])]
    if any(tag in ('GROUND_CONTACT', 'ROLLOUT_INCOMPLETE') for tag, _ in nav):
        result['reason'] = next(f'{tag} at MET {row.get("met")}: {row.get("reason")}' for tag, row in nav if tag in ('GROUND_CONTACT', 'ROLLOUT_INCOMPLETE'))
        return result
    if not expected_actions or not authority:
        result['reason'] = 'incomplete controls or missing commanded GPC evidence'
        return result
    recorded_warps = {number(row, 'acc') for row in systems if case['kind'] != 'ascent' or number(row, 'met') >= 10}
    required_warps = case.get('required_warps', {1, 10} if case.get('variable_warp') else {case['warp']})
    if not required_warps <= recorded_warps:
        result['reason'] = 'requested time acceleration not recorded'
        return result
    independent = [r for r in authority if r.get('can_p') == '0' and r.get('can_b') == '1' and r.get('run1') == '0' and r.get('run5') == '1' and r.get('out5') == '1']
    if case['gpc'] == 5:
        if not independent:
            result['reason'] = 'BFS did not command independently with PASS 1 stopped'
            return result
        first_independent = number(independent[0], 'simt')
        if any(row not in independent for row in systems if number(row, 'simt') >= first_independent):
            result['reason'] = 'BFS independent authority lost after takeover'
            return result
    else:
        if any(row.get('can_b') == '1' for row in systems):
            result['reason'] = 'unexpected BFS control in PASS case'
            return result
    if case['kind'] == 'landing':
        touchdown = next((r for t, r in nav if t == 'TOUCHDOWN'), None)
        stop = next((r for t, r in nav if t == 'STOP'), None)
        modes = {r.get(f'mm_{"b" if case["gpc"] == 5 else "p"}') for r in authority}
        if not touchdown or not stop or not {'304', '305'} <= modes:
            return result
        if not number(touchdown, 'simt') < number(stop, 'simt'):
            result['reason'] = 'touchdown/stop timing invalid'
            return result
        for contact in (touchdown, stop):
            closest = min(systems, key=lambda row: abs(number(row, 'simt') - number(contact, 'simt')))
            if closest not in (independent if case['gpc'] == 5 else authority) or abs(number(closest, 'simt') - number(contact, 'simt')) > 2.0:
                result['reason'] = 'missing required GPC authority at touchdown or stop'
                return result
        metrics.update(touchdown=touchdown, stop=stop)
        x, y = number(stop, 'x_ft'), number(stop, 'y_ft')
        length, width = number(touchdown, 'rwy_len_ft'), number(touchdown, 'rwy_width_ft')
        if not (0 <= x <= length and abs(y) <= width / 2 and width > 0 and stop.get('rwy') == touchdown.get('rwy')):
            result['reason'] = 'stop off verified runway'
            return result
    else:
        command = next((r for r in events if r.get('kind') == 'MECO_STATE' and r.get('cmd') == '1' and r.get('can') == '1' and r.get('gpc') == str(case['gpc']) and r.get('init') != '1'), None)
        zero = next((r for r in events if r.get('kind') == 'SSME_ZERO' and command and number(r, 'simt') >= number(command, 'simt')), None)
        truth = [r for t, r in nav if t == 'ASC_TRUTH']
        metrics['reference'] = reference_profile_metrics(nav, truth, case)
        modes = {r.get('mm') for r in truth}
        if not command or not zero or not {'102', '103'} <= modes or not any(r.get('mm') == '102' and number(r, 'met') < 10 for r in truth):
            result['reason'] = 'full liftoff to actual cutoff evidence missing'
            return result
        actual = min((r for r in truth if r.get('apsides_valid') == '1'), key=lambda r: abs(number(r, 'simt') - number(zero, 'simt')), default=None)
        if not actual or abs(number(actual, 'simt') - number(zero, 'simt')) > 0.6:
            result['reason'] = 'no measured apsides at zero thrust'
            return result
        ap, pe = target_apsides(mission['Legacy Launch Parameters'])
        da, dp = (number(actual, 'apo_m') - ap) / 1852, (number(actual, 'per_m') - pe) / 1852
        if not all(math.isfinite(x) for x in (da, dp, number(command, 'met'), number(zero, 'met'))):
            result['reason'] = 'non-finite MECO measurements'
            return result
        metrics.update(meco_met=number(command, 'met'), zero_met=number(zero, 'met'), apo_error_nmi=da, peri_error_nmi=dp)
        command_truth = min(truth, key=lambda row: abs(number(row, 'simt') - number(command, 'simt')))
        command_guidance = min((row for tag, row in nav if tag == 'ASC' and row.get('gpc') == str(case['gpc'])),
                               key=lambda row: abs(number(row, 'simt') - number(command, 'simt')), default=None)
        target_vi = mission['Legacy Launch Parameters']['MECOVel'] / 0.3048
        if command_guidance and abs(number(command_truth, 'simt') - number(command, 'simt')) <= 0.6:
            command_vi, final_vi = number(command_truth, 'vi_fps'), number(actual, 'vi_fps')
            threshold = number(command_guidance, 'cutoff_vi_cmd_fps')
            if all(math.isfinite(x) for x in (target_vi, command_vi, final_vi, threshold)):
                estimated_tailoff = number(command_guidance, 'tailoff_pred_fps')
                zero_target = number(command_guidance, 'zero_target_vi_fps')
                if not math.isfinite(estimated_tailoff):
                    estimated_tailoff = target_vi - threshold
                if not math.isfinite(zero_target):
                    zero_target = target_vi
                metrics['cutoff'] = dict(target_vi_fps=target_vi, predicted_command_vi_fps=threshold,
                                         actual_command_vi_fps=command_vi, actual_zero_vi_fps=final_vi,
                                         predicted_tailoff_fps=estimated_tailoff, actual_tailoff_fps=final_vi - command_vi,
                                         energy_corrected_target_vi_fps=zero_target,
                                         zero_velocity_error_fps=final_vi - target_vi,
                                         command_threshold_error_fps=command_vi - threshold)
        metrics['prediction'] = prediction_metrics(nav)
        if case['mission'] == 'STS-31':
            metrics['nasa_planned_waypoints'] = historical_waypoints(truth)
        if not (abs(da) <= 2 and abs(dp) <= 2):
            result['reason'] = 'MECO apsides outside project ±2 nmi engineering gate'
            return result
        # A flight cannot certify TRAJ accuracy until the independent reference/marker criteria are available.
        result.update(status='UNVERIFIED', reason='MECO gate passed; independent full-profile and predictor accuracy criteria outstanding')
        return result
    result.update(status='PASS', reason='verified flight terminal evidence')
    return result


def close_process(process):
    if process.poll() is not None:
        return
    # Request a graceful close so that the vessel's asynchronous log writer drains.
    from ctypes import wintypes
    user32 = ctypes.windll.user32
    callback_type = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
    user32.EnumWindows.argtypes = [callback_type, wintypes.LPARAM]
    user32.GetWindowThreadProcessId.argtypes = [wintypes.HWND, ctypes.POINTER(wintypes.DWORD)]
    user32.PostMessageW.argtypes = [wintypes.HWND, wintypes.UINT, wintypes.WPARAM, wintypes.LPARAM]

    @callback_type
    def close_window(hwnd, _):
        pid = wintypes.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(pid))
        if pid.value == process.pid:
            user32.PostMessageW(hwnd, 0x0010, 0, 0)
        return True

    user32.EnumWindows(close_window, 0)
    try:
        process.wait(20)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(10)


def configured_sts101_launch(orbiter, text):
    # STS-101 has mission I-loads but no shipped T-9 launch scenario. Use the existing
    # T-9 pad procedure, mission date, vehicle and launch site, without the STS-31 payload.
    mission = json.loads((orbiter / 'Missions/SSV/STS-101.json').read_text(encoding='utf-8-sig'))
    site = mission['Launch Site']['KSC']
    pad, mlp = site['Pad'], 'MLP-' + str(site['MLP'])
    if pad != 'LC-39A' or mission['Orbiter Vehicle']['Payload Bay']['Payloads']:
        raise ValueError('STS-101 launch template requires the configured empty payload bay and LC-39A')
    t0 = float(mission['Legacy Launch Parameters']['T0'])
    text = re.sub(r'BEGIN_DESC[\s\S]*?END_DESC', 'BEGIN_DESC\nSTS-101 configured launch acceptance, T-9 minutes\nEND_DESC', text, count=1)
    text = re.sub(r'(?m)^[ \t]+Date MJD .*$', f'  Date MJD {t0 - 540.0 / 86400:.12f}', text, count=1)
    text = re.sub(r'(?m)^  LAUNCH_MJD .*$', f'  LAUNCH_MJD {t0:.12f}', text, count=1)
    text = re.sub(r'(?ms)^HST:SSV_HST\s*\n.*?^END\s*\n', '', text, count=1)
    text = re.sub(r'(?m)^  ATTACHED_PAYLOAD HST .*\n', '', text)
    text = text.replace('STS-31', 'STS-101').replace('Discovery', mission['Orbiter Vehicle']['Name'])
    text = text.replace('LC-39B', pad).replace('MLP-2', mlp)
    text = text.replace('POS -80.6208620 28.6272150', 'POS -80.6040720 28.6083850')
    text = text.replace('AROT -180.000 80.621 118.627', 'AROT -180.000 80.604 118.608')
    return text


def run_case(orbiter, exe, name, case, out, timeout, reload_source=None):
    out.mkdir()
    source = reload_source or orbiter / 'Scenarios' / case['scenario']
    if not source.is_file():
        return dict(case=name, status='BLOCKED', reason=f'missing scenario {source}')
    stem = f'SSV-Acceptance-{uuid.uuid4().hex}'
    scenario = orbiter / 'Scenarios' / f'{stem}.scn'
    checkpoint = orbiter / 'Scenarios' / f'{stem}-checkpoint.scn'
    text = source.read_text(encoding='utf-8-sig', errors='strict')
    if case.get('generated_launch') and reload_source is None:
        text = configured_sts101_launch(orbiter, text)
    if case.get('fast_visual'):
        focus = re.search(r'(?m)^\s*Ship\s+([^\r\n]+)', text)
        if not focus:
            raise ValueError('scenario has no focused vessel for the test camera')
        camera = 'BEGIN_CAMERA\n  TARGET ' + focus.group(1).strip() + '\n  MODE Extern\n  POS 20000 0 0\n  TRACKMODE GlobalFrame\n  FOV 40.00\nEND_CAMERA'
        text, replacements = re.subn(r'BEGIN_CAMERA[\s\S]*?END_CAMERA', lambda _: camera, text, count=1)
        if replacements != 1:
            raise ValueError('scenario has no camera block')
    scenario.write_text(re.sub(r'^\s*RUN_ID\s+.*$', '', text, flags=re.MULTILINE), encoding='utf-8')
    plan = out / 'plan.tsv'
    plan.write_text(''.join('\t'.join(str(value).replace('@CHECKPOINT@', checkpoint.stem) for value in step) + '\n' for step in case['actions']), encoding='ascii')
    env = dict(os.environ, SSV_ACCEPTANCE_PLAN=str(plan))
    env.pop('SSV_ACCEPTANCE_HEADLESS', None)
    if case.get('headless'):
        env['SSV_ACCEPTANCE_HEADLESS'] = '1'
    event_path = Path(str(plan) + '.events')
    start = time.monotonic()
    last_progress = start
    previous = None
    log_dir = None
    terminal = False
    failure = None
    process = None
    try:
        launch_args = [str(exe), '-s', stem]
        if case.get('fixed_step'):
            launch_args += ['-f', str(case['fixed_step'])]
        creation_flags = subprocess.CREATE_NO_WINDOW if case.get('headless') and os.name == 'nt' else 0
        process = subprocess.Popen(launch_args, cwd=orbiter, env=env, creationflags=creation_flags)
        while time.monotonic() - start < timeout:
            events = records(event_path)
            started = next((row for tag, row in events if tag == 'START'), None)
            if started and re.fullmatch(r'[0-9A-Fa-f]{12}', started.get('run', '')):
                log_dir = orbiter / 'SSV_FlightLogs' / started['run']
            heartbeats = [row for tag, row in events if tag == 'HEARTBEAT']
            if heartbeats and heartbeats[-1].get('simt') != previous:
                previous = heartbeats[-1].get('simt')
                last_progress = time.monotonic()
            if any(tag == 'ERROR' for tag, _ in events):
                failed_action = next((row for tag, row in events if tag == 'ACTION' and row.get('ok') != '1'), None)
                failure = ('driver rejected action ' + failed_action.get('index', '?') + ' ' + failed_action.get('command', '?') +
                           ' at MET ' + failed_action.get('met', '?')) if failed_action else 'driver plan failed'
                break
            if started and case['kind'] == 'ascent':
                try:
                    orbiter_log = (orbiter / 'Orbiter.log').read_text(encoding='utf-8', errors='replace').splitlines()
                except (FileNotFoundError, PermissionError):
                    orbiter_log = []
                hold = next((line for line in orbiter_log if 'Countdown clock will hold' in line and 'failure' in line), None)
                if hold:
                    failure = next((line.strip() for line in reversed(orbiter_log[:orbiter_log.index(hold)]) if 'violation @ T' in line), hold.strip())
                    break
                abort = next((line for line in orbiter_log if 'Launch Sequence Abort Flag is on' in line), None)
                if abort:
                    following = orbiter_log[orbiter_log.index(abort) + 1:orbiter_log.index(abort) + 8]
                    failure = next((line.strip() for line in following if 'Abort' in line), abort.strip())
                    break
            if (case['kind'] in ('rms', 'eps', 'dps', 'pyro') or case.get('phase') == 'checkpoint') and checkpoint.exists() and len([1 for tag, row in events if tag == 'ACTION' and row.get('ok') == '1']) == len(case['actions']):
                terminal = True
                time.sleep(2)
                break
            if log_dir and log_dir.exists() and case['kind'] in ('ascent', 'landing'):
                try:
                    nav = [r for path in log_dir.glob('*_nav.log') for r in records(path)]
                except PermissionError:
                    # Writer may still be opening its handle. Continue monitoring the driver heartbeat.
                    nav = []
                if any(tag in ('GROUND_CONTACT', 'ROLLOUT_INCOMPLETE', 'STOP') or (tag == 'ASC_EVENT' and row.get('kind') == 'SSME_ZERO' and case['kind'] == 'ascent') for tag, row in nav):
                    terminal = True
                    if any(tag == 'ASC_EVENT' and row.get('kind') == 'SSME_ZERO' and number(row, 'met') <= 0 for tag, row in nav):
                        failure = 'SSME stopped before liftoff (MET 0)'
                    time.sleep(2)  # allow the zero-thrust truth frame and queued log writes
                    break
            if process.poll() is not None:
                failure = f'Orbiter exited before terminal evidence ({process.returncode})'
                break
            if time.monotonic() - last_progress > (180 if previous is None else 60):
                failure = 'startup/heartbeat timeout or simulation stalled'
                break
            time.sleep(1)
        if not terminal and failure is None:
            failure = 'wall-clock timeout'
    finally:
        try:
            if process:
                close_process(process)
        finally:
            scenario.unlink(missing_ok=True)
            if checkpoint.exists():
                shutil.copy2(checkpoint, out / 'checkpoint.scn')
                checkpoint.unlink()
            if log_dir and log_dir.exists():
                shutil.copytree(log_dir, out / 'logs')
            if (orbiter / 'Orbiter.log').exists():
                shutil.copy2(orbiter / 'Orbiter.log', out / 'Orbiter.log')
    actions = [row for tag, row in records(event_path) if tag == 'ACTION']
    heartbeats = [row for tag, row in records(event_path) if tag == 'HEARTBEAT']
    nav = [r for path in (out / 'logs').glob('*_nav.log') for r in records(path)]
    mission = json.loads((orbiter / 'Missions' / 'SSV' / (case['mission'] + '.json')).read_text(encoding='utf-8-sig'))
    complete = len(actions) == len(case['actions']) and all(r.get('ok') == '1' for r in actions)
    if case.get('phase') == 'checkpoint':
        ok = terminal and complete and (out / 'checkpoint.scn').is_file()
        result = dict(status='PASS' if ok else 'FAIL', reason='saved actual flight checkpoint' if ok else 'checkpoint incomplete')
    elif case.get('phase') == 'continuation':
        ok = terminal and complete and any(tag == 'ASC_EVENT' and row.get('kind') == 'SSME_ZERO' for tag, row in nav)
        result = dict(status='PASS' if ok else 'FAIL', reason='continuation reached zero thrust' if ok else 'continuation incomplete')
    elif case['kind'] == 'rms':
        rot = [r for path in (out / 'logs').glob('*_rot.log') for r in records(path)]
        result = rms_verdict(rot, complete and (out / 'checkpoint.scn').is_file())
    elif case['kind'] in ('eps', 'dps'):
        result = systems_verdict(case, nav, list((out / 'logs').glob('*_eps.log')), complete and (out / 'checkpoint.scn').is_file())
    elif case['kind'] == 'pyro':
        rot = [r for path in (out / 'logs').glob('*_rot.log') for r in records(path)]
        result = pyro_verdict(case, rot, out / 'checkpoint.scn', complete)
    else:
        result = analyse(case, nav, complete, mission)
    if failure:
        result.update(status='FAIL', reason=failure)
    if heartbeats:
        steps = [number(row, 'dt') for row in heartbeats if number(row, 'dt') > 0]
        maxima = [number(row, 'max_dt') for row in heartbeats if number(row, 'max_dt') > 0] or steps
        minima = [number(row, 'min_dt') for row in heartbeats if number(row, 'min_dt') > 0] or steps
        result.setdefault('metrics', {}).update(dt_min_s=min(minima, default=None), dt_max_s=max(maxima, default=None),
                                                accelerations=sorted({number(row, 'acc') for row in heartbeats if math.isfinite(number(row, 'acc'))}))
    if case['kind'] == 'ascent':
        hyd = [r for path in (out / 'logs').glob('*_hyd.log') for tag, r in records(path) if tag == 'APU']
        prelaunch = {str(apu): next((r for r in reversed(hyd) if r.get('id') == str(apu) and 255 <= number(r, 'simt') <= 540), None)
                     for apu in (1, 2, 3)}
        result.setdefault('metrics', {})['prelaunch_apu'] = prelaunch
        if case.get('phase') != 'continuation' and result['status'] in ('PASS', 'UNVERIFIED'):
            if not all(row and row.get('state') == 'ON' and row.get('pump_norm') == '1' and 2850 <= number(row, 'hyd_psi') <= 3400 for row in prelaunch.values()):
                result.update(status='FAIL', reason='missing nominal pressure evidence from all three APUs before liftoff')
    result.update(case=name, wall_seconds=round(time.monotonic() - start, 1))
    if nav:
        with (out / 'ascent-truth.csv').open('w', newline='', encoding='utf-8') as file:
            fields = ['simt', 'met', 'mm', 'vi_fps', 'vrel_fps', 'alt_ft', 'apo_m', 'per_m', 'ssme_thrust_n']
            writer = csv.DictWriter(file, fieldnames=fields, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(row for tag, row in nav if tag == 'ASC_TRUTH')
    if log_dir and log_dir.exists():
        report = Path(__file__).with_name('flight-report.py')
        completed = subprocess.run([sys.executable, str(report), '--logs', str(log_dir.parent), '--session', log_dir.name,
                                    '--vessel', started['vessel'], '--quiet'], cwd=orbiter, capture_output=True, timeout=180)
        (out / 'report-output.txt').write_bytes(completed.stdout + completed.stderr)
        for html in log_dir.glob('*.html'):
            shutil.copy2(html, out / html.name)
    (out / 'result.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    return result


def reload_ascent_case(orbiter, exe, name, case, out, timeout):
    out.mkdir()
    met = case['reload_met']
    before = dict(case, phase='checkpoint', actions=[s for s in case['actions'] if s[0] == 'SIM' or s[1] < met] +
                  [action('MET', met, 'SAVE', '@CHECKPOINT@')])
    after = dict(case, phase='continuation', actions=[action('SIM', 1, 'WARP', case['warp'])] +
                 [s for s in case['actions'] if s[0] == 'MET' and s[1] >= met])
    first = run_case(orbiter, exe, name + '-before', before, out / 'before', timeout)
    if first['status'] != 'PASS':
        return dict(case=name, status='FAIL', reason='checkpoint phase: ' + first['reason'], before=first)
    second = run_case(orbiter, exe, name + '-after', after, out / 'after', timeout, out / 'before' / 'checkpoint.scn')
    if second['status'] != 'PASS':
        return dict(case=name, status='FAIL', reason='reload phase: ' + second['reason'], before=first, after=second)
    combined = []
    for phase in ('before', 'after'):
        for path in (out / phase / 'logs').glob('*_nav.log'):
            for tag, row in records(path):
                # The two Orbiter processes restart simulation time; MET remains continuous through save/load.
                if math.isfinite(number(row, 'met')):
                    combined.append((tag, dict(row, simt=row['met'])))
    mission = json.loads((orbiter / 'Missions' / 'SSV' / (case['mission'] + '.json')).read_text(encoding='utf-8-sig'))
    result = analyse(case, combined, True, mission)
    result.update(case=name, before=first, after=second)
    (out / 'result.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    return result


@contextlib.contextmanager
def visual_configuration(orbiter, out, headless, fast_visual):
    if not headless and not fast_visual:
        yield
        return
    config = orbiter / 'Orbiter_NG.cfg'
    original = config.read_bytes() if config.exists() else None
    if original is not None:
        (out / 'Orbiter_NG.original.cfg').write_bytes(original)
    contents = original.decode('utf-8-sig', errors='strict').replace('\r\n', '\n') if original else ''
    # No physics, gravity, atmosphere or realism settings are modified.
    if headless:
        contents = re.sub(r'^\s*D3D[79]Client(?:\.dll)?\s*$', '', contents, flags=re.MULTILINE | re.IGNORECASE)
    else:
        # These are Orbiter's visual configuration keys. MDU captures use the vessel's
        # actual GDI painting path independently of window size and particle rendering.
        visual = {'WindowWidth': '640', 'WindowHeight': '480', 'ParticleStreams': 'FALSE',
                  'VesselShadows': 'FALSE', 'Clouds': 'FALSE', 'WaterReflection': 'FALSE'}
        for key, value in visual.items():
            contents, count = re.subn(rf'(?mi)^\s*{key}\s*=.*$', f'{key} = {value}', contents, count=1)
            if not count:
                contents = f'{key} = {value}\n' + contents
    config.write_text(contents, encoding='utf-8')
    (out / ('Orbiter_NG.headless.cfg' if headless else 'Orbiter_NG.fast-visual.cfg')).write_bytes(config.read_bytes())
    try:
        yield
    finally:
        if original is not None:
            config.write_bytes(original)
        else:
            config.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--orbiter', type=Path)
    parser.add_argument('--exe', type=Path, help='actual Orbiter executable (server or inline client), not launcher')
    parser.add_argument('--fixed-step', type=float, help='Orbiter real-physics fixed-step baseline; omit for normal variable-step flights')
    parser.add_argument('--headless', action='store_true', help='real Orbiter server without hardware graphics, GDI MDU captures, defaults to fixed step 0.025 s')
    parser.add_argument('--fast-visual', action='store_true', help='use a distant external test camera while preserving all vessel states and actual MDU captures')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--case', choices=CASES, action='append')
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--self-test', action='store_true')
    parser.add_argument('--timeout', type=int, default=5400)
    args = parser.parse_args()
    if args.list:
        print('\n'.join(CASES))
        return 0
    if args.self_test:
        return self_test()
    if not args.orbiter or not args.output:
        parser.error('--orbiter and --output are required')
    if args.fixed_step is not None and (not math.isfinite(args.fixed_step) or not 0 < args.fixed_step <= 1):
        parser.error('--fixed-step must be finite and between 0 and 1 second')
    if args.headless and args.fixed_step is None:
        args.fixed_step = 0.025
    if args.headless and args.fast_visual:
        parser.error('choose headless or fast-visual, separately')
    orbiter = args.orbiter.resolve()
    exe = args.exe.resolve() if args.exe else orbiter / 'Modules' / 'Server' / 'orbiter.exe'
    if not exe.is_file() and not args.exe:
        exe = orbiter / 'orbiter.exe'
    if args.headless and exe.parent.name.lower() != 'server':
        parser.error('--headless requires the actual Orbiter Modules/Server executable')
    dll = orbiter / 'Modules' / 'SSV_OV.dll'
    if not (is_x86_pe(exe) and is_x86_pe(dll)):
        print('BLOCKED: a complete Orbiter 2024 installation and built SSV modules are required', file=sys.stderr)
        return 2
    ov_config = orbiter / 'Config' / 'Vessels' / 'SSV_OV.cfg'
    if not ov_config.is_file() or not re.search(r'^\s*FlightDataLog\s*=\s*TRUE\b', ov_config.read_text(encoding='ascii', errors='replace'), re.I | re.M):
        print('BLOCKED: enable FlightDataLog in installed Config/Vessels/SSV_OV.cfg', file=sys.stderr)
        return 2
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    results = []
    identity = {'orbiter': str(exe), 'ssv_sha256': hashlib.sha256(dll.read_bytes()).hexdigest(), 'fixed_step': args.fixed_step, 'headless': args.headless, 'fast_visual': args.fast_visual}
    artefacts = [exe, ov_config, orbiter / 'Orbiter.cfg', orbiter / 'Orbiter_NG.cfg', orbiter / 'D3D9Client.cfg',
                 *orbiter.glob('Modules/SSV_*.dll'),
                 *orbiter.glob('Modules/Plugin/SSV_*.dll'), *orbiter.glob('Modules/Plugin/ShuttleFDOMFD.dll')]
    for name in args.case or CASES:
        artefacts.extend([orbiter / 'Scenarios' / CASES[name]['scenario'], orbiter / 'Missions' / 'SSV' / (CASES[name]['mission'] + '.json')])
    identity['sha256'] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in artefacts if path.is_file()}
    (out / 'identity.json').write_text(json.dumps(identity, indent=2), encoding='utf-8')
    with visual_configuration(orbiter, out, args.headless, args.fast_visual):
        for name in args.case or CASES:
            print(f'START {name}', flush=True)
            try:
                case = dict(CASES[name], fixed_step=args.fixed_step, headless=args.headless, fast_visual=args.fast_visual)
                result = (reload_ascent_case(orbiter, exe, name, case, out / name, args.timeout) if 'reload_met' in case else
                          run_case(orbiter, exe, name, case, out / name, args.timeout))
                if case['kind'] == 'rms' and result['status'] == 'PASS':
                    reloaded = run_case(orbiter, exe, name + '-reloaded', case, out / (name + '-reloaded'), args.timeout, out / name / 'checkpoint.scn')
                    result['reload'] = reloaded
                    result['status'] = reloaded['status']
                    if reloaded['status'] == 'PASS':
                        before = [float(v) for v in result['metrics']['final_angles'].split(',')]
                        after = [float(v) for v in reloaded['metrics']['initial_angles'].split(',')]
                        if len(before) != 6 or len(after) != 6 or any(not math.isfinite(a-b) or abs(a-b) > 0.1 for a, b in zip(before, after)):
                            result.update(status='FAIL', reason='joint pose changed after scenario reload')
                        else:
                            result['reason'] = 'RMS SINGLE/DIRECT motion and saved joint pose verified before and after reload'
                    else:
                        result['reason'] = 'RMS reload failed: ' + reloaded['reason']
                if case['kind'] == 'pyro' and result['status'] == 'PASS':
                    resume = dict(case, phase='reload', actions=[action('SIM', 1, 'WARP', 1), action('SIM', 10, 'SAVE', '@CHECKPOINT@')])
                    reloaded = run_case(orbiter, exe, name + '-reloaded', resume, out / (name + '-reloaded'), args.timeout, out / name / 'checkpoint.scn')
                    result.update(reload=reloaded, status=reloaded['status'], reason=reloaded['reason'])
                    if result['status'] == 'PASS':
                        key = 'detached_angles' if case['jettison'] else 'joint_angles'
                        if any(abs(a-b) > 0.1 for a, b in zip(result['metrics'][key], reloaded['metrics'][key])):
                            result.update(status='FAIL', reason='pyrotechnic pose changed after reload')
            except Exception as exc:
                result = dict(case=name, status='FAIL', reason=f'{type(exc).__name__}: {exc}')
            results.append(result)
            print(f'{result["status"]} {name}: {result["reason"]}', flush=True)
            (out / 'results.json').write_text(json.dumps(results, indent=2, allow_nan=False), encoding='utf-8')
            with (out / 'results.csv').open('w', newline='', encoding='utf-8') as file:
                writer = csv.DictWriter(file, fieldnames=['case', 'status', 'reason', 'wall_seconds'], extrasaction='ignore')
                writer.writeheader()
                writer.writerows(results)
    return 0 if all(r['status'] == 'PASS' for r in results) else 1


def is_x86_pe(path):
    try:
        with path.open('rb') as file:
            if file.read(2) != b'MZ':
                return False
            file.seek(0x3c)
            offset, = struct.unpack('<I', file.read(4))
            file.seek(offset)
            return file.read(6) == b'PE\x00\x00\x4c\x01'
    except (OSError, struct.error):
        return False


def self_test():
    case = entry(1)
    nav = [('SYS', {'can_p': '1', 'active_gpc': '1', 'mm_p': '304', 'acc': '1', 'simt': '10'}),
           ('SYS', {'can_p': '1', 'active_gpc': '1', 'mm_p': '305', 'acc': '1', 'simt': '20'}),
           ('TOUCHDOWN', {'rwy': 'KSC15', 'rwy_len_ft': '15000', 'rwy_width_ft': '300', 'simt': '20'}),
           ('SYS', {'can_p': '1', 'active_gpc': '1', 'mm_p': '305', 'acc': '1', 'simt': '40'}),
           ('STOP', {'rwy': 'KSC15', 'x_ft': '3000', 'y_ft': '0', 'simt': '40'})]
    assert analyse(case, nav, True, {})['status'] == 'PASS'
    assert analyse(case, nav[:-1], True, {})['status'] == 'FAIL'
    assert analyse(case, nav, False, {})['status'] == 'FAIL'
    assert analyse(entry(1, True), nav, True, {})['status'] == 'FAIL'
    switched = [('SYS', {'can_p': '0', 'can_b': '1', 'active_gpc': '5', 'run1': '0', 'run5': '1', 'out5': '1', 'mm_b': '304', 'acc': '1', 'simt': '5'})] + nav
    assert analyse(entry(1, True), switched, True, {})['status'] == 'FAIL'
    assert analyse(case, nav + [('ROLLOUT_INCOMPLETE', {'reason': 'off_selected_runway'})], True, {})['status'] == 'FAIL'
    nav[-1][1]['y_ft'] = '151'
    assert analyse(case, nav, True, {})['status'] == 'FAIL'
    nav[-1][1]['y_ft'] = 'nan'
    assert analyse(case, nav, True, {})['status'] == 'FAIL'
    assert analyse(ascent('STS-1', 1), [], True, {})['status'] == 'FAIL'
    mission = {'Legacy Launch Parameters': {'MECOAlt': 117498.2, 'MECOVel': 7966.002, 'MECOFPA': 1.45408}}
    ap, pe = target_apsides(mission['Legacy Launch Parameters'])
    launch = [('SYS', {'can_p': '1', 'active_gpc': '1', 'acc': '1', 'met': '20', 'simt': '20'}),
              ('ASC_TRUTH', {'mm': '102', 'met': '1', 'simt': '1'}),
              ('ASC_EVENT', {'kind': 'MECO_STATE', 'cmd': '1', 'can': '1', 'gpc': '1', 'init': '0', 'simt': '500', 'met': '500'}),
              ('ASC_EVENT', {'kind': 'SSME_ZERO', 'simt': '505', 'met': '505'}),
              ('ASC_TRUTH', {'mm': '103', 'met': '505', 'simt': '505', 'apsides_valid': '1', 'apo_m': str(ap), 'per_m': str(pe)})]
    assert analyse(ascent('STS-31', 1), launch, True, mission)['status'] == 'UNVERIFIED'
    launch[-1][1]['apo_m'] = str(ap + 4 * 1852)
    assert analyse(ascent('STS-31', 1), launch, True, mission)['status'] == 'FAIL'
    assert prediction_metrics([]) == {'markers': [], 'tgo': {}}
    print('flight-acceptance parser/verdict self-test passed (synthetic records only)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
