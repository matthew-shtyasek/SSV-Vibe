"""Render SSV simulator FDF pages from the mission Checklist MFD workbooks.

Requires xlrd and Pillow. No source XLS is modified. The catalogue assigns
existing procedure sheets to paper editions; it contains no procedure text.
Only requested missions are rendered. Use --validate for all ten workbooks
without writing texture files. The JSON manifest describes page UVs, links,
sections and source rows for consumers of the textures.
"""

import argparse
import json
import os
import re
import random
import math
import zipfile
from collections import defaultdict
from functools import lru_cache
from pathlib import Path

import xlrd
from PIL import Image, ImageDraw, ImageFont, ImageFilter


ROOT = Path(__file__).resolve().parent.parent
CATALOG = Path(__file__).with_name('fdf-catalog.json')
LEGACY_CATALOG = Path(__file__).with_name('fdf-legacy-pages.json')
WORKBOOKS = ROOT / 'Doc/SSV/Checklists'
MISSION_DATA = ROOT / 'Missions/SSV'
TEXTURE_SIZE = 1024
PAPER_WIDTH = {'small': 768, 'large': 791}
PAPER = (247, 246, 240)
INK = (25, 26, 25)
NOTE = (62, 62, 58)
HEADER_Y = 102
CONTENT_Y = 220
CONTENT_BOTTOM = 930
LEFT = 105
RIGHT = 40
LINE_HEIGHT = 28


def printed_title(name):
    return re.sub(r'^Fork\s+', '', name, flags=re.I)


def section_tabs(sections):
    """Select up to three distinct procedure starts, with meaningful short labels."""
    tabs = [{'label': 'CONT', 'page': 1}]
    used = {'CONT'}
    candidates = [sections[i] for i in dict.fromkeys(i * len(sections) // 3 for i in range(3))]
    for section in candidates + sections:
        if len(tabs) == 4:
            break
        if section['page'] in {tab['page'] for tab in tabs}:
            continue
        words = re.findall(r'[A-Z0-9]+', printed_title(section['group']).upper())
        meaningful = [word for word in words if word not in {'DEORBIT', 'DEORB', 'CHECK', 'CHECKLIST', 'PROCEDURE', 'AND', 'THE', 'FOR'}]
        labels = [word[:7] for word in meaningful + words]
        labels += [''.join(word[0] for word in words)[:7]]
        label = next((name for name in labels if name and name not in used), None)
        if label:
            used.add(label)
            tabs.append({'label': label, 'page': section['page']})
    return tabs


@lru_cache(maxsize=1)
def orbiter_silhouette():
    """Orthographic top projection of the shipped orbiter's exterior groups."""
    names = {'FUSELAGE_WING', 'FUSELAGE_FWD_MID_AFT', 'FUSELAGE_UNDERSIDE','FRCS_POD','WINDOWS',
             'PLBD_EXTERIOR_RIGHT','PLBD_EXTERIOR_LEFT',
             'OMS_POD_LEFT', 'OMS_POD_RIGHT', 'OME_LEFT', 'OME_RIGHT', 'BODYFLAP',
             'LEFT_OUTBOARD_ELEVON', 'LEFT_INBOARD_ELEVON', 'RIGHT_OUTBOARD_ELEVON', 'RIGHT_INBOARD_ELEVON'}
    projected = []
    def project(path, groups, transform):
        lines=path.read_text(encoding='latin-1').splitlines(); label=''
        for i,line in enumerate(lines):
            if line.startswith('LABEL '):label=line[6:]
            elif line.startswith('GEOM ') and label in groups:
                nv,nt=map(int,line.split()[1:3]);vertices=[transform(*map(float,s.split()[:3])) for s in lines[i+1:i+1+nv]]
                for t in lines[i+1+nv:i+1+nv+nt]:projected.append([vertices[j] for j in map(int,t.split()[:3])])
    project(ROOT/'Meshes/SSV/OV/OV.msh',names,lambda x,y,z:(x,-z))
    # SSME_FPL is an independent mesh in SSV. Use the actual nozzle groups
    # at SSME_REF and installation angles from OV/ParameterValues.h.
    for (ox,oy,oz),pitch,yaw in zip(((0,.6651,-12.464),(-1.3462,-1.884044,-13.052518),(1.3462,-1.884044,-13.052518)),(-16,-10,-10),(0,-3.5,3.5)):
        c,s=math.cos(math.radians(pitch)),math.sin(math.radians(pitch));cy,sy=math.cos(math.radians(yaw)),math.sin(math.radians(yaw))
        def engine(x,y,z):
            z=y*s+z*c
            return ox+x*cy+z*sy,-(oz-x*sy+z*cy)
        project(ROOT/'Meshes/SSV/OV/SSME_FPL.msh',{'NOZZLE'},engine)
    x0 = min(p[0] for t in projected for p in t); x1 = max(p[0] for t in projected for p in t)
    y0 = min(p[1] for t in projected for p in t); y1 = max(p[1] for t in projected for p in t)
    scale = 420 / (y1-y0)
    mask = Image.new('L', (int((x1-x0)*scale)+8, 448), 0)
    d = ImageDraw.Draw(mask)
    for t in projected:
        d.polygon([((x-x0)*scale+4, (y-y0)*scale+4) for x,y in t], fill=255)
    mask=mask.filter(ImageFilter.MaxFilter(3)).filter(ImageFilter.MinFilter(3))
    # Heal tiny internal seams between the multiple exterior mesh groups.
    ImageDraw.floodfill(mask,(0,0),128)
    mask=mask.point(lambda value:0 if value==128 else 255)
    return mask.crop(mask.getbbox())


def draw_orbiter_mark(image, center, top, size):
    draw = ImageDraw.Draw(image)
    draw.polygon([(center,top),(center-size*.60,top+size),(center+size*.60,top+size)], outline=INK,width=4)
    source = orbiter_silhouette()
    target_height = int(size*.75)
    mask = source.resize((int(source.width*target_height/source.height),target_height), Image.Resampling.LANCZOS)
    image.paste(INK,(int(center-mask.width/2),int(top+size*.15)),mask)


def value(row, index):
    if index >= len(row) or row[index] == '':
        return ''
    item = row[index]
    if isinstance(item, float) and item.is_integer():
        return str(int(item))
    return str(item).strip()


def read_procedures(path):
    workbook = xlrd.open_workbook(str(path))
    table = workbook.sheet_by_name('GROUPS')
    procedures = {}
    for row_index in range(1, table.nrows):
        group = table.row_values(row_index)
        name = value(group, 0)
        if not name:
            continue
        if name in procedures:
            raise ValueError(f'{path.name}: duplicate GROUPS entry {name}')
        sheet = workbook.sheet_by_name(name)
        rows = []
        for index in range(1, sheet.nrows):
            source = sheet.row_values(index)
            if not value(source, 0):
                continue
            rows.append({
                'source_row': index + 1, 'text': value(source, 0),
                'time': value(source, 1), 'event': value(source, 2),
                'panel': value(source, 3), 'heading': value(source, 4),
                'subheading': value(source, 5), 'info': value(source, 7),
                'call': value(source, 11), 'fail': value(source, 12),
            })
        procedures[name] = {'rows': rows, 'event': value(group, 3), 'time': value(group, 1)}
    return procedures


def mission_features(path):
    filename = MISSION_DATA / f'{path.stem}.json'
    if not filename.exists():
        return None
    orbiter = json.loads(filename.read_text(encoding='utf-8-sig'))['Orbiter Vehicle']
    sill = orbiter.get('Payload Bay', {}).get('Port Longeron Sill', {})
    return {'RMS': bool(sill.get('RMS'))}


def omitted_procedures(procedures, catalogue, features):
    excluded = {name: 'retired diagnostic' for name in catalogue['excluded'] if name in procedures}
    if features is not None:
        for name, hardware in catalogue['hardware_requirements'].items():
            if name in procedures and not features[hardware]:
                excluded[name] = f'{hardware} absent in mission configuration'
    return excluded


def route_procedures(procedures, catalogue, features=None):
    routes = defaultdict(list)
    excluded = omitted_procedures(procedures, catalogue, features)
    for book in catalogue['books']:
        for group in book['groups']:
            if group in procedures and group not in excluded:
                routes[group].append(book['id'])
    missing = set(procedures) - set(routes) - set(excluded)
    if missing:
        raise ValueError(f'Unassigned procedure groups: {sorted(missing)}')
    for name in routes:
        for row in procedures[name]['rows']:
            for target in (row['call'], row['fail']):
                if target and target not in routes:
                    raise ValueError(f'{name} row {row["source_row"]}: unresolved FDF reference {target}')
    return routes


def paper_words(row):
    """Change only identified Checklist MFD navigation wording.

    Actual DPS PRO/EXEC commands are left intact. The original source row
    remains available in the workbook. The explicit mappings preserve the
    simulator card's conditional actions and its branching target.
    """
    title, info = row['text'], row['info']
    if row['call'] or row['fail']:
        title = title.replace(' (PRO / FAIL)', '')
    titles = {
        'Ingress switch configuration - PRO to start': 'Ingress switch configuration',
        'Configuration before T-32 min - PRO to start': 'Configuration before T-32 min',
        'INGRESS SWITCH CHECK COMPLETE - PRO': 'INGRESS SWITCH CHECK COMPLETE',
        'POST INGRESS COMPLETE - PRO; T-32 list starts by itself': 'POST INGRESS COMPLETE - next: T-32',
    }
    title = titles.get(title, title)
    replacements = {
        'PRO when the mission calls for this operation. FAIL to defer; the card remains available through NAV.':
            'Perform when the mission calls for this operation. Otherwise defer.',
        'PRO if mission requires opening payload bay. FAIL if mission does not require opening; confirm payload and thermal constraints.':
            'Perform if mission requires opening payload bay. Otherwise omit; confirm payload and thermal constraints.',
        'PRO when the mission plan requires this; FAIL to defer to NAV.':
            'Perform when the mission plan requires this; otherwise defer.',
        'PRO if planned OMS-1; FAIL for direct insertion.':
            'Perform if OMS-1 is planned; omit for direct insertion.',
        'Standard: PRO the OMS-1 child. Direct: FAIL the OMS-1 child and continue to MM105.':
            'Standard insertion: perform OMS-1 Burn. Direct insertion: omit OMS-1 Burn and continue to MM105.',
        'After setup and start of maneuver, PRO if enough time to complete before TIG. FAIL defers until actual OMS-2 completion.':
            'After setup and start of maneuver, perform if enough time remains before TIG; otherwise defer until actual OMS-2 completion.',
        'Only after actual dump/stow; PRO if time permits. FAIL defers until actual OMS-2 completion.':
            'Only after actual dump/stow; perform if time permits; otherwise defer until actual OMS-2 completion.',
        'Only after MPS safing; PRO if time permits. FAIL defers until actual OMS-2 completion.':
            'Only after MPS safing; perform if time permits; otherwise defer until actual OMS-2 completion.',
        'Only after MPS safing, PRO if time permits. FAIL defers until actual OMS-2 completion.':
            'Only after MPS safing; perform if time permits; otherwise defer until actual OMS-2 completion.',
        'Open if not already verified; FAIL to continue directly if checks already complete.':
            'Perform if not already verified; otherwise continue.',
        'PRO opens time-critical insertion card on MM104; skip only if no burn required.':
            'At MM104 perform the time-critical insertion procedure; skip only if no burn required.',
        'When cleared for departure; FAIL to defer.': 'When cleared for departure; otherwise defer.',
        'PRO after attitude command if time permits; FAIL defers to OMS-2 cutoff.':
            'Perform after attitude command if time permits; otherwise defer to OMS-2 cutoff.',
        'PRO only after dump; FAIL defers to cutoff.': 'Perform only after dump; otherwise defer to cutoff.',
        'PRO only after MPS safing; FAIL defers to cutoff.': 'Perform only after MPS safing; otherwise defer to cutoff.',
        'Only after MPS safing and when TIG permits; if required, defer via FAIL on parent.':
            'Only after MPS safing and when TIG permits; defer if required.',
        "Completes by itself at ET separation. If 'SEP INH': press FAIL for the SEP INH steps.":
            "Verify actual ET separation. If 'SEP INH', perform the SEP INH steps.",
        'Not modelled in SSV v1.16: visual check, press PRO.': 'Not modelled in SSV v1.16: visual check.',
        'R14 breakers on these rows are not checklist items in SSV: press PRO.':
            'R14 breakers on these rows require manual verification in SSV.',
        'If complete this step returns immediately; otherwise continue shutdown.':
            'If already complete, continue; otherwise complete shutdown.',
    }
    info = replacements.get(info, info)
    info = info.replace('PRO skips unselected engine only.', 'Skip only the unselected engine.')
    info = info.replace('PRO skips only unselected engine.', 'Skip only the unselected engine.')
    info = info.replace('PRO to skip repeat command.', 'omit the repeated command.')
    info = info.replace('EXEC sets the read+set switches; breakers are check only.',
                        'Set the switches as listed; breakers are check only.')
    info = info.replace('do not run this list with EXEC later in the count.',
                        'do not repeat this switch configuration later in the count.')
    if 'not modelled' in info.lower() or 'checklist item' in info.lower():
        info = info.replace(', press PRO.', '.')
        info = info.replace(': press PRO for each line.', '.')
        info = info.replace(': press PRO.', '.')
    info = info.replace('Use NAV Deorbit preparation early', 'Refer to Deorbit preparation early')
    info = info.replace('are available in NAV.', 'are available in the FDF.')
    # Explicit editorial changes for simulator-only commentary; actual OPS,
    # ITEM, EXEC, PRO, physical AUTO/NAV switch positions remain untouched.
    translations = {
        'Review the mission PDF first. AUTO only checks the labeled indication; confirm loads, temperatures, leak status and failure procedures manually.':
            'Confirm loads, temperatures, leak status and applicable failure procedures.',
        'For degraded power use Procedures_checklist_RU.pdf and EPS indications.':
            'For degraded power, refer to appropriate contingency procedures and EPS indications.',
        'Use the mission PDF and PDRS display; check stow/latches, EE and payload constraints.':
            'Use PDRS display; check stow/latches, EE and payload constraints.',
        'Configure orbit systems per mission PDF': 'Configure orbit systems per mission plan',
        'Perform boiler and hydraulic readiness steps in the mission PDF.': 'Perform boiler and hydraulic readiness steps.',
        'Use mission PDF and monitor launch sequence.': 'Monitor launch sequence.',
        'Use mission-specific PDF and I-loads. Confirm planned OMS Assist and launch configuration.':
            'Confirm planned OMS Assist, I-loads and launch configuration.',
        'Completes by itself at SRB separation. Backup AUTO SEP at 2:21.': 'Verify SRB separation. Backup AUTO SEP at 2:21.',
        'DFI is passive in SSV. Nominal STS-1 flight test measurements cannot be reproduced by opening a payload control page.': 'DFI measurements are passive.',
        'If the doors do not move in SSV, check PL BAY MECH PWR SYS (two) - ON (SSV only, not in the FDF step).':
            'If doors do not move, verify PL BAY MECH PWR SYS (two) - ON.',
        'SSV disengages BFS via OUTPUT 5 leaving BACKUP: BFS releases FC buses, PASS GPC 1 FC writes resume. A dedicated F6 BFC DISENGAGE physical switch is not on the F6 mesh (documented limitation).':
            'Set OUTPUT 5 out of BACKUP; verify BFS releases FC buses and PASS GPC 1 FC writes resume.',
        'Real experiments have no working electronics in SSV. No RMS or ODS operations are applicable.': 'No RMS or ODS operations applicable.',
        'The SSU checklist says CSM; the switch positions are PL, SM and GNC.': 'Switch positions: PL, SM and GNC.',
        'R11L in the FDF; R12L in SSV.': 'Verify panel R12L.',
        'R11L in the FDF; SSV names this panel R12L.': 'Verify panel R12L.',
        'A7L in the FDF; SSV names this panel A8 when the ODS is fitted, so items have no panel prefix.': 'Verify A8 with ODS installed.',
        'A7L in the FDF; SSV names this panel A8 when the ODS is fitted, so the item has no panel prefix.': 'Verify A8 with ODS installed.',
        'The simplified SSV GPC does not implement these memory configuration, BFS mode or TFL transfer commands. Verify the intended CRT mode/display, then continue.':
            'Verify the intended CRT mode/display, then continue.',
        'The generic ORB OPS book is not part of the STS-126 set; the called list is a short SSV version.': '',
        'The FDF calls KU-BD ANT DEPLOY/ACTIVATION from the generic ORB OPS book, which is not in the STS-126 set. These steps only drive the SSV switches; end state matches the RNDZ book (KU ANT GND, KU MODE COMM, sel GPC, CNTL CMD).':
            'Verify KU ANT GND, KU MODE COMM, sel GPC, CNTL CMD.',
        'The generic Deorbit Prep book is not in the STS-126 set (the Flight Plan says GO TO DEORBIT PREP). These are the TIG- milestones named in PI 2-4; the PLBD/Ku lists below drive the SSV switches.':
            'TIG milestones per PI 2-4. GO TO DEORBIT PREP per Flight Plan.',
        'Retired diagnostic card. CLOSE or PRO to continue.': '',
        'Confirm switch position; thermal response of this heater is not modeled.':'Confirm heater switch position.',
        'GPC/CRT 3/n EXEC uses the desired powered CRT number n (1-4); historical CONFIG 45/46/47 only if implemented and required.':'GPC/CRT 3/n EXEC; n = desired powered CRT (1-4).',
        'L1 and L2 are not modelled as checklist items in SSV.':'Verify L1 and L2 indications.',
        'Not modelled as checklist items in SSV: visual check.':'Visual check.',
        'Nominal automatic vacuum inerting is modeled. Historical R4 vent/fill-drain controls are not modeled.':'Verify nominal automatic vacuum inerting.',
        'R4 isolation valves are not modeled; verify engine stow and guidance status.':'Verify engine stow and guidance status.',
        'STS-1 and STS-8 FDF cooling control is not modeled. It is not the A12 heater.':'Historical cooling control is separate from the A12 heater.',
    }
    title = translations.get(title, title).replace(' (SSV short version)', '').replace('without modeled faults', 'with no fault indications')
    info = translations.get(info, info)
    info = re.sub(r'\bFork\s+', '', info, flags=re.I)
    info = re.sub(r'\b(?:SSV default)\b', 'Nominal', info, flags=re.I)
    info = re.sub(r'\b(?:next INFO shows)\b', 'Verify', info, flags=re.I)
    # These are implementation notes about individual simulated controls,
    # not flight instructions; any operational clause before them is retained.
    info = re.sub(r'[^.!?]*(?:not (?:modelled|modeled|checklist items?|a checklist item)(?: as (?:an )?items?)? in SSV|not (?:a )?checklist items? in SSV|not implemented in SSV)[^.!?]*(?:[.!?]|$)', '', info, flags=re.I)
    info = re.sub(r'\b(?:in|of) SSV(?: v\d+(?:\.\d+)*)?\b', '', info, flags=re.I)
    info = info.replace('Only switches modelled  are listed; everything else is per the paper list.', '')
    info = info.replace('SSV also accepts BFS bundle line 0 command.', '')
    info = info.replace('Do not select early merely to advance the checklist.', 'Select only at the planned mission time.')
    info = info.replace('do not advance solely to satisfy the checklist.', 'advance only when targeting and guidance are confirmed.')
    info = info.replace('Real LSS damping and exact AUTO 1-4 trajectories are not simulated/verified.', '')
    info = info.replace('Historical IUS state transfer itself is not modeled.', '')
    info = info.replace('ITEM 25 memory XFER is not modeled; BFS software is resident in main memory.', 'Verify BFS software resident in main memory.')
    info = re.sub(r'\s{2,}', ' ', info).strip()
    return title, info


class PageLayout:
    def __init__(self, book, font_directory):
        self.width = PAPER_WIDTH[book['format']]
        self.normal = ImageFont.truetype(str(font_directory / 'arial.ttf'), 22)
        self.bold = ImageFont.truetype(str(font_directory / 'arialbd.ttf'), 22)
        self.small = ImageFont.truetype(str(font_directory / 'arial.ttf'), 19)
        self.title = ImageFont.truetype(str(font_directory / 'arialbd.ttf'), 28)

    def wrap(self, text, font, max_width):
        lines = []
        for paragraph in text.splitlines():
            line = ''
            for word in paragraph.split():
                candidate = f'{line} {word}'.strip()
                if line and font.getlength(candidate) > max_width:
                    lines.append(line)
                    line = ''
                if font.getlength(word) > max_width:
                    for letter in word:
                        if line and font.getlength(line + letter) > max_width:
                            lines.append(line)
                            line = ''
                        line += letter
                else:
                    line = f'{line} {word}'.strip()
            if line:
                lines.append(line)
        return lines

    def procedure(self, name, procedure, routes):
        pages = []
        page = None
        y = CONTENT_Y

        def append(text, style, source_row, indent=0, target=None, panel=''):
            nonlocal page, y
            font = getattr(self, style)
            first=True
            for line in self.wrap(text, font, self.width - LEFT - RIGHT - indent):
                if page is None or y + LINE_HEIGHT > CONTENT_BOTTOM:
                    page = {'title': name, 'lines': [], 'links': [], 'source_rows': []}
                    pages.append(page)
                    y = CONTENT_Y
                page['lines'].append({'text': line, 'style': style, 'x': LEFT + indent, 'y': y})
                if first and panel:
                    page['lines'].append({'text': panel, 'style': 'bold', 'x': LEFT, 'y': y})
                first=False
                if source_row is not None and source_row not in page['source_rows']:
                    page['source_rows'].append(source_row)
                if target is not None:
                    page['links'].append({'rect': [LEFT + indent, y, self.width - RIGHT, y + LINE_HEIGHT],
                                          'group': target})
                y += LINE_HEIGHT

        if procedure['event']:
            append(f"{procedure['event'].replace('_', ' ')} {procedure['time']} s", 'small', None)
        heading = subheading = ''
        for row in procedure['rows']:
            idx = row['source_row']
            if row['heading'] and row['heading'] != heading:
                heading = row['heading']
                append(printed_title(heading), 'bold', idx)
            if row['subheading'] and row['subheading'] != subheading:
                subheading = row['subheading']
                append(printed_title(subheading), 'bold', idx)
            title, info = paper_words(row)
            if row['event']:
                append(f"{row['event'].replace('_', ' ')} {row['time']} s", 'small', idx)
            panel=row['panel']
            if panel and self.bold.getlength(panel)>95:
                append(panel+'  '+printed_title(title),'normal',idx,100)
            else:
                append(printed_title(title), 'normal', idx, 100, panel=panel)
            if info:
                append(info, 'small', idx, 112)
            for field, label in (('call', 'SEE'), ('fail', 'IF CONTINGENCY: SEE')):
                target = row[field]
                if target:
                    destination = '/'.join(routes[target])
                    append(f'{label} {destination} - {printed_title(target)}', 'bold', idx, 112, target)
            y += 14
        return pages

    def contents(self, sections):
        pages = []
        page = None
        y = CONTENT_Y
        for section in sections:
            lines = self.wrap(printed_title(section['group']), self.normal, self.width - LEFT - RIGHT - 60)
            height = len(lines) * LINE_HEIGHT + 10
            if page is None or y + height > CONTENT_BOTTOM:
                page = {'title': 'Contents', 'lines': [], 'links': [], 'source_rows': []}
                pages.append(page)
                y = CONTENT_Y
            top = y
            for line in lines:
                page['lines'].append({'text': line, 'style': 'normal', 'x': LEFT, 'y': y})
                y += LINE_HEIGHT
            page_number = str(section['page'])
            page['lines'].append({'text': page_number, 'style': 'normal',
                                  'x': int(self.width - RIGHT - self.normal.getlength(page_number)), 'y': top})
            page['links'].append({'rect': [LEFT, top, self.width - RIGHT, y], 'group': section['group']})
            y += 10
        return pages

    def image(self, page, book, mission):
        image = Image.new('RGB', (TEXTURE_SIZE, TEXTURE_SIZE), PAPER)
        draw = ImageDraw.Draw(image)
        if page['title'] == 'Cover':
            colors = {'ASC': (220,204,163), 'POST': (211,155,141), 'ORB': (211,155,141), 'ENT': (211,155,141)}
            image.paste(colors.get(book['id'], (232,229,210)), (0,0,self.width,1024))
            draw.rectangle((LEFT,98,self.width-RIGHT,912),outline=INK,width=2)
            center=(LEFT+self.width-RIGHT)//2
            draw.text((center,134), 'NATIONAL SPACE TRANSPORTATION SYSTEM', font=self.small, fill=INK,anchor='ma')
            draw.text((center,174), 'FLIGHT DATA FILE', font=self.title, fill=INK,anchor='ma')
            draw_orbiter_mark(image,center,244,240)
            y = 520
            cover_title = 'ORBIT OPS\nCHECKLIST' if book['id']=='ORB' else book['title'].upper()
            for line in self.wrap(cover_title, self.title, self.width - LEFT - RIGHT):
                draw.text((center, y), line, font=self.title, fill=INK,anchor='ma')
                y += 40
            draw.text((center, y + 45), mission, font=self.bold, fill=INK,anchor='ma')
            draw.text((center, 865), 'SSV SIMULATION EDITION', font=self.small, fill=NOTE,anchor='ma')
            spine=Image.new('RGBA',(620,26),(0,0,0,0));ImageDraw.Draw(spine).text((310,13),f'{book["id"]} C/L  •  {mission}',font=self.small,fill=INK,anchor='mm')
            spine=spine.rotate(90,expand=True);image.paste(spine,(77,(1024-spine.height)//2),spine)
            return image
        heading_lines = self.wrap(printed_title(page['title']).upper(), self.title, self.width - LEFT - RIGHT)
        heading_font = self.title if len(heading_lines) <= 2 else self.bold
        heading_lines = self.wrap(printed_title(page['title']).upper(), heading_font, self.width - LEFT - RIGHT)
        for index, line in enumerate(heading_lines):
            draw.text((LEFT, HEADER_Y + 26 * index), line, font=heading_font, fill=INK)
        draw.line((LEFT, 166, self.width - RIGHT, 166), fill=NOTE, width=2)
        if page['title'] != 'Contents':
            draw.text((LEFT,181),'PANEL',font=self.small,fill=INK)
            draw.text((LEFT+100,181),'PROCEDURE',font=self.small,fill=INK)
            draw.line((LEFT,209,self.width-RIGHT,209),fill=NOTE,width=1)
        for line in page['lines']:
            font = getattr(self, line['style'])
            color = NOTE if line['style'] == 'small' else INK
            draw.text((line['x'], line['y']), line['text'], font=font, fill=color)
        draw.line((LEFT, 948, self.width - RIGHT, 948), fill=NOTE, width=1)
        draw.text((LEFT, 961), f'{book["id"]}/{mission}', font=self.small, fill=INK)
        draw.text((self.width - RIGHT, 961), str(page['number']), font=self.small, anchor='ra', fill=INK)
        return image


def build_mission(path, catalogue, fonts, output=None, preview=False):
    procedures = read_procedures(path)
    features = mission_features(path)
    routes = route_procedures(procedures, catalogue, features)
    mission = path.stem
    legacy = json.loads(LEGACY_CATALOG.read_text(encoding='utf-8')).get(mission,{})
    books = []
    group_index = defaultdict(list)
    for definition in catalogue['books']:
        groups = [name for name in procedures if definition['id'] in routes.get(name, ())]
        if not groups:
            continue
        layout = PageLayout(definition, fonts)
        sections = []
        pages = []
        for group in groups:
            sections.append({'group': group, 'page': len(pages) + 1})
            pages.extend(layout.procedure(group, procedures[group], routes))
        contents = layout.contents(sections)
        for section in sections:
            section['page'] += len(contents)
            group_index[section['group']].append({'book': definition['id'], 'page': section['page']})
        contents = layout.contents(sections)
        cover = {'title': 'Cover', 'lines': [], 'links': [], 'source_rows': []}
        pages = [cover] + contents + pages
        for number, page in enumerate(pages):
            page['number'] = number
            page['asset'] = f'{definition["id"]}/{number:04d}.dds'
        tabs = section_tabs(sections)
        legacy_map=[]
        for title, row in legacy.get(definition['id'],[]):
            matches=[p for p in pages if p['title']==title]
            legacy_map.append(next((p['number'] for p in matches if row in p['source_rows']),matches[0]['number'] if matches else 1))
        books.append({'id': definition['id'], 'title': definition['title'], 'format': definition['format'],
                      'uv': [0, 0, 1, 1], 'tabs': tabs, 'legacy':legacy_map,'sections': sections, 'pages': pages})

    for book in books:
        for page in book['pages']:
            for link in page['links']:
                candidates = group_index[link['group']]
                link['destination'] = next((entry for entry in candidates if entry['book'] == book['id']), candidates[0])
            if output is not None:
                destination = output / mission / page['asset']
                destination.parent.mkdir(parents=True, exist_ok=True)
                layout = PageLayout(book, fonts)
                image = layout.image(page, book, mission)
                image.crop((0,0,layout.width,TEXTURE_SIZE)).resize((1024,1024),Image.Resampling.LANCZOS).save(destination, format='DDS', pixel_format='DXT1')
                if preview and page['number'] in (0, 1, 2):
                    image.crop((0, 0, layout.width, TEXTURE_SIZE)).save(destination.with_suffix('.png'))
    result = {'schema': 1, 'mission': mission, 'books': books,
              'mission_features': features,
              'omitted_groups': omitted_procedures(procedures, catalogue, features)}
    if output is not None:
        (output / mission / 'manifest.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        compact = {'schema': 1, 'mission': mission, 'books': []}
        for book in books:
            compact['books'].append({'id': book['id'], 'format': book['format'], 'title': book['title'],
                                     'uv': book['uv'], 'spine': f'{book["id"]}/spine.dds', 'tabs':book['tabs'], 'legacy':book['legacy'],
                                     'pages': [{'asset': p['asset'], 'links': p['links']} for p in book['pages']]})
            spine = Image.new('RGB', (1024, 1024), PAPER)
            draw = ImageDraw.Draw(spine)
            title = f'{book["id"]} — {book["title"]}'
            size = 58
            font = ImageFont.truetype(str(fonts/'arialbd.ttf'), size)
            while font.getlength(title) > 950:
                size -= 2
                font = ImageFont.truetype(str(fonts/'arialbd.ttf'), size)
            draw.text((512, 77), title, font=font, anchor='mm', fill=INK)
            for index,tab in enumerate(book['tabs']):
                x=index*256
                draw.rectangle((x,160,x+255,512),fill=((173,191,167),(163,187,190),(216,192,145),(180,193,154))[index])
                size = 48
                font = ImageFont.truetype(str(fonts/'arialbd.ttf'),size)
                while font.getlength(tab['label']) > 238:
                    size -= 2
                    font = ImageFont.truetype(str(fonts/'arialbd.ttf'),size)
                draw.text((x+128,336),tab['label'],font=font,anchor='mm',fill=INK)
            spine.save(output / mission / book['id'] / 'spine.dds', format='DDS', pixel_format='DXT1')
        (output / mission / 'runtime.json').write_text(json.dumps(compact, separators=(',', ':')), encoding='utf-8')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mission', action='append', help='Workbook stem; repeat for multiple missions')
    parser.add_argument('--output', type=Path, default=ROOT / 'build/fdf-pages')
    parser.add_argument('--fonts', type=Path, default=Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts')
    parser.add_argument('--validate', action='store_true', help='Check routing, pagination and links without textures')
    parser.add_argument('--preview', action='store_true', help='Also export the first three pages of each book as PNG')
    parser.add_argument('--package', type=Path, help='Generate all missions and pack runtime DDS and manifests')
    args = parser.parse_args()
    catalogue = json.loads(CATALOG.read_text(encoding='utf-8'))
    paths = sorted(WORKBOOKS.glob('*.xls'))
    if args.mission:
        paths = [path for path in paths if path.stem in args.mission]
        if {path.stem for path in paths} != set(args.mission):
            parser.error('One or more requested mission workbooks were not found')
    elif not args.validate and not args.package:
        parser.error('Select --mission or use --validate to avoid generating all mission textures inadvertently')
    for path in paths:
        result = build_mission(path, catalogue, args.fonts, None if args.validate else args.output, args.preview)
        print(f'{path.stem}: {len(result["books"])} books, {sum(len(b["pages"]) for b in result["books"])} pages')
    if args.package:
        if args.validate or args.mission:
            parser.error('--package requires all missions')
        args.package.parent.mkdir(parents=True, exist_ok=True)
        placeholders = ROOT / 'Textures/SSV/FDF'
        placeholders.mkdir(parents=True, exist_ok=True)
        for name in ('blank.dds', 'turn.dds', 'labels_blank.dds'):
            Image.new('RGB', (16,16), PAPER).save(placeholders/name,format='DDS',pixel_format='DXT1')
        rng=random.Random(31); fabric=Image.new('RGB',(512,512)); pixels=fabric.load()
        for y in range(512):
            for x in range(512):
                weave=(3 if x%4<2 else -3)+(3 if y%4<2 else -3)+rng.randint(-4,4)
                pixels[x,y]=(177+weave,169+weave,148+weave)
        fabric.save(placeholders/'fabric.dds',pixel_format='DXT1')
        for identifier in ('C4F','C4A','R3F','R3A'):
            badge=Image.new('RGB',(512,256),(209,204,186)); draw=ImageDraw.Draw(badge)
            draw.rectangle((15,15,497,241),outline=(125,119,105),width=4)
            draw.text((256,100),identifier,font=ImageFont.truetype(str(args.fonts/'arialbd.ttf'),78),anchor='mm',fill=INK)
            draw.text((256,181),'FDF',font=ImageFont.truetype(str(args.fonts/'arialbd.ttf'),35),anchor='mm',fill=INK)
            badge.save(placeholders/(identifier+'.dds'),pixel_format='DXT1')
        with zipfile.ZipFile(args.package, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
            for path in paths:
                mission_dir = args.output / path.stem
                manifest = json.loads((mission_dir / 'runtime.json').read_text(encoding='utf-8'))
                assets = [book['spine'] for book in manifest['books']]
                assets += [page['asset'] for book in manifest['books'] for page in book['pages']]
                files = [mission_dir / asset for asset in sorted(assets)] + [mission_dir / 'runtime.json']
                for file in files:
                    # Stable metadata makes the generated resource reproducible.
                    entry = zipfile.ZipInfo(file.relative_to(args.output).as_posix(), (2020, 1, 1, 0, 0, 0))
                    entry.compress_type = zipfile.ZIP_DEFLATED
                    archive.writestr(entry, file.read_bytes(), compresslevel=6)


if __name__ == '__main__':
    main()
