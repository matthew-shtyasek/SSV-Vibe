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
import zipfile
from collections import defaultdict
from pathlib import Path

import xlrd
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parent.parent
CATALOG = Path(__file__).with_name('fdf-catalog.json')
WORKBOOKS = ROOT / 'Doc/SSV/Checklists'
MISSION_DATA = ROOT / 'Missions/SSV'
TEXTURE_SIZE = 1024
PAPER_WIDTH = {'small': 768, 'large': 791}
PAPER = (247, 246, 240)
INK = (25, 26, 25)
NOTE = (62, 62, 58)
HEADER_Y = 45
CONTENT_Y = 132
CONTENT_BOTTOM = 930
LEFT = 90
RIGHT = 40
LINE_HEIGHT = 28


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

        def append(text, style, source_row, indent=0, target=None):
            nonlocal page, y
            font = getattr(self, style)
            for line in self.wrap(text, font, self.width - LEFT - RIGHT - indent):
                if page is None or y + LINE_HEIGHT > CONTENT_BOTTOM:
                    page = {'title': name, 'lines': [], 'links': [], 'source_rows': []}
                    pages.append(page)
                    y = CONTENT_Y
                page['lines'].append({'text': line, 'style': style, 'x': LEFT + indent, 'y': y})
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
                append(heading, 'bold', idx)
            if row['subheading'] and row['subheading'] != subheading:
                subheading = row['subheading']
                append(subheading, 'bold', idx)
            title, info = paper_words(row)
            if row['event']:
                append(f"{row['event'].replace('_', ' ')} {row['time']} s", 'small', idx)
            prefix = f"{row['panel']}   " if row['panel'] else ''
            append(prefix + title, 'normal', idx)
            if info:
                append(info, 'small', idx, 26)
            for field, label in (('call', 'SEE'), ('fail', 'IF CONTINGENCY: SEE')):
                target = row[field]
                if target:
                    destination = '/'.join(routes[target])
                    append(f'{label} {destination} - {target}', 'bold', idx, 26, target)
            y += 14
        return pages

    def contents(self, sections):
        pages = []
        page = None
        y = CONTENT_Y
        for section in sections:
            lines = self.wrap(section['group'], self.normal, self.width - LEFT - RIGHT - 60)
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
            draw.text((LEFT, 125), 'SPACE SHUTTLE', font=self.title, fill=INK)
            draw.text((LEFT, 166), 'FLIGHT DATA FILE', font=self.title, fill=INK)
            y = 340
            for line in self.wrap(book['title'].upper(), self.title, self.width - LEFT - RIGHT):
                draw.text((LEFT, y), line, font=self.title, fill=INK)
                y += 40
            draw.text((LEFT, y + 45), mission, font=self.bold, fill=INK)
            draw.text((LEFT, 865), 'SSV SIMULATION EDITION', font=self.small, fill=NOTE)
            return image
        for index, line in enumerate(self.wrap(page['title'].upper(), self.title, self.width - LEFT - RIGHT)):
            draw.text((LEFT, HEADER_Y + 32 * index), line, font=self.title, fill=INK)
        draw.line((LEFT, 116, self.width - RIGHT, 116), fill=NOTE, width=2)
        for line in page['lines']:
            font = getattr(self, line['style'])
            color = NOTE if line['style'] == 'small' else INK
            draw.text((line['x'], line['y']), line['text'], font=font, fill=color)
        draw.line((LEFT, 948, self.width - RIGHT, 948), fill=NOTE, width=1)
        draw.text((LEFT, 961), f'{book["id"]}/{mission}', font=self.small, fill=INK)
        draw.text((self.width - RIGHT, 961), str(page['number']), font=self.small, anchor='ra', fill=INK)
        # Simulator navigation printed in the page footer. The flight text
        # above remains independent of the Checklist MFD interface.
        for index, label in enumerate(('PREV', 'TOC', 'SET', 'MARK', 'MOVE', 'NEXT')):
            x = (index + .5) * self.width / 6
            draw.text((x, 992), label, font=self.small, anchor='ma', fill=INK)
        return image


def build_mission(path, catalogue, fonts, output=None, preview=False):
    procedures = read_procedures(path)
    features = mission_features(path)
    routes = route_procedures(procedures, catalogue, features)
    mission = path.stem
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
        books.append({'id': definition['id'], 'title': definition['title'], 'format': definition['format'],
                      'uv': [0, 0, layout.width / TEXTURE_SIZE, 1], 'sections': sections, 'pages': pages})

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
                image.save(destination, format='DDS', pixel_format='DXT1')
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
                                     'uv': book['uv'], 'spine': f'{book["id"]}/spine.dds',
                                     'pages': [{'asset': p['asset'], 'links': p['links']} for p in book['pages']]})
            spine = Image.new('RGB', (1024, 1024), PAPER)
            draw = ImageDraw.Draw(spine)
            bold = ImageFont.truetype(str(fonts / 'arialbd.ttf'), 92)
            regular = ImageFont.truetype(str(fonts / 'arial.ttf'), 40)
            draw.text((512, 38), book['id'], font=bold, anchor='ma', fill=INK)
            lines = PageLayout(book, fonts).wrap(book['title'], regular, 950)
            for index, line in enumerate(lines):
                draw.text((512, 150 + 46 * index), line, font=regular, anchor='ma', fill=INK)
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
        for name in ('blank.dds', 'turn.dds'):
            Image.new('RGB', (16,16), PAPER).save(placeholders/name,format='DDS',pixel_format='DXT1')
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
