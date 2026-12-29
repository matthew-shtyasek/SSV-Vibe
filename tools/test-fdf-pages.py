"""Validate paper FDF generation against every shipped mission workbook."""

import importlib.util
import json
import os
import unittest
from pathlib import Path


MODULE_PATH = Path(__file__).with_name('gen-fdf-pages.py')
SPEC = importlib.util.spec_from_file_location('fdf_pages', MODULE_PATH)
FDF = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(FDF)
FONTS = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts'


class PaperFdfTests(unittest.TestCase):
    def test_all_missions(self):
        catalogue = json.loads(FDF.CATALOG.read_text(encoding='utf-8'))
        workbooks = sorted(FDF.WORKBOOKS.glob('*.xls'))
        self.assertEqual(len(workbooks), 10)
        for path in workbooks:
            with self.subTest(mission=path.stem):
                source = FDF.read_procedures(path)
                routes = FDF.route_procedures(source, catalogue, FDF.mission_features(path))
                result = FDF.build_mission(path, catalogue, FONTS)
                books = {book['id']: book for book in result['books']}
                for book in books.values():
                    layout = FDF.PageLayout(book, FONTS)
                    self.assertTrue(1 <= len(book['tabs']) <= 4)
                    self.assertEqual(len({t['label'] for t in book['tabs']}),len(book['tabs']))
                    self.assertEqual(len({t['page'] for t in book['tabs']}),len(book['tabs']))
                    self.assertTrue(all(t['page'] in {1,*[s['page'] for s in book['sections']]} for t in book['tabs']))
                    self.assertTrue(all(1 <= tab['page'] < len(book['pages']) for tab in book['tabs']))
                    self.assertTrue(all(0 <= page < len(book['pages']) for page in book['legacy']))
                    self.assertGreater(len(book['legacy']),1)
                    for number, page in enumerate(book['pages']):
                        self.assertEqual(page['number'], number)
                        for line in page['lines']:
                            self.assertNotIn('FORK ',line['text'].upper())
                            self.assertNotIn('AUTO ONLY CHECKS',line['text'].upper())
                            font = getattr(layout, line['style'])
                            self.assertLessEqual(line['x'] + font.getlength(line['text']), layout.width - FDF.RIGHT + 1)
                            self.assertLessEqual(line['y'] + FDF.LINE_HEIGHT, FDF.CONTENT_BOTTOM)
                        for link in page['links']:
                            dest = link['destination']
                            self.assertEqual(books[dest['book']]['pages'][dest['page']]['title'], link['group'])
                            x0, y0, x1, y1 = link['rect']
                            self.assertTrue(0 <= x0 < x1 <= layout.width)
                            self.assertTrue(FDF.CONTENT_Y <= y0 < y1 <= FDF.CONTENT_BOTTOM)
                    for section in book['sections']:
                        group = section['group']
                        self.assertIn(book['id'], routes[group])
                        self.assertEqual(book['pages'][section['page']]['title'], group)
                        rendered = []
                        for page in book['pages']:
                            if page['title'] == group:
                                rendered.extend(page['source_rows'])
                        ordered_unique = list(dict.fromkeys(rendered))
                        self.assertEqual(ordered_unique, [row['source_row'] for row in source[group]['rows']])
                for group, editions in routes.items():
                    for edition in editions:
                        self.assertIn(group, [section['group'] for section in books[edition]['sections']])
                    for row in source[group]['rows']:
                        title, note = FDF.paper_words(row)
                        for phrase in ('PRO to start', 'COMPLETE - PRO', 'PRO skips',
                                       'PRO to skip repeat command', 'press PRO', 'FAIL defers'):
                            self.assertNotIn(phrase, title + ' ' + note)
                self.assertEqual(set(source), set(routes) | set(result['omitted_groups']))
                if path.stem == 'STS-1':
                    self.assertNotIn('PDRS', books)
                    self.assertIn('Fork RMS EE Rigid Check', result['omitted_groups'])

    def test_real_dps_pro_is_preserved(self):
        row = {'text': 'OPS 301 PRO', 'info': 'Use NAV Deorbit preparation early.', 'call': '', 'fail': ''}
        text, note = FDF.paper_words(row)
        self.assertEqual(text, 'OPS 301 PRO')
        self.assertEqual(note, 'Refer to Deorbit preparation early.')

    def test_paper_navigation_contains_no_mfd_card_action(self):
        row = {'text': 'RMS activation (PRO / FAIL)',
               'info': 'PRO when the mission calls for this operation. FAIL to defer; the card remains available through NAV.',
               'call': 'RMS activation', 'fail': ''}
        text, note = FDF.paper_words(row)
        self.assertEqual(text, 'RMS activation')
        self.assertIn('Otherwise defer', note)
        self.assertNotIn('NAV', note)


if __name__ == '__main__':
    unittest.main()
