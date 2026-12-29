"""Idempotently add/update BFS Checklist MFD procedure groups in existing .xls workbooks.

Appends new groups strictly at the END of GROUPS and sheet list, so every pre-existing
runtime group index stays unchanged (save/load group INDEX compatibility). Running twice
produces the same group layout. Requires xlrd==2.0.1, xlutils and xlwt.
"""
from pathlib import Path
import sys

try:
    import xlrd
    from xlutils.copy import copy
except ImportError as exc:
    sys.exit(f'Install xlrd==2.0.1, xlutils and xlwt first (or set PYTHONPATH): {exc}')

from bfs_checklist_procedures import build_bfs_procedures

ROOT = Path(__file__).resolve().parent.parent


def main():
    procs = build_bfs_procedures()
    folder = ROOT / 'Doc/SSV/Checklists'
    for path in sorted(folder.glob('*.xls')):
        original = xlrd.open_workbook(str(path), formatting_info=True)
        group = original.sheet_by_name('GROUPS')
        before_names = [str(group.cell_value(i, 0)) for i in range(1, group.nrows) if str(group.cell_value(i, 0)).strip()]
        book = copy(original)
        group_table = book.get_sheet(original.sheet_names().index('GROUPS'))
        headers = list(original.sheet_by_index(1).row_values(0))[:15]
        sheet_names = list(original.sheet_names())
        group_names = {str(group.cell_value(i, 0)): i for i in range(1, group.nrows)}
        added_sheets = 0
        for name, items in procs.items():
            grp_vals = [name, 0, 0, '', 'BFS', 0, 1, 0, '', 0, '']
            if name in group_names:
                gi = group_names[name]
            else:
                gi = group.nrows + added_sheets
                added_sheets += 1
            for col, val in enumerate(grp_vals):
                group_table.write(gi, col, val)
            if name in sheet_names:
                page = book.get_sheet(sheet_names.index(name))
                target_len = max(original.sheet_by_name(name).nrows, len(items) + 1)
                for r in range(1, target_len):
                    vals = items[r - 1] if r <= len(items) else [''] * 15
                    for c, v in enumerate(vals):
                        page.write(r, c, v)
            else:
                page = book.add_sheet(name)
                for c, v in enumerate(headers):
                    page.write(0, c, v)
                for r, vals in enumerate(items, 1):
                    for c, v in enumerate(vals):
                        page.write(r, c, v)
                sheet_names.append(name)
            group_names[name] = gi
        book.save(str(path))
        # verify pre-existing GROUPS prefix identical on reload
        check = xlrd.open_workbook(str(path))
        g2 = check.sheet_by_name('GROUPS')
        after_prefix = [str(g2.cell_value(i, 0)) for i in range(1, 1 + len(before_names))]
        assert after_prefix == before_names, f'{path.name}: pre-existing GROUPS order changed!'
        for name in procs:
            assert check.sheet_by_name(name).nrows >= 2
        print(f'{path.name}: groups {len(before_names)} -> {g2.nrows - 1}, added sheets {added_sheets}, legacy indices preserved')


if __name__ == '__main__':
    main()
