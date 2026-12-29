"""BFS procedures for Checklist MFD (COM USA007587 Rev. A §2.6; actually modeled SSV BFS capabilities only).

Shared by tools/adapt-checklists.py (canonical upstream regeneration) and
tools/add-bfs-checklists.py (idempotent append/update into existing workbooks).
Only modeled controls/displays and verified limitations are referenced (no ITEM 25 XFER or
unmodeled F6 BFC DISENGAGE pushbutton). All strings ASCII for clean BIFF8 cells.
"""


def row(text, panel='', item='', position='', info='', kind=''):
    return [text, '', '', panel, '', '', '', info, item, position, int(bool(item) and kind not in ('CHECK', 'GATE')), '', '', '', kind]


def manual(text, panel='', info=''):
    return row(text, panel, info=info, kind='CHECK')


def nested(name, info=''):
    step = row(name + ' (PRO / FAIL)', info=info)
    step[11] = name
    return step


def build_bfs_procedures():
    prep = [
        manual('GPC 5 POWER ON on O6; MODE RUN (or STBY) and GPC OUTPUT 5 in BACKUP', 'O6',
               'MODE talkback RUN in both RUN and STBY for BFS; BACKUP required before BFS ENGAGE is accepted.'),
        manual('BFC CRT DISPLAY ON and BFC CRT SELECT to desired pair (nominal 3+1) on C3 to view BFS pre-engage', 'C3',
               'Pre-engage BFC CRT DISPLAY ON puts BFS on the first IDP of SELECT; OFF puts no IDP on BFS before engage.'),
        manual('Confirm BFC lamps on F2 and F4 are OUT while tracking in OPS 1, 3 or 6', 'F2/F4',
               'Tracking requires GPC 5 running, PASS GNC in OPS 1/3/6 and at least 2 healthy FC strings; tracking is not possible in OPS 2 on orbit (BFS normally HALT on orbit).'),
        manual('On BFS display select SYS SUMM (DISP 18/19) or SPEC 51 PRO, SPEC 55 PRO', 'BFS CRT',
               'Keys route to GPC 5 on BFC-assigned IDP. DISP 18 is BFS GNC SYS SUMM 1, DISP 19 BFS GNC SYS SUMM 2.'),
        manual('Optional: SPEC 0 PRO shows BFS MEMORY page with BFS GMT/MET time and BFS TIME UPDATES (39 GMT, 40 MET, 38 UPDATE)', 'BFS CRT',
               'On BFS keyboard press ITEM 39 then + then value in seconds (or 6-digit HHMMSS, e.g. +083000) then EXEC; for MET use ITEM 40 with +value; then press ITEM 38 EXEC (UPDATE) to apply to BFS clock only (DEU keyboard has digits, + and . only, no colon or slash). ITEM 25 memory XFER is not modeled; BFS software is resident in main memory.'),
    ]
    engage = [
        nested('BFS Prep and Tracking Check', 'Open if not already verified; FAIL to continue directly if checks already complete.'),
        manual('Confirm O6 GPC OUTPUT 5 is BACKUP and GPC 5 RUN or STBY', 'O6',
               'Engage interlock requires GPC 5 software resident and running (RUN or STBY), OUTPUT BACKUP and not TERMINATE.'),
        manual('Press RHC BFS ENGAGE pushbutton momentarily (CDR or PLT RHC in VC)', 'RHC',
               'Engages BFS on flight-critical buses; SSV also accepts BFS bundle line 0 command. If PASS GPC 1 failed earlier and BFC lamps were flashing standalone, BFS engages from its held state vector.'),
        manual('Verify engaged indications: BFC F2/F4 lamps steady ON, BFS OUTPUT gray and MODE RUN, PASS OUTPUT and MODE barberpole', 'O6 / F2 / F4',
               'All four PASS CAM diagonals on O1 light without CAM votes from GPC 5. BFS drives both IDPs of BFC SELECT pair (or IDPs 1 and 2 when BFC CRT DISPLAY OFF).'),
        manual('Select desired BFS MM on BFS keyboard if needed: OPS 101 PRO / OPS 301 PRO / OPS 601 PRO', 'BFS CRT',
               'All BFS software is resident in main memory (no MMU overlay access). Supported BFS MMs are OPS 0, 101-106, 301-305, 601-603; OPS 2 is not a BFS OPS.'),
        manual('Entry from orbit freeze-dried BFS: set GPC 5 RUN, OUTPUT 5 BACKUP, enter OPS 301 PRO then engage BFS ENGAGE', 'O6 / BFS CRT',
               'BFS runs entry software directly from main memory after OPS 301 PRO; on BFS keyboard use OPS 301 PRO before engage while on orbit or after disengage.'),
        manual('Monitor BFS base display (ASCENT/ENTRY TRAJ or MNVR), SYS SUMM (DISP 18/19) and SPEC 99 PRO FAULT', 'BFS CRT',
               'After engage BFS runs on its own COMPOOL and own FC bus polls; it no longer copies PASS GPC 1 data. SPEC 51 OVERRIDE and SPEC 55 GPS STATUS are available.'),
        manual('MAJ FUNC SM on a BFS IDP shows SM SYS SUMM 1/2 on ship EPS/APU/HYD data (SYS SUMM toggles 78/79)', 'BFS CRT',
               'Subset limit: dedicated BFS-only THERMAL page layout and BFS SM items are not separately modeled beyond SM SYS SUMM pages.'),
    ]
    disengage = [
        manual('Before disengaging ensure recovered PASS GPCs are in RUN with software loaded and ready to command', 'O6',
               'If GPC power was lost, IPL is required; HALT to RUN with memory retained does not need IPL. Never leave flight-critical buses without a commander.'),
        manual('Move O6 GPC OUTPUT 5 from BACKUP to NORMAL to disengage BFS (or trigger BFS DISENGAGE discrete)', 'O6',
               'SSV disengages BFS via OUTPUT 5 leaving BACKUP: BFS releases FC buses, PASS GPC 1 FC writes resume. A dedicated F6 BFC DISENGAGE physical switch is not on the F6 mesh (documented limitation).'),
        manual('Verify disengaged indications: BFS OUTPUT barberpole, PASS GPC OUTPUT gray when commanding, forced CAM diagonals OFF', 'O6 / O1',
               'BFC lamps should go out once BFS re-tracks PASS in OPS 1/3/6 (BFC lamps flash only if BFS awake and NOT tracking).'),
        manual('Reconfigure C3 BFC CRT DISPLAY / SELECT and MAJ FUNC as desired; set GPC 5 HALT on orbit per COM', 'C3 / O6',
               'On orbit BFS cannot track PASS OPS 2 and is normally moded HALT; this extinguishes BFC lamps and stops BFS processing.'),
    ]
    return {
        'BFS Prep and Tracking Check': prep,
        'BFS Engage OPS Transition': engage,
        'BFS Disengage and PASS Recovery': disengage,
    }
