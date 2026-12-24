"""Checks the style of the C++ sources of SSV that were added or changed since the last commit (and of the new files): the same layout in all of them.

 1. line endings: all lines of a file end with CRLF (the working copy of the repository on Windows); no lone CR, no mixed endings.
 2. no byte order mark.
 3. the lines that were added: no space or tab at the end, indentation with tabs (a line of the code does not start with spaces; the continuation of a block comment " * " and
    the alignment after text are not indentation).
 4. a new file ends with a line break.
 The encoding is checked by check-encoding.py, the description of every file by gen-code-reference.py.

Usage: python tools/check-style.py            (exit code 1 if there are errors)
       python tools/check-style.py --all      all the files, not only the changed lines (a long list of what the upstream has, to read, not to fix)
"""
import os
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
SRC = os.path.join(ROOT, 'Orbitersdk', 'Space Shuttle Vessel')
EXTS = ('.cpp', '.h', '.hpp', '.c')
SKIP = ('/HST/', '/Release/', '/Debug/', '/x64/', '/bin/', '/obj/', '/cJSON/')
HUNK = re.compile(r'^@@ -\d+(?:,\d+)? \+(\d+)(?:,(\d+))? @@')
MAX_REPORTED = 60

errors = []


def git(*args):
    return subprocess.run(['git', '-C', ROOT] + list(args), capture_output=True, text=True, encoding='utf-8', errors='replace', check=True).stdout


def wanted(rel):
    rel = '/' + rel.replace('\\', '/')
    return rel.lower().endswith(EXTS) and ('/Orbitersdk/Space Shuttle Vessel/' in rel) and not any(s in rel for s in SKIP)


def changed_lines():
    """{file: set of line numbers that were added or changed}, None for the whole file (a new file)."""
    result = {}
    for rel in git('ls-files', '--others', '--exclude-standard').splitlines():
        if wanted(rel):
            result[rel] = None
    current = None
    for line in git('diff', '-U0', '--no-renames', '--no-textconv', 'HEAD').splitlines():
        if line.startswith('+++ b/'):
            current = line[6:].rstrip('	')
            if wanted(current):
                result.setdefault(current, set())
            else:
                current = None
        elif current is not None and result.get(current) is not None:
            m = HUNK.match(line)
            if m:
                first = int(m.group(1))
                count = int(m.group(2)) if m.group(2) is not None else 1
                result[current].update(range(first, first + count))
    return result


def all_files():
    result = {}
    for dp, dn, fn in os.walk(SRC):
        for f in fn:
            rel = os.path.relpath(os.path.join(dp, f), ROOT).replace('\\', '/')
            if wanted(rel):
                result[rel] = None
    return result


def block_comment_open_at_end(line, in_block):
    """True if a block comment is open at the end of the line: the markers in a // comment or in a string literal do not count."""
    i = 0
    in_string = False
    while i < len(line):
        two = line[i:i + 2]
        c = line[i]
        if in_block:
            if two == '*/':
                in_block = False
                i += 2
                continue
        elif in_string:
            if c == '\\':
                i += 2
                continue
            if c == '"':
                in_string = False
        else:
            if two == '//':
                break
            if two == '/*':
                in_block = True
                i += 2
                continue
            if c == '"':
                in_string = True
        i += 1
    return in_block


def check_file(rel, lines_of_interest):
    data = open(os.path.join(ROOT, rel), 'rb').read()
    if not data:
        return
    if data.startswith(b'\xef\xbb\xbf'):
        errors.append('%s: byte order mark' % rel)
    crlf = data.count(b'\r\n')
    lone_cr = len(re.findall(rb'\r(?!\n)', data))
    lone_lf = data.count(b'\n') - crlf
    if lone_cr:
        errors.append('%s: %d lone CR (a doubled CR before the line break)' % (rel, lone_cr))
    if lone_lf and crlf:
        errors.append('%s: mixed line endings (%d CRLF, %d LF)' % (rel, crlf, lone_lf))
    elif lone_lf and not crlf:
        errors.append('%s: line endings are LF, CRLF expected' % rel)
    if lines_of_interest is None and '--all' not in sys.argv and not data.endswith(b'\n'):
        errors.append('%s: a new file has to end with a line break' % rel)
    text = data.decode('latin-1').replace('\r\n', '\n').replace('\r', '\n')
    in_block = False
    for n, line in enumerate(text.split('\n'), 1):
        starts_in_block = in_block
        in_block = block_comment_open_at_end( line, in_block )
        if lines_of_interest is not None and n not in lines_of_interest:
            continue
        if line != line.rstrip(' \t'):
            errors.append('%s:%d: trailing whitespace' % (rel, n))
        m = re.match(r'^( +)(\S)', line)
        if m and not starts_in_block and not (m.group(2) == '*' and len(m.group(1)) == 1):
            errors.append('%s:%d: indentation with spaces' % (rel, n))


def main():
    files = all_files() if '--all' in sys.argv else changed_lines()
    for rel in sorted(files):
        if os.path.exists(os.path.join(ROOT, rel)):
            check_file(rel, files[rel])
    for e in errors[:MAX_REPORTED]:
        print(e)
    if len(errors) > MAX_REPORTED:
        print('... and %d more' % (len(errors) - MAX_REPORTED))
    print('checked %d files, %d problem(s)' % (len(files), len(errors)))
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
