#!/usr/bin/env python3
"""
Map vmm.ko coverage dumps (from sys/modules/vmm/vmm_cov.c) to source.

  cov-report.py --elf ELF --arch amd64|arm64 --out DIR DUMP...

ELF is the module with debug info at fixed addresses: vmm.ko.full on arm64,
or, on amd64, vmm.ko.full linked into an executable with ld.lld (see
README).  Each DUMP holds "anchor N", "overflow N" and the recorded
addresses as od -tx8 words.
Coverage is per instrumented basic block (call site of the hook); a source
line counts as covered if any block attributed to it ran.
"""
import argparse
import collections
import json
import os
import re
import subprocess
import sys

ap = argparse.ArgumentParser()
ap.add_argument('--elf', required=True)
ap.add_argument('--arch', required=True, choices=['amd64', 'arm64'])
ap.add_argument('--out', required=True)
ap.add_argument('--srcroot', default=None,
                help='prefix to strip from source paths (up to sys/)')
ap.add_argument('dumps', nargs='+')
args = ap.parse_args()

HOOK = '__sanitizer_cov_trace_pc'
CALL_LEN = 5 if args.arch == 'amd64' else 4
call_re = re.compile(r'^\s*([0-9a-f]+):\s+(?:callq?|bl)\s+0x[0-9a-f]+ <'
                     + HOOK + r'>$')

dis = subprocess.run(['llvm-objdump', '-d', '--no-show-raw-insn', args.elf],
                     capture_output=True, text=True, check=True).stdout
calls = [int(m.group(1), 16) for m in map(call_re.match, dis.splitlines()) if m]
site_of_ret = {c + CALL_LEN: c for c in calls}

hook = None
for line in subprocess.run(['llvm-nm', args.elf], capture_output=True,
                           text=True, check=True).stdout.splitlines():
    f = line.split()
    if len(f) == 3 and f[2] == HOOK:
        hook = int(f[0], 16)
assert hook is not None, 'hook symbol not found'

covered = set()
dumps = []
for path in args.dumps:
    anchor = overflow = None
    pcs = []
    for line in open(path):
        f = line.split()
        if not f:
            continue
        if f[0] == 'anchor':
            anchor = int(f[1])
        elif f[0] == 'overflow':
            overflow = int(f[1])
        else:
            pcs.extend(int(w, 16) for w in f)
    assert anchor is not None and overflow is not None, path
    base = anchor - hook
    rets = {pc - base for pc in pcs}
    hit = rets & site_of_ret.keys()
    dumps.append({'dump': path, 'recorded': len(pcs), 'overflow': overflow,
                  'matched': len(hit), 'unmatched': len(rets - hit)})
    covered |= {site_of_ret[r] for r in hit}

# Symbolize every site; the first frame is the innermost (inlined) source.
proc = subprocess.run(['llvm-symbolizer', '--obj=' + args.elf],
                      input=''.join(f'{hex(c)}\n' for c in calls),
                      capture_output=True, text=True, check=True)
blocks = proc.stdout.strip('\n').split('\n\n')
assert len(blocks) == len(calls), (len(blocks), len(calls))
where = {}
for c, b in zip(calls, blocks):
    lines = b.split('\n')
    func = lines[0]
    loc = lines[1].rsplit(':', 2)[0] if len(lines) > 1 else '??'
    line = int(lines[1].rsplit(':', 2)[1]) if len(lines) > 1 and \
        lines[1].rsplit(':', 2)[1].isdigit() else 0
    i = loc.find('/sys/')
    loc = loc[i + 1:] if i >= 0 else os.path.basename(loc)
    where[c] = (loc, func, line)

files = collections.defaultdict(lambda: {'sites': 0, 'hit': 0,
                                         'lines': set(), 'lines_hit': set(),
                                         'funcs': collections.Counter(),
                                         'funcs_hit': collections.Counter()})
for c in calls:
    loc, func, line = where[c]
    e = files[loc]
    e['sites'] += 1
    e['lines'].add(line)
    e['funcs'][func] += 1
    if c in covered:
        e['hit'] += 1
        e['lines_hit'].add(line)
        e['funcs_hit'][func] += 1

os.makedirs(args.out, exist_ok=True)
summary = {'elf': args.elf, 'arch': args.arch, 'dumps': dumps,
           'sites': len(calls), 'sites_hit': len(covered), 'files': {}}
rows = []
for loc in sorted(files):
    e = files[loc]
    nf = len(e['funcs'])
    nfh = sum(1 for f in e['funcs'] if e['funcs_hit'][f])
    summary['files'][loc] = {
        'sites': e['sites'], 'sites_hit': e['hit'],
        'lines': len(e['lines']), 'lines_hit': len(e['lines_hit']),
        'functions': nf, 'functions_hit': nfh,
        'functions_never_run': sorted(f for f in e['funcs']
                                      if not e['funcs_hit'][f]),
    }
    rows.append((loc, e['hit'], e['sites'], len(e['lines_hit']),
                 len(e['lines']), nfh, nf))
json.dump(summary, open(os.path.join(args.out, 'coverage.json'), 'w'),
          indent=1, sort_keys=True)

def pct(a, b):
    return f'{100 * a / b:5.1f}%' if b else '    -'

with open(os.path.join(args.out, 'coverage.txt'), 'w') as o:
    for d in dumps:
        print(f"dump {d['dump']}: {d['recorded']} recorded, "
              f"{d['matched']} matched, {d['unmatched']} unmatched, "
              f"overflow {d['overflow']}", file=o)
    print(f"total: {len(covered)}/{len(calls)} blocks "
          f"({pct(len(covered), len(calls)).strip()})\n", file=o)
    print(f"{'file':52} {'blocks':>15} {'lines':>15} {'functions':>13}",
          file=o)
    for loc, h, s, lh, ln, fh, fn in rows:
        print(f'{loc:52} {h:5}/{s:<5} {pct(h, s)} {lh:5}/{ln:<5} '
              f'{pct(lh, ln)} {fh:4}/{fn:<4}', file=o)
sys.stdout.write(open(os.path.join(args.out, 'coverage.txt')).read())
