#!/usr/bin/env python3
"""
Map syscov bitmaps (sysctl -b kern.syscov.bitmap) to source.

  syscov-report.py --arch amd64|arm64 --out DIR [--lcov FILE] \\
      [--html FILE [--srcroot DIR]] --dump syscov.out [--dump ...] ELF...

Each ELF is a kernel file with code and debug info from the build
directory, such as kernel.full or vmm.ko.full (the .debug files have no
code).  It is matched to the dump records by name, so kernel.full covers
/boot/kernel/kernel.  Records without an ELF are only counted.  Dumps from
several runs of the same build can be given together.

Coverage is per instrumented basic block (call site of the coverage hook);
a source line counts as covered if any block attributed to it ran.

--html writes one self-contained page with the source of every reported
file, so give it the modules of interest rather than kernel.full.  Sources
are read from the paths in the debug info, or under --srcroot when the tree
has moved.
"""
import argparse
import collections
import html
import json
import os
import re
import struct
import subprocess
import sys
import tempfile

HOOK = '__sanitizer_cov_trace_pc'
SYSCOV_VERSION = 1
HDR = struct.Struct('<IIQQ1024s')
PAGE_SIZE = 4096

ET_REL, ET_EXEC, ET_DYN = 1, 2, 3
PT_LOAD = 1
SHT_SYMTAB, SHT_RELA = 2, 4
SHF_ALLOC, SHF_EXECINSTR = 0x2, 0x4
# Section types that link_elf_obj.c places in a module's memory.
OBJ_LOADED = {1, 8, 14, 15, 0x70000001}
R_X86_64_PC32, R_X86_64_PLT32 = 2, 4


class Section:
    def __init__(self, name, sh):
        self.name = name
        (_, self.type, self.flags, self.addr, self.offset, self.size,
         self.link, self.info, self.addralign, self.entsize) = sh


class Elf:
    def __init__(self, path):
        self.path = path
        with open(path, 'rb') as f:
            d = self.data = f.read()
        if d[:4] != b'\x7fELF' or d[4] != 2 or d[5] != 1:
            sys.exit(f'{path}: not a little-endian ELF64 file')
        (self.type, _, _, _, phoff, shoff, _, _, _, phnum, _, shnum,
         shstrndx) = struct.unpack_from('<HHIQQQIHHHHHH', d, 16)
        shdrs = [struct.unpack_from('<IIQQQQIIQQ', d, shoff + 64 * i)
                 for i in range(shnum)]
        strtab = shdrs[shstrndx][4]
        self.sections = [Section(self.cstr(strtab + sh[0]), sh)
                         for sh in shdrs]
        self.loads = [struct.unpack_from('<IIQQQQQQ', d, phoff + 56 * i)
                      for i in range(phnum)]
        self.loads = [p for p in self.loads if p[0] == PT_LOAD]

    def cstr(self, off):
        return self.data[off:self.data.index(b'\0', off)].decode()

    def symbol_names(self):
        sym = next(s for s in self.sections if s.type == SHT_SYMTAB)
        strs = self.sections[sym.link].offset
        return [self.cstr(strs + struct.unpack_from('<I', self.data, o)[0])
                for o in range(sym.offset, sym.offset + sym.size, 24)]


def obj_layout(elf, start):
    """Section addresses of an amd64 module loaded at start, and the size of
    its code and data.  link_elf_obj.c and stand/common/load_elf_obj.c place
    them the same way."""
    addr = {}
    p = start
    for i, s in enumerate(elf.sections):
        if s.size == 0 or s.type not in OBJ_LOADED or \
                not s.flags & SHF_ALLOC:
            continue
        a = max(s.addralign, 1)
        p = (p + a - 1) // a * a
        addr[i] = p
        p += s.size
    return addr, p - start


def obj_sites(elf):
    """Call sites of the hook in an amd64 module, as (section, offset)."""
    names = elf.symbol_names()
    sites = []
    for r in elf.sections:
        if r.type != SHT_RELA or \
                not elf.sections[r.info].flags & SHF_EXECINSTR:
            continue
        text = elf.sections[r.info]
        for o in range(r.offset, r.offset + r.size, 24):
            off, info, _ = struct.unpack_from('<QQq', elf.data, o)
            if (info & 0xffffffff) not in (R_X86_64_PC32, R_X86_64_PLT32) \
                    or names[info >> 32] != HOOK:
                continue
            if elf.data[text.offset + off - 1] != 0xe8:
                sys.exit(f'{elf.path}: no call at {text.name}+{off - 1:#x}')
            sites.append((r.info, off - 1))
    return sites


class Image:
    """One ELF: its hook call sites, as addresses llvm-symbolizer accepts in
    self.symfile, and where they are when the file is loaded."""

    def __init__(self, path, arch, tmpdir):
        self.elf = Elf(path)
        self.call_len = 5 if arch == 'amd64' else 4
        if self.elf.type == ET_REL:
            self.init_obj(tmpdir)
        else:
            self.symfile = path
            self.sites = disasm_sites(path, self.call_len)

    def init_obj(self, tmpdir):
        # llvm-symbolizer can't use a relocatable object, so link a copy and
        # find each code section in it.
        elf = self.elf
        self.symfile = os.path.join(tmpdir,
                                    os.path.basename(elf.path) + '.elf')
        subprocess.run(['ld.lld', '-e', '0', '--unresolved-symbols=ignore-all',
                        '-o', self.symfile, elf.path], check=True)
        linked = collections.defaultdict(list)
        for s in Elf(self.symfile).sections:
            linked[s.name].append(s)
        self.obj_sites = []
        for i, off in obj_sites(elf):
            s = elf.sections[i]
            out = linked.get(s.name, [])
            if len(out) != 1 or out[0].size != s.size:
                sys.exit(f'{elf.path}: {s.name} moved when relinked')
            self.obj_sites.append((i, off, out[0].addr + off))
        self.sites = [a for _, _, a in self.obj_sites]

    def sites_at(self, start, size):
        """Map each site's runtime return address to its symbolizer address,
        for the file loaded at start with the given size."""
        elf = self.elf
        if elf.type == ET_REL:
            # A module from the loader also keeps its symbols after the code
            # and data, and those differ between the .full and installed
            # files.
            addr, mapped = obj_layout(elf, start)
            ok = size >= mapped
            m = {addr[i] + off + self.call_len: a
                 for i, off, a in self.obj_sites}
        elif elf.type == ET_DYN:
            v = min(p[3] for p in elf.loads) & ~(PAGE_SIZE - 1)
            end = max(p[3] + p[6] for p in elf.loads)
            ok = size == ((end + PAGE_SIZE - 1) & ~(PAGE_SIZE - 1)) - v
            m = {start + a - v + self.call_len: a for a in self.sites}
        else:
            # The kernel runs where it was linked.
            ok = True
            m = {a + self.call_len: a for a in self.sites}
        if not ok:
            sys.exit(f'{elf.path} is not the file loaded with size '
                     f'{size:#x}')
        return m


def disasm_sites(path, call_len):
    call_re = re.compile(r'^\s*([0-9a-f]+):\s+(?:callq?|bl)\s+0x[0-9a-f]+ <'
                         + HOOK + r'(?:@plt)?>$')
    with subprocess.Popen(['llvm-objdump', '-d', '--no-show-raw-insn', path],
                          stdout=subprocess.PIPE, text=True) as p:
        sites = [int(m.group(1), 16) for m in map(call_re.match, p.stdout)
                 if m]
    if p.returncode != 0:
        sys.exit(f'llvm-objdump failed on {path}')
    return sites


def read_dump(path, inst_size):
    """Yield (file path, start, end, set of runtime return addresses)."""
    with open(path, 'rb') as f:
        d = f.read()
    p = 0
    while p < len(d):
        version, _, start, end, name = HDR.unpack_from(d, p)
        if version != SYSCOV_VERSION:
            sys.exit(f'{path}: record at {p:#x} has version {version}')
        p += HDR.size
        nbits = (end - start + inst_size - 1) // inst_size
        nbytes = (nbits + 63) // 64 * 8
        pcs = set()
        for w, (word,) in enumerate(struct.iter_unpack('<Q',
                                                       d[p:p + nbytes])):
            while word:
                b = (word & -word).bit_length() - 1
                pcs.add(start + (w * 64 + b) * inst_size)
                word &= word - 1
        p += nbytes
        yield name.split(b'\0', 1)[0].decode(), start, end, pcs


def elf_key(path):
    base = os.path.basename(path)
    return base[:-len('.full')] if base.endswith('.full') else base


def symbolize(symfile, addrs):
    """(source path, function, line) for each address, innermost frame."""
    proc = subprocess.run(['llvm-symbolizer', '--obj=' + symfile],
                          input=''.join(f'{a:#x}\n' for a in addrs),
                          capture_output=True, text=True, check=True)
    blocks = proc.stdout.strip('\n').split('\n\n')
    assert len(blocks) == len(addrs), (len(blocks), len(addrs))
    where = []
    for b in blocks:
        lines = b.split('\n')
        f = lines[1].rsplit(':', 2) if len(lines) > 1 else ['??', '0', '0']
        src = os.path.normpath(f[0]) if f[0] != '??' else f[0]
        where.append((src, lines[0], int(f[1]) if f[1].isdigit() else 0))
    return where


def short(path):
    i = path.find('/sys/')
    return path[i + 1:] if i >= 0 else os.path.basename(path)


HTML_HEAD = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>%s</title>
<style>
:root {
  --bg: #f5f6f8; --surface: #fff; --sunk: #eceef2; --fg: #161a20;
  --muted: #5c6472; --line: #d9dde4; --accent: #3145c6;
  --hit: #17965a; --hit-bg: rgba(23, 150, 90, .13);
  --part: #c98a06; --part-bg: rgba(212, 150, 10, .16);
  --miss: #cc4237; --miss-bg: rgba(204, 66, 55, .11);
  --mono: ui-monospace, "SFMono-Regular", "JetBrains Mono", Menlo, monospace;
  --sans: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
}
@media (prefers-color-scheme: dark) { :root:not([data-theme="light"]) {
  --bg: #0f1216; --surface: #161a21; --sunk: #1d232b; --fg: #e4e7ec;
  --muted: #98a1ae; --line: #2a313b; --accent: #8f9dff;
  --hit: #3cc983; --hit-bg: rgba(60, 201, 131, .15);
  --part: #e8b23c; --part-bg: rgba(232, 178, 60, .15);
  --miss: #f0685d; --miss-bg: rgba(240, 104, 93, .13); color-scheme: dark; } }
:root[data-theme="dark"] {
  --bg: #0f1216; --surface: #161a21; --sunk: #1d232b; --fg: #e4e7ec;
  --muted: #98a1ae; --line: #2a313b; --accent: #8f9dff;
  --hit: #3cc983; --hit-bg: rgba(60, 201, 131, .15);
  --part: #e8b23c; --part-bg: rgba(232, 178, 60, .15);
  --miss: #f0685d; --miss-bg: rgba(240, 104, 93, .13); color-scheme: dark; }
* { box-sizing: border-box; }
body { margin: 0; background: var(--bg); color: var(--fg);
  font: 15px/1.5 var(--sans); }
main { max-width: 1100px; margin: 0 auto; display: grid; gap: 40px;
  padding-block: 32px 64px;
  padding-left: max(16px, env(safe-area-inset-left, 0px));
  padding-right: max(16px, env(safe-area-inset-right, 0px)); }
section, header { display: grid; gap: 14px; min-width: 0; }
h1 { margin: 0; font-size: clamp(26px, 4vw, 38px); letter-spacing: -.02em; }
h2 { margin: 0; font-size: 20px; }
p { margin: 0; }
a { color: var(--accent); }
code, .mono { font-family: var(--mono); font-size: .9em; }
.muted { color: var(--muted); }
.num { font-variant-numeric: tabular-nums; }
.stats { display: grid; gap: 12px;
  grid-template-columns: repeat(auto-fit, minmax(190px, 1fr)); }
.stat { background: var(--surface); border: 1px solid var(--line);
  border-radius: 10px; padding: 14px 16px; display: grid; gap: 6px; }
.stat b { font-size: 30px; line-height: 1.1; }
.bar { height: 6px; border-radius: 3px; background: var(--sunk);
  overflow: hidden; min-width: 60px; }
.bar i { display: block; height: 100%%; background: var(--hit); }
.box { overflow-x: auto; background: var(--surface);
  border: 1px solid var(--line); border-radius: 10px; }
table.list { width: 100%%; border-collapse: collapse; font-size: 14px;
  min-width: 560px; }
.list th { text-align: left; font-size: 12px; color: var(--muted);
  text-transform: uppercase; letter-spacing: .04em; padding: 0;
  border-bottom: 1px solid var(--line); }
.list th button { all: unset; cursor: pointer; display: block;
  padding: 9px 12px; }
.list th button:focus-visible, a:focus-visible, summary:focus-visible {
  outline: 2px solid var(--accent); outline-offset: 2px; }
.list td { padding: 8px 12px; border-bottom: 1px solid var(--line); }
.list td.r, .list th.r { text-align: right; white-space: nowrap; }
.list tr:last-child td { border-bottom: 0; }
.cov { display: grid; grid-template-columns: 80px auto; gap: 10px;
  align-items: center; white-space: nowrap; }
.path { font-family: var(--mono); font-size: 13px; overflow-wrap: anywhere; }
details { background: var(--surface); border: 1px solid var(--line);
  border-radius: 10px; min-width: 0; }
details + details { margin-top: 8px; }
summary { cursor: pointer; padding: 10px 14px; display: flex;
  flex-wrap: wrap; gap: 4px 14px; align-items: baseline; }
summary .s { color: var(--muted); font-size: 13px; }
.fbody { border-top: 1px solid var(--line); display: grid; gap: 10px;
  padding-top: 10px; }
.fbody > p { padding: 0 14px; font-size: 14px; }
.fn { font-family: var(--mono); font-size: 12px; background: var(--miss-bg);
  border-radius: 4px; padding: 1px 6px; margin: 2px 2px 0 0;
  display: inline-block; }
.code { overflow-x: auto; }
.code table { border-collapse: collapse; font: 12.5px/1.55 var(--mono);
  min-width: 100%%; }
.code td { white-space: pre; padding: 0 12px; vertical-align: top; }
.code td.n, .code td.b { text-align: right; color: var(--muted);
  user-select: none; }
.code td.b { border-right: 3px solid transparent; }
.code tr.h td.b { border-color: var(--hit); }
.code tr.h td.t { background: var(--hit-bg); }
.code tr.p td.b { border-color: var(--part); }
.code tr.p td.t { background: var(--part-bg); }
.code tr.m td.b { border-color: var(--miss); }
.code tr.m td.t { background: var(--miss-bg); }
.key { display: flex; flex-wrap: wrap; gap: 6px 16px; font-size: 13px;
  color: var(--muted); }
.key i { display: inline-block; width: 10px; height: 10px;
  border-radius: 2px; margin-right: 6px; }
</style>
</head>
<body>
<main>
"""

HTML_TAIL = """</main>
<script>
document.querySelectorAll('table.list').forEach(function (t) {
  t.querySelectorAll('th button').forEach(function (b, col) {
    var dir = 1;
    b.addEventListener('click', function () {
      var body = t.tBodies[0], rows = Array.from(body.rows);
      dir = -dir;
      rows.sort(function (x, y) {
        var a = x.cells[col].dataset.v, c = y.cells[col].dataset.v;
        return (isNaN(a) ? a.localeCompare(c) : a - c) * dir;
      });
      rows.forEach(function (r) { body.appendChild(r); });
    });
  });
});
function openHash() {
  var d = location.hash && document.getElementById(location.hash.slice(1));
  if (d && d.tagName === 'DETAILS') { d.open = true; d.scrollIntoView(); }
}
window.addEventListener('hashchange', openHash);
openHash();
</script>
</body>
</html>
"""


def html_report(title, records, files, srcroot):
    """A self-contained page: totals, directories, files and sources."""
    esc = html.escape

    def pct(a, b):
        return f'{100 * a / b:.1f}%' if b else '-'

    def bar(a, b):
        w = 100 * a / b if b else 0
        return f'<div class="bar"><i style="width:{w:.2f}%"></i></div>'

    def cov(a, b):
        return (f'<td data-v="{a / b if b else 0:.6f}"><div class="cov">'
                f'{bar(a, b)}<span class="num">{a:,} / {b:,}</span>'
                f'</div></td>')

    def ratio(a, b):
        return (f'<td class="r num" data-v="{a / b if b else 0:.6f}">'
                f'<span class="muted">{a:,}/{b:,}</span> {pct(a, b)}</td>')

    srcs = sorted((s for s in files if s != '??'), key=short)
    t = collections.Counter()
    for s in srcs:
        e = files[s]
        t['sites'] += e['sites']
        t['hit'] += e['hit']
        t['lines'] += len(e['lines'] - {0})
        t['lhit'] += len(e['lines_hit'] - {0})
        t['funcs'] += len(e['funcs'])
        t['fhit'] += len(e['funcs_hit'])

    out = [HTML_HEAD % esc(title), f'<header><h1>{esc(title)}</h1>']
    for r in records:
        if 'elf' in r:
            out.append(f"<p class=\"muted num\">{esc(r['file'])} in "
                       f"{esc(os.path.basename(r['dump']))}: "
                       f"{r['recorded']:,} blocks recorded, "
                       f"{r['matched']:,} matched, {r['unmatched']:,} "
                       f"unmatched</p>")
    out.append('</header><section><div class="stats">')
    for label, a, b in (('Blocks run', t['hit'], t['sites']),
                        ('Lines run', t['lhit'], t['lines']),
                        ('Functions entered', t['fhit'], t['funcs'])):
        out.append(f'<div class="stat"><span class="muted">{label}</span>'
                   f'<b class="num">{pct(a, b)}</b>{bar(a, b)}'
                   f'<span class="muted num">{a:,} of {b:,}</span></div>')
    out.append('</div></section>')

    dirs = collections.defaultdict(collections.Counter)
    for s in srcs:
        d = dirs[os.path.dirname(short(s)) or '.']
        d['files'] += 1
        d['sites'] += files[s]['sites']
        d['hit'] += files[s]['hit']
    out.append('<section><h2>Directories</h2><div class="box">'
               '<table class="list"><thead><tr>'
               '<th><button type="button">Directory</button></th>'
               '<th class="r"><button type="button">Files</button></th>'
               '<th><button type="button">Blocks run</button></th>'
               '</tr></thead><tbody>')
    for d in sorted(dirs, key=lambda d: -dirs[d]['sites']):
        c = dirs[d]
        out.append(f'<tr><td class="path" data-v="{esc(d)}">{esc(d)}</td>'
                   f'<td class="r num" data-v="{c["files"]}">{c["files"]}'
                   f'</td>{cov(c["hit"], c["sites"])}</tr>')
    out.append('</tbody></table></div></section>')

    out.append('<section><h2>Files</h2><div class="box">'
               '<table class="list"><thead><tr>'
               '<th><button type="button">File</button></th>'
               '<th><button type="button">Blocks run</button></th>'
               '<th class="r"><button type="button">Lines</button></th>'
               '<th class="r"><button type="button">Functions</button></th>'
               '</tr></thead><tbody>')
    for i, s in sorted(enumerate(srcs), key=lambda x: -files[x[1]]['hit']):
        e = files[s]
        out.append(f'<tr><td class="path" data-v="{esc(short(s))}">'
                   f'<a href="#f{i}">{esc(short(s))}</a></td>'
                   f'{cov(e["hit"], e["sites"])}'
                   f'{ratio(len(e["lines_hit"] - {0}), len(e["lines"] - {0}))}'
                   f'{ratio(len(e["funcs_hit"]), len(e["funcs"]))}</tr>')
    out.append('</tbody></table></div></section>')

    out.append('<section><h2>Sources</h2><div class="key">'
               '<span><i style="background:var(--hit)"></i>every block ran'
               '</span><span><i style="background:var(--part)"></i>some '
               'blocks ran</span><span><i style="background:var(--miss)">'
               '</i>no block ran</span><span>column 2: blocks run / blocks '
               'on the line</span></div><div>')
    for i, s in enumerate(srcs):
        e = files[s]
        path = s
        if srcroot and '/sys/' in s:
            path = os.path.join(srcroot, s[s.find('/sys/') + 1:])
        out.append(f'<details id="f{i}"><summary><span class="path">'
                   f'{esc(short(s))}</span><span class="s num">'
                   f'{e["hit"]:,}/{e["sites"]:,} blocks</span></summary>'
                   f'<div class="fbody">')
        never = sorted(e['funcs'] - e['funcs_hit'])
        if never:
            out.append(f'<p>Never ran: ' + ''.join(
                f'<span class="fn">{esc(f)}</span>' for f in never) + '</p>')
        try:
            with open(path, errors='replace') as f:
                text = f.read().splitlines()
        except OSError:
            out.append(f'<p class="muted">No source at {esc(path)}</p>'
                       '</div></details>')
            continue
        out.append('<div class="code"><table>')
        for n, line in enumerate(text, 1):
            sites, hit = e['per_line'].get(n, (0, 0))
            cls = '' if not sites else ' class="h"' if hit == sites else \
                ' class="p"' if hit else ' class="m"'
            b = f'{hit}/{sites}' if sites else ''
            out.append(f'<tr{cls}><td class="n">{n}</td><td class="b">{b}'
                       f'</td><td class="t">{esc(line)}</td></tr>')
        out.append('</table></div></div></details>')
    out.append('</div></section>')
    out.append(HTML_TAIL)
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arch', required=True, choices=['amd64', 'arm64'])
    ap.add_argument('--out', required=True)
    ap.add_argument('--lcov', help='also write an lcov tracefile')
    ap.add_argument('--html', help='also write an HTML report')
    ap.add_argument('--srcroot', help='source tree to read sys/ files from')
    ap.add_argument('--dump', required=True, action='append')
    ap.add_argument('elfs', nargs='+')
    args = ap.parse_args()

    with tempfile.TemporaryDirectory(prefix='syscov.') as tmpdir:
        report(args, tmpdir)


def report(args, tmpdir):
    inst_size = 1 if args.arch == 'amd64' else 4
    images = {}
    for path in args.elfs:
        images[elf_key(path)] = Image(path, args.arch, tmpdir)

    covered = collections.defaultdict(set)
    records = []
    for dump in args.dump:
        for path, start, end, pcs in read_dump(dump, inst_size):
            img = images.get(os.path.basename(path))
            rec = {'dump': dump, 'file': path, 'start': start,
                   'size': end - start, 'recorded': len(pcs)}
            if img is not None:
                m = img.sites_at(start, end - start)
                hit = {m[pc] for pc in pcs if pc in m}
                rec['elf'] = img.elf.path
                rec['matched'] = len(hit)
                rec['unmatched'] = len(pcs) - len(hit)
                covered[img.elf.path] |= hit
            records.append(rec)

    files = collections.defaultdict(
        lambda: {'sites': 0, 'hit': 0, 'lines': set(), 'lines_hit': set(),
                 'funcs': set(), 'funcs_hit': set(),
                 'per_line': collections.defaultdict(lambda: [0, 0])})
    nsites = nhit = 0
    for img in images.values():
        where = symbolize(img.symfile, img.sites)
        for c, (src, func, line) in zip(img.sites, where):
            e = files[src]
            e['sites'] += 1
            e['lines'].add(line)
            e['funcs'].add(func)
            e['per_line'][line][0] += 1
            if c in covered[img.elf.path]:
                e['hit'] += 1
                e['lines_hit'].add(line)
                e['funcs_hit'].add(func)
                e['per_line'][line][1] += 1
        nsites += len(img.sites)
        nhit += len(covered[img.elf.path])

    os.makedirs(args.out, exist_ok=True)
    summary = {'arch': args.arch, 'records': records, 'sites': nsites,
               'sites_hit': nhit, 'files': {}}
    for src in sorted(files):
        e = files[src]
        summary['files'][src] = {
            'sites': e['sites'], 'sites_hit': e['hit'],
            'lines': len(e['lines']), 'lines_hit': len(e['lines_hit']),
            'functions': len(e['funcs']),
            'functions_hit': len(e['funcs_hit']),
            'functions_never_run': sorted(e['funcs'] - e['funcs_hit']),
        }
    with open(os.path.join(args.out, 'coverage.json'), 'w') as o:
        json.dump(summary, o, indent=1, sort_keys=True)

    if args.lcov:
        with open(args.lcov, 'w') as o:
            for src in sorted(files):
                e = files[src]
                lines = sorted(e['lines'] - {0})
                if src == '??' or not lines:
                    continue
                print(f'TN:\nSF:{src}', file=o)
                for n in lines:
                    print(f"DA:{n},{int(n in e['lines_hit'])}", file=o)
                print(f"LF:{len(lines)}\n"
                      f"LH:{len(e['lines_hit'] - {0})}\nend_of_record",
                      file=o)

    if args.html:
        title = ', '.join(sorted(images)) + ' coverage'
        with open(args.html, 'w') as o:
            o.write(html_report(title, records, files, args.srcroot))

    def pct(a, b):
        return f'{100 * a / b:5.1f}%' if b else '    -'

    with open(os.path.join(args.out, 'coverage.txt'), 'w') as o:
        for r in records:
            if 'elf' in r:
                print(f"{r['dump']}: {r['file']}: {r['recorded']} recorded, "
                      f"{r['matched']} matched, {r['unmatched']} unmatched",
                      file=o)
            else:
                print(f"{r['dump']}: {r['file']}: {r['recorded']} recorded, "
                      f"no ELF given", file=o)
        print(f'total: {nhit}/{nsites} blocks '
              f'({pct(nhit, nsites).strip()})\n', file=o)
        print(f"{'file':52} {'blocks':>15} {'lines':>15} {'functions':>13}",
              file=o)
        for src in sorted(files, key=short):
            e = files[src]
            h, s = e['hit'], e['sites']
            lh, ln = len(e['lines_hit']), len(e['lines'])
            fh, fn = len(e['funcs_hit']), len(e['funcs'])
            print(f'{short(src):52} {h:5}/{s:<5} {pct(h, s)} {lh:5}/{ln:<5} '
                  f'{pct(lh, ln)} {fh:4}/{fn:<4}', file=o)
    with open(os.path.join(args.out, 'coverage.txt')) as o:
        sys.stdout.write(o.read())


if __name__ == '__main__':
    main()
