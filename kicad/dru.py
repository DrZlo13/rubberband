#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
"""KiCad clearance rules (.kicad_dru + net classes) -> pairwise clearance tables in the board JSON.

One rule parser for everything: the export (`export_board.py`) calls `clearance_tables`, the router and
`tools/clearance.py` only read the tables. Works without pcbnew, so an already exported board can be recomputed
(e.g. after editing classes in the JSON):

    python3 kicad/dru.py board.json            # recompute b['clr'] in place

Semantics (as DRC_ENGINE::EvalRules in KiCad):
- clearance rules are scanned from the end of the file, the first matching one is the answer; the condition is checked
  for (A, B) and (B, A); `(layer ...)` restricts the layer;
- if none matches, the larger of the items' clearances: the local clearance of the pad/footprint,
  otherwise the net class (Default for a pad without a net);
- the result is not less than the board minimum clearance;
- with a via or a drilled pad in the pair, not less than the board's hole clearance from its hole either: the
  copper stands that much less out past the hole (KiCad checks both; a pad with a thin ring or none, or a hole
  off the middle of its pad, holds the other copper further than its clearance);
- a track or via not less than a pad's solder mask opening from the pad, on the layer of that mask (with the
  board's solder mask to copper clearance): copper of another net bared in it bridges to the pad.

The condition language is a subset: `== != < > <= >= && || !`, parentheses, single-quoted strings
(with `*`/`?` wildcards in `==`/`!=`, case-insensitive), numbers with units; properties Type, NetName,
NetClass, Reference, Library_Link, Pad_Number; functions hasNetclass, memberOfFootprint,
existsOnLayer. Anything else in a clearance rule is an error (not silently skipped).

Zones also get `pads`: how each pad of their net connects to them where it is not the zone's way (`zone_pads`).

Tables (`b['clr']`): per layer; layers without a key of their own (no clearance rule has `(layer ...)`, and
no pad a solder mask opening there) share the key "*":
  ww[type A + type B]: net × net, types T (track) and V (via): "TT", "TV", "VV";
  pw[type]: pad (in b['pads'] order) × net, type "T" or "V";
  zw[type]: zone (in b['zones'] order) × net; zp: zone × pad.
A table row is [default value, {net index: value}]; nets are b['clr']['nets'],
index len(nets) means "no net".
"""
import fnmatch
import json
import re
import sys


# ---- S-expressions

def sexpr(text):
    toks = re.findall(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()]+', text)
    pos = 0

    def node():
        nonlocal pos
        t = toks[pos]
        pos += 1
        if t == '(':
            out = []
            while toks[pos] != ')':
                out.append(node())
            pos += 1
            return out
        if t.startswith('"'):
            return bytes(t[1:-1], 'utf-8').decode('unicode_escape') if '\\' in t else t[1:-1]
        return t

    items = []
    while pos < len(toks):
        items.append(node())
    return items


UNITS = {'mm': 1.0, 'mil': 0.0254, 'mils': 0.0254, 'in': 25.4, 'um': 1e-3}


def length(s):
    m = re.fullmatch(r'([-\d.]+)\s*([a-z]*)', s.strip())
    if not m:
        raise ValueError(f'not a length: {s!r}')
    return float(m.group(1)) * UNITS[m.group(2) or 'mm']


def parse_width_rules(text):
    """Track width rules: [(name, condition or None, min, opt or None)]."""
    out = []
    for it in sexpr(text):
        if not isinstance(it, list) or not it or it[0] != 'rule':
            continue
        cond, wmin, wopt = None, None, None
        for sub in it[2:]:
            if isinstance(sub, list) and sub[0] == 'condition':
                cond = sub[1]
            elif isinstance(sub, list) and sub[0] == 'constraint' and sub[1] == 'track_width':
                for q in sub[2:]:
                    if isinstance(q, list) and q[0] == 'min':
                        wmin = length(' '.join(q[1:]))
                    elif isinstance(q, list) and q[0] == 'opt':
                        wopt = length(' '.join(q[1:]))
        if wmin is not None:
            out.append((it[1], cond, wmin, wopt))
    return out


def parse_rules(text):
    """Clearance rules: [(name, layer or None, condition or None, min, index in file)]."""
    out = []
    for it in sexpr(text):
        if not isinstance(it, list) or not it or it[0] != 'rule':
            continue
        name, layer, cond, cmin = it[1], None, None, None
        for sub in it[2:]:
            if not isinstance(sub, list):
                continue
            if sub[0] == 'layer':
                layer = sub[1]
            elif sub[0] == 'condition':
                cond = sub[1]
            elif sub[0] == 'constraint' and sub[1] == 'clearance':
                for q in sub[2:]:
                    if isinstance(q, list) and q[0] == 'min':
                        cmin = length(' '.join(q[1:]))
        if cmin is not None:
            out.append((name, layer, cond, cmin))
    return out


# ---- conditions

TOK = re.compile(r"\s*(?:(?P<str>'[^']*')|(?P<num>\d+(?:\.\d+)?\s*(?:mm|mils?|in|um)?)|"
                 r"(?P<op>==|!=|<=|>=|&&|\|\||[<>!(),])|(?P<id>[AB]\.\w+|\w+))")


def tokenize(s):
    out, pos = [], 0
    while pos < len(s):
        if s[pos:].strip() == '':
            break
        m = TOK.match(s, pos)
        if not m:
            raise ValueError(f'cannot parse condition at {s[pos:]!r}')
        pos = m.end()
        k = m.lastgroup
        v = m.group(k)
        out.append((k, v.strip()))
    return out


class Expr:
    """A parsed condition: a tree of tuples; eval(a, b) takes items A and B (dicts)."""

    def __init__(self, s):
        self.src = s
        self.t = tokenize(s)
        self.i = 0
        self.tree = self.or_()
        if self.i != len(self.t):
            raise ValueError(f'trailing input in condition {s!r}: {self.t[self.i:]}')

    def peek(self):
        return self.t[self.i] if self.i < len(self.t) else (None, None)

    def take(self, v=None):
        tok = self.peek()
        if v is not None and tok[1] != v:
            raise ValueError(f'expected {v!r} in {self.src!r}, got {tok[1]!r}')
        self.i += 1
        return tok

    def or_(self):
        x = self.and_()
        while self.peek()[1] == '||':
            self.take()
            x = ('or', x, self.and_())
        return x

    def and_(self):
        x = self.cmp()
        while self.peek()[1] == '&&':
            self.take()
            x = ('and', x, self.cmp())
        return x

    def cmp(self):
        x = self.unary()
        if self.peek()[1] in ('==', '!=', '<', '>', '<=', '>='):
            op = self.take()[1]
            x = ('cmp', op, x, self.unary())
        return x

    def unary(self):
        k, v = self.peek()
        if v == '!':
            self.take()
            return ('not', self.unary())
        if v == '(':
            self.take()
            x = self.or_()
            self.take(')')
            return x
        if k == 'str':
            self.take()
            return ('lit', v[1:-1])
        if k == 'num':
            self.take()
            return ('lit', length(v))
        if k == 'id':
            self.take()
            if '.' not in v:
                raise ValueError(f'unknown name {v!r} in {self.src!r}')
            who, prop = v.split('.', 1)
            if self.peek()[1] == '(':
                self.take()
                args = []
                while self.peek()[1] != ')':
                    a = self.take()
                    if a[0] != 'str':
                        raise ValueError(f'argument {a[1]!r} in {self.src!r}')
                    args.append(a[1][1:-1])
                    if self.peek()[1] == ',':
                        self.take()
                self.take(')')
                if prop not in FUNCS:
                    raise ValueError(f'function {prop} in condition {self.src!r} is not supported')
                return ('call', who, prop, args)
            if prop not in PROPS:
                raise ValueError(f'property {prop} in condition {self.src!r} is not supported')
            return ('prop', who, prop)
        raise ValueError(f'cannot parse {v!r} in {self.src!r}')

    def eval(self, a, b):
        return truthy(ev(self.tree, {'A': a, 'B': b}))


PROPS = {'Type': 'type', 'NetName': 'net', 'NetClass': 'netclass', 'Reference': 'ref',
         'Library_Link': 'lib', 'Pad_Number': 'num'}


def wild(x, pat):
    return fnmatch.fnmatchcase(str(x).lower(), str(pat).lower())


def _courtyard(it, p):
    raise ValueError('intersectsCourtyard in a clearance rule is not supported (needs geometry)')


FUNCS = {
    'intersectsCourtyard': _courtyard,
    'hasNetclass': lambda it, p: it.get('netclass') is not None
    and any(wild(c, p) for c in it['netclass'].split(',')),
    'memberOfFootprint': lambda it, p: it.get('ref') is not None and wild(it['ref'], p),
    'existsOnLayer': lambda it, p: any(wild(l, p) for l in it.get('layers', [])),
}


def truthy(x):
    return bool(x) if x is not None else False


def ev(n, env):
    k = n[0]
    if k == 'or':
        return truthy(ev(n[1], env)) or truthy(ev(n[2], env))
    if k == 'and':
        return truthy(ev(n[1], env)) and truthy(ev(n[2], env))
    if k == 'not':
        return not truthy(ev(n[1], env))
    if k == 'lit':
        return n[1]
    if k == 'prop':
        it = env[n[1]]
        return None if it is None else it.get(PROPS[n[2]])
    if k == 'call':
        it = env[n[1]]
        return it is not None and FUNCS[n[2]](it, *n[3])
    if k == 'cmp':
        op, x, y = n[1], ev(n[2], env), ev(n[3], env)
        if op in ('==', '!='):
            if x is None or y is None:  # the item lacks the property: equal to nothing
                eq = False
            elif isinstance(x, str) or isinstance(y, str):
                eq = wild(x, y) if isinstance(y, str) else wild(y, x)
            else:
                eq = abs(x - y) < 1e-9
            return eq if op == '==' else not eq
        if x is None or y is None:
            return False
        return {'<': x < y, '>': x > y, '<=': x <= y, '>=': x >= y}[op]
    raise ValueError(n)


# ---- width rules

def width_rules(b, dru_text):
    """Neck-down rules: the condition is about the net (properties, hasNetclass, …) and
    `A.intersectsCourtyard('pattern')`. Inside the courtyards of footprints matching the pattern, the net's track may
    be narrowed to min (opt is the working width). For each net the condition is checked twice: "in courtyard"
    (true) and "outside" (false); a rule that also holds outside the courtyard is not supported yet: error."""
    out = []
    layers = [l['name'] for l in b['layers']]
    for name, cond, wmin, wopt in parse_width_rules(dru_text or ''):
        if cond is None or 'intersectsCourtyard' not in cond:
            continue  # a net's own width: net_rules
        e = Expr(cond)
        pats = []

        def run(inside, n):
            def court(it, p):
                if p not in pats:
                    pats.append(p)
                return inside
            saved = FUNCS['intersectsCourtyard']
            FUNCS['intersectsCourtyard'] = court
            try:
                c = b['nets'][n]['class']
                return e.eval({'type': 'Track', 'net': n, 'netclass': c, 'layers': layers}, None)
            finally:
                FUNCS['intersectsCourtyard'] = saved
        nets = [n for n in sorted(b['nets']) if run(True, n)]
        if any(run(False, n) for n in nets):
            raise ValueError(f'width rule {name!r} also applies outside the courtyard: not supported')
        if len(pats) != 1:
            raise ValueError(f'width rule {name!r}: exactly one intersectsCourtyard required, got {pats}')
        out.append({'name': name, 'courtyard': pats[0], 'min': wmin, 'opt': wopt, 'nets': nets})
    return out


# ---- pairs, widths, layers barred to tracks

def complement(name):
    """KiCad's DRC_ENGINE::MatchDpSuffix: (the coupled net's name, polarity 1 for P / -1 for N, base name) or
    None. The last of + - P N past trailing digits and underscores."""
    k = len(name)
    while k > 0 and (name[k - 1].isdigit() or name[k - 1] == '_'):
        k -= 1
    if k == 0 or name[k - 1] not in '+-PN':
        return None
    other, pol = {'+': ('-', 1), '-': ('+', -1), 'P': ('N', 1), 'N': ('P', -1)}[name[k - 1]]
    return name[:k - 1] + other + name[k:], pol, name[:k - 1]


def parse_net_rules(text):
    """Rules with a pair gap, a track width or barring tracks: [(name, layer, condition, {constraint: (min, opt) or True})]."""
    out = []
    for it in sexpr(text):
        if not isinstance(it, list) or not it or it[0] != 'rule':
            continue
        layer, cond, cons = None, None, {}
        for sub in it[2:]:
            if not isinstance(sub, list):
                continue
            if sub[0] == 'layer':
                layer = sub[1]
            elif sub[0] == 'condition':
                cond = sub[1]
            elif sub[0] == 'constraint' and sub[1] in ('diff_pair_gap', 'track_width'):
                v = {q[0]: length(' '.join(q[1:])) for q in sub[2:] if isinstance(q, list) and q[0] in ('min', 'opt')}
                cons[sub[1]] = (v.get('min'), v.get('opt'))
            elif sub[0] == 'constraint' and sub[1] == 'disallow' and 'track' in sub[2:]:
                cons['disallow_track'] = True
        if cons:
            out.append((it[1], layer, cond, cons))
    return out


def net_rules(b, dru_text):
    """What the rules say of each net as a track (KiCad: the last matching rule of a constraint wins):
    - pairs: nets KiCad pairs by name (`complement`) that a `diff_pair_gap` rule holds, with the gap (opt, else
      min); a pair is a pair only where the board says so;
    - width: a net's track width by a `track_width` rule without `intersectsCourtyard` (opt, else no less than min);
    - no_track: per layer, the nets a `disallow track` rule bars from it (without `(layer ...)`: all layers)."""
    names = set(b['nets'])
    layers = [l['name'] for l in b['layers']]
    FUNCS['inDiffPair'] = lambda it, p: (lambda c: c is not None and c[0] in names and (wild(c[2], p) or c[2].endswith('_') and wild(c[2][:-1], p)))(complement(it['net']))
    FUNCS['isCoupledDiffPair'] = lambda it: (lambda c: c is not None and c[0] in names)(complement(it['net']))
    rules = [(name, layer, Expr(cond) if cond else None, cons) for name, layer, cond, cons in parse_net_rules(dru_text or '')
             if not (cond and 'intersectsCourtyard' in cond)]
    for name, layer, _, _ in rules:
        if layer is not None and layer not in layers:
            raise ValueError(f'rule {name!r}: layer {layer!r} is not a copper layer of the board')

    def item(n, l=None):
        return {'type': 'Track', 'net': n, 'netclass': b['nets'][n]['class'], 'layers': [l] if l else layers}

    def last(kind, n):
        for name, layer, e, cons in reversed(rules):
            if kind in cons and layer is None and (e is None or e.eval(item(n), None)):
                return cons[kind]
        return None
    out = {'pairs': [], 'width': {}, 'no_track': {}}
    for n in sorted(names):
        w = last('track_width', n)
        if w:
            cls = b['classes'][b['nets'][n]['class']]['track_width']
            out['width'][n] = w[1] if w[1] is not None else max(cls, w[0] or 0.0)
        c = complement(n)
        if c and c[1] == 1 and c[0] in names:
            g = last('diff_pair_gap', n)
            if g:
                out['pairs'].append({'p': n, 'n': c[0], 'gap': g[1] if g[1] is not None else g[0]})
    for l in layers:
        barred = [n for n in sorted(names) if any('disallow_track' in cons and layer in (None, l) and (e is None or e.eval(item(n, l), None))
                                                  for _, layer, e, cons in rules)]
        if barred:
            out['no_track'][l] = barred
    del FUNCS['inDiffPair'], FUNCS['isCoupledDiffPair']
    return out


# ---- tables

def ring(p):
    """How far the pad's copper stands out from its hole's centre at the nearest (the least over its flashed
    layers; 0 where the centre is not inside the copper). A pad with no copper is a hole keepout, not a pad."""
    def seg(q, a, c):
        dx, dy = c[0] - a[0], c[1] - a[1]
        t = ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / ((dx * dx + dy * dy) or 1.0)
        t = min(1.0, max(0.0, t))
        return ((q[0] - a[0] - t * dx) ** 2 + (q[1] - a[1] - t * dy) ** 2) ** 0.5

    def inside(q, ring):
        n, k = False, len(ring)
        for i in range(k):
            a, c = ring[i], ring[(i + 1) % k]
            if (a[1] > q[1]) != (c[1] > q[1]) and q[0] < a[0] + (q[1] - a[1]) * (c[0] - a[0]) / (c[1] - a[1]):
                n = not n
        return n

    q, best = p['pos'], None
    for polys in p['shapes'].values():
        for poly in polys:
            r = 0.0
            if inside(q, poly[0]):
                r = min(seg(q, c[i], c[(i + 1) % len(c)]) for c in poly for i in range(len(c)))
            best = r if best is None else min(best, r)
    return best


def clearance_tables(b, dru_text):
    rules = [(name, layer, Expr(cond) if cond else None, cmin) for name, layer, cond, cmin in parse_rules(dru_text or '')]
    layers = [l['name'] for l in b['layers']]
    # a table per layer where the rules differ by layer; otherwise one for the layers with a pad's solder mask
    # opening (the outer ones) and one, "*", for the rest
    if any(r[1] for r in rules):
        lkeys = layers
    else:
        lkeys = [l for l in layers if any(l in p.get('mask', {}) for p in b['pads'])]
        if len(lkeys) < len(layers):
            lkeys.append('*')
    nets = sorted(b['nets'])
    cls = b['classes']
    floor = b['rules'].get('min_clearance', 0.0)
    fp_by_ref = {f['ref']: f for f in b['footprints']}

    def net_item(n, typ):
        c = b['nets'][n]['class'] if n else 'Default'
        return {'type': typ, 'net': n or '', 'netclass': c, 'layers': layers,
                'own': cls[c]['clearance']}

    def pad_item(p):
        fp = fp_by_ref.get(p['ref'], {})
        c = b['nets'][p['net']]['class'] if p['net'] else 'Default'
        local = p.get('local_clearance')
        if local is None:
            local = fp.get('local_clearance')
        return {'type': 'Pad', 'net': p['net'], 'netclass': c, 'ref': p['ref'], 'num': p['num'],
                'lib': fp.get('lib'), 'layers': p['layers'], 'own': cls[c]['clearance'], 'override': local,
                'ring': ring(p) if p.get('drill') else None, 'drill': p.get('drill', 0.0), 'mask': p.get('mask', {})}

    def zone_item(z):
        c = b['nets'][z['net']]['class'] if z['net'] in b['nets'] else 'Default'
        own = z.get('clearance') or cls[c]['clearance']
        return {'type': 'Zone', 'net': z['net'], 'netclass': c, 'layers': z['layers'], 'own': own}

    def layer_ok(rl, l):
        if rl is None or l == '*':
            return True
        if rl == 'outer':
            return l in (layers[0], layers[-1])
        if rl == 'inner':
            return l not in (layers[0], layers[-1])
        return wild(l, rl)

    def pair(a, c, l):
        # a pad's (or its footprint's) local clearance overrides everything but the board minimum, the larger of
        # two (DRC_ENGINE::EvalRules: GetClearanceOverrides; none at 0)
        over = [x['override'] for x in (a, c) if x.get('override')]
        if over:
            return max(max(over), floor)
        for _, rl, cond, cmin in reversed(rules):
            if layer_ok(rl, l) and (cond is None or cond.eval(a, c) or cond.eval(c, a)):
                return max(cmin, floor)
        return max(a['own'], c['own'], floor)

    hc = b['rules'].get('hole_clearance', 0.0) or 0.0

    def hole(x):
        """Clearance from a via's or a drilled pad's copper that keeps the board's hole clearance from its hole."""
        if x['type'] == 'Pad' and x['ring'] is not None:
            return hc + x['drill'] / 2 - x['ring']
        if x['type'] != 'Via':
            return 0.0
        c = cls[x['netclass']]
        return hc + c.get('via_drill', 0.0) / 2 - c.get('via_diameter', 0.0) / 2

    def mask(x, l):
        """A pad's solder mask opening (with the board's mask-to-copper clearance) on layer l: another net's copper
        in it is bared beside the pad (KiCad's solder mask bridge)."""
        return x.get('mask', {}).get(l, 0.0) if x['type'] == 'Pad' else 0.0

    def need(a, c, l):
        return max(pair(a, c, l), hole(a), hole(c), mask(a, l), mask(c, l))

    def row(vals):
        d = max(set(vals), key=vals.count)
        return [round(d, 6), {str(i): round(v, 6) for i, v in enumerate(vals) if abs(v - d) > 1e-9}]

    items = {t: [net_item(n, typ) for n in nets] + [net_item('', typ)] for t, typ in (('T', 'Track'), ('V', 'Via'))}
    pads = [pad_item(p) for p in b['pads']]
    zones = [zone_item(z) for z in b['zones']]
    ww, pw, zw, zp = {}, {}, {}, {}
    for l in lkeys:
        ww[l] = {k: [row([need(x, y, l) for y in items[k[1]]]) for x in items[k[0]]] for k in ('TT', 'TV', 'VV')}
        pw[l] = {t: [row([need(p, y, l) for y in items[t]]) for p in pads] for t in ('T', 'V')}
        zw[l] = {t: [row([need(z, y, l) for y in items[t]]) for z in zones] for t in ('T', 'V')}
        zp[l] = [row([pair(z, p, l) for p in pads]) if pads else [0.0, {}] for z in zones]
    return {'nets': nets, 'layers': lkeys, 'ww': ww, 'pw': pw, 'zw': zw, 'zp': zp,
            'rules': [{'name': r[0], 'layer': r[1], 'condition': r[2].src if r[2] else None, 'min': r[3]} for r in rules]}


ZONE_CONNECTION = {'none': 0, 'thermal_reliefs': 1, 'solid': 2}


def parse_zone_rules(text):
    """Zone connection rules: [(condition or None, constraint, value)] for zone_connection (as KiCad's
    ZONE_CONNECTION), thermal_relief_gap and thermal_spoke_width (mm)."""
    out = []
    for it in sexpr(text):
        if not isinstance(it, list) or not it or it[0] != 'rule':
            continue
        cond, cons = None, []
        for sub in it[2:]:
            if not isinstance(sub, list):
                continue
            if sub[0] == 'condition':
                cond = sub[1]
            elif sub[0] == 'constraint' and sub[1] == 'zone_connection':
                cons.append(('zone_connection', ZONE_CONNECTION[sub[2]]))
            elif sub[0] == 'constraint' and sub[1] in ('thermal_relief_gap', 'thermal_spoke_width'):
                for q in sub[2:]:
                    if isinstance(q, list) and q[0] in ('min', 'opt'):
                        cons.append((sub[1], length(' '.join(q[1:]))))
                        break
        for c in cons:
            if any(isinstance(sub, list) and sub[0] == 'layer' for sub in it[2:]):
                raise ValueError(f'rule {it[1]!r}: {c[0]} with (layer ...) is not supported')
            out.append((cond,) + c)
    return out


def zone_pads(b, dru_text):
    """Per zone, `pads`: {pad index: [connection, thermal gap, spoke width]} for the pads of its net that do not take
    the zone's own, resolved as DRC_ENGINE::EvalRules does: the pad's local setting, else the last matching rule
    with the pad as A or B and the zone as the other, else the same with the pad's footprint, else the footprint's
    local setting (connection only), else the zone's."""
    rules = [(Expr(c) if c else None, k, v) for c, k, v in parse_zone_rules(dru_text or '')]
    layers = [l['name'] for l in b['layers']]
    fps = {f['ref']: f for f in b['footprints']}

    def cls(n):
        return b['nets'][n]['class'] if n in b['nets'] else 'Default'

    def rule(kind, x, z):
        for cond, k, v in reversed(rules):
            if k == kind and (cond is None or cond.eval(x, z) or cond.eval(z, x)):
                return v
        return None

    for z in b['zones']:
        zi = {'type': 'Zone', 'net': z['net'], 'netclass': cls(z['net']), 'layers': z['layers']}
        z['pads'] = {}
        if not z['net']:
            continue
        own = {'zone_connection': z.get('pad_connection', 1), 'thermal_relief_gap': z.get('thermal_gap', 0.0),
               'thermal_spoke_width': z.get('spoke_width', 0.0)}
        local = {'zone_connection': 'zone_connection', 'thermal_relief_gap': 'thermal_gap',
                 'thermal_spoke_width': 'spoke_width'}
        for i, p in enumerate(b['pads']):
            if p['net'] != z['net'] or p.get('graphic'):
                continue
            fp = fps.get(p['ref'], {})
            pi = {'type': 'Pad', 'net': p['net'], 'netclass': cls(p['net']), 'ref': p['ref'], 'num': p['num'],
                  'lib': fp.get('lib'), 'layers': p['layers']}
            fi = {'type': 'Footprint', 'ref': p['ref'], 'lib': fp.get('lib'), 'layers': layers}
            val = []
            for kind in ('zone_connection', 'thermal_relief_gap', 'thermal_spoke_width'):
                v = p.get(local[kind])
                if v is None:
                    v = rule(kind, pi, zi)
                if v is None:
                    v = rule(kind, fi, zi)
                if v is None and kind == 'zone_connection':
                    v = fp.get('zone_connection')
                val.append(own[kind] if v is None else v)
            if val != [own[k] for k in ('zone_connection', 'thermal_relief_gap', 'thermal_spoke_width')]:
                z['pads'][str(i)] = val


def lookup(row, j):
    """Value of a table row for column j."""
    return row[1].get(str(j), row[0])


def main(path):
    b = json.load(open(path))
    b['clr'] = clearance_tables(b, b.get('dru', ''))
    b['width_rules'] = width_rules(b, b.get('dru', ''))
    b['net_rules'] = net_rules(b, b.get('dru', ''))
    zone_pads(b, b.get('dru', ''))
    json.dump(b, open(path, 'w'), ensure_ascii=False)
    print(f"{path}: clearance rules {len(b['clr']['rules'])}, nets {len(b['clr']['nets'])}")


if __name__ == '__main__':
    main(sys.argv[1])
