"""Draws the README hero from a01-uber-path.json: the car's positions at the end of every physics
substep around the A01 TAS uber (race tick 1022), as the Lean engine logs them (`vtick --uber
--substeps`), top view. Writes hero-light.svg and hero-dark.svg next to this file."""
import json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
pts = json.load(open(os.path.join(HERE, 'a01-uber-path.json')))
CENTRE = (684.791748, 665.584717)   # the donut centre EnterCircularBurnout placed (x, z)
R = 5.265862                         # its target radius

THEMES = {
    'light': dict(bg='#f6f7f8', ink='#141a22', muted='#5d636b', faint='#b8bec5', path='#1f6fd1', out='#e0662f', grid='#e6e8eb'),
    'dark':  dict(bg='#141a22', ink='#eceef0', muted='#a2a8b0', faint='#4a525c', path='#5a9de9', out='#f0824f', grid='#1e252f'),
}
FONT = "system-ui, -apple-system, 'Segoe UI', Helvetica, Arial, sans-serif"
MONO = "ui-monospace, 'SF Mono', Menlo, Consolas, monospace"
S = 30.0                                   # px per metre
def P(x, z): return (545 + (x - 668.5) * S, 30 + (z - 659.0) * S)

def svg(t):
    c = THEMES[t]
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="640" viewBox="0 0 1280 640">',
         f'<style>.h{{paint-order:stroke;stroke:{c["bg"]};stroke-width:7px;stroke-linejoin:round}}</style>',
         f'<rect width="1280" height="640" fill="{c["bg"]}"/>']
    # metre grid on the drawing side
    for gx in range(669, 691):
        x, _ = P(gx, 0); o.append(f'<line x1="{x:.1f}" y1="20" x2="{x:.1f}" y2="620" stroke="{c["grid"]}" stroke-width="1"/>') if x > 560 else None
    for gz in range(659, 680):
        _, y = P(0, gz); o.append(f'<line x1="560" y1="{y:.1f}" x2="1260" y2="{y:.1f}" stroke="{c["grid"]}" stroke-width="1"/>')
    # the donut circle and its centre
    cx, cy = P(*CENTRE)
    o.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{R*S:.1f}" fill="none" stroke="{c["faint"]}" stroke-width="2" stroke-dasharray="6 8"/>')
    o.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="6" fill="{c["ink"]}"/>')
    o.append(f'<text class="h" x="{cx-14:.1f}" y="{cy+6:.1f}" text-anchor="end" font-family="{FONT}" font-size="17" fill="{c["muted"]}">donut centre</text>')
    # path: before the pull, then after
    pull_i = next(i for i, p in enumerate(pts) if p['t'] == 1022 and p['mark'].startswith('pull'))
    before = [P(p['x'], p['z']) for p in pts[:pull_i + 1]]
    after = [P(p['x'], p['z']) for p in pts[pull_i:]]
    poly = lambda q: ' '.join(f'{x:.1f},{y:.1f}' for x, y in q)
    o.append(f'<polyline points="{poly(before)}" fill="none" stroke="{c["path"]}" stroke-width="4" stroke-linejoin="round" stroke-linecap="round"/>')
    o.append(f'<polyline points="{poly(after)}" fill="none" stroke="{c["out"]}" stroke-width="6" stroke-linejoin="round" stroke-linecap="round"/>')
    for x, y in before[::3]:
        o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="2.6" fill="{c["path"]}"/>')
    # radius from the centre to the pull point, and the pull arrow toward the centre
    px, py = after[0]
    o.append(f'<line x1="{cx:.1f}" y1="{cy:.1f}" x2="{px:.1f}" y2="{py:.1f}" stroke="{c["faint"]}" stroke-width="1.5"/>')
    mx, my = (cx + px) / 2, (cy + py) / 2
    o.append(f'<text class="h" x="{mx+10:.1f}" y="{my:.1f}" font-family="{MONO}" font-size="15" fill="{c["muted"]}">5.27 m</text>')
    for i in (pull_i - 2, pull_i - 1):   # tick 1022: the hit, the donut start
        hx, hy = P(pts[i]['x'], pts[i]['z'])
        o.append(f'<circle cx="{hx:.1f}" cy="{hy:.1f}" r="5" fill="{c["bg"]}" stroke="{c["path"]}" stroke-width="2.5"/>')
    o.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="7" fill="{c["out"]}"/>')
    # labels
    sx, sy = before[0]
    o.append(f'<text class="h" x="{sx+12:.1f}" y="{sy+5:.1f}" font-family="{FONT}" font-size="17" fill="{c["muted"]}">{round(pts[0]["v"])} km/h</text>')
    o.append(f'<text class="h" x="{px+14:.1f}" y="{py+34:.1f}" font-family="{FONT}" font-size="17" fill="{c["ink"]}">hit, donut</text>')
    o.append(f'<text class="h" x="{px+14:.1f}" y="{py+55:.1f}" font-family="{FONT}" font-size="17" fill="{c["ink"]}">start, pull</text>')
    ex, ey = after[-1]
    o.append(f'<text class="h" x="{ex:.1f}" y="{ey+34:.1f}" text-anchor="start" font-family="{FONT}" font-size="22" font-weight="700" fill="{c["out"]}">1092 km/h</text>')
    # text column
    o.append(f'<text x="64" y="118" font-family="{FONT}" font-size="58" font-weight="700" fill="{c["ink"]}">ForeverProof</text>')
    o.append(f'<text x="64" y="164" font-family="{FONT}" font-size="22" fill="{c["muted"]}">TrackMania United Forever physics in Lean 4,</text>')
    o.append(f'<text x="64" y="194" font-family="{FONT}" font-size="22" fill="{c["muted"]}">bit for bit, and the uberbug as mathematics.</text>')
    o.append(f'<text x="64" y="282" font-family="{FONT}" font-size="18" font-weight="600" fill="{c["ink"]}">A01 TAS, race tick 1022, substep by substep</text>')
    rows = [('1', 'the hit', '298 → 258'), ('2', 'the donut starts', '258 → 173'), ('3', 'the pull, × e^6.15', '173 → 1092')]
    for i, (n, what, sp) in enumerate(rows):
        y = 322 + i * 34
        col = c['out'] if n == '3' else c['ink']
        o.append(f'<text x="64" y="{y}" font-family="{MONO}" font-size="17" fill="{c["muted"]}">{n}</text>')
        o.append(f'<text x="92" y="{y}" font-family="{FONT}" font-size="18" fill="{col}">{what}</text>')
        o.append(f'<text x="520" y="{y}" text-anchor="end" font-family="{MONO}" font-size="17" fill="{col}">{sp} km/h</text>')
    o.append(f'<text x="64" y="560" font-family="{FONT}" font-size="15" fill="{c["muted"]}">Positions at the end of each physics substep, top view, from the Lean</text>')
    o.append(f'<text x="64" y="582" font-family="{FONT}" font-size="15" fill="{c["muted"]}">engine\'s log; identical to ForeverValidator to the last bit.</text>')
    o.append('</svg>')
    return '\n'.join(o)

for t in THEMES:
    open(os.path.join(HERE, f'hero-{t}.svg'), 'w').write(svg(t))
