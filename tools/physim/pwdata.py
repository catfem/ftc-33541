"""Push-wheel bursts: feed start, hit times, exits (double counts removed), battery, reports."""
import csv, sys, json, os
out = []
for fn in sys.argv[1:]:
    rows = list(csv.DictReader(open(fn)))
    B = {}; rep = {}
    for r in rows:
        try: t = float(r['t']); b = int(r['burst'] or 0); h = int(r['hits'] or 0)
        except: continue
        st = r['stage']
        if st.startswith('REPORT_burst'):
            p = st.split('_'); rep[int(p[1][5:])] = p[2].split('/'); continue
        if b == 0: continue
        d = B.setdefault(b, dict(file=os.path.basename(fn), burst=b, feed=None, hits=[], vmin=99, v0=None, rpm0=None, lasth=0))
        if d['feed'] is None and r['feeding'] in ('1', 'true', 'True'):
            d['feed'] = t; d['v0'] = float(r['volts']); d['rpm0'] = float(r['rpm'])
        d['vmin'] = min(d['vmin'], float(r['volts']))
        if h > d['lasth']:
            d['hits'].append((t, float(r['exit']))); d['lasth'] = h
    for b, d in sorted(B.items()):
        ex = []; tt = []
        for t, e in d['hits']:
            if tt and t - tt[-1] < 0.065 and abs(e - ex[-1]) <= 100: continue   # double count
            ex.append(e); tt.append(t)
        rp = rep.get(b)
        if rp and len(rp) == 4 and len(d['hits']) != len(ex):   # report was matched to shifted pollen: drop the shifted part
            pass
        out.append(dict(file=d['file'], burst=b, feed=d['feed'], times=tt, exits=ex, vmin=d['vmin'], v0=d['v0'], rpm0=d['rpm0'], st=rp, dbl=len(d['hits']) - len(ex)))
json.dump(out, open('pw_bursts.json', 'w'), indent=0)
for d in out:
    if d['feed'] is None: continue
    rel = [round(1000 * (t - d['feed'])) for t in d['times']]
    gaps = [rel[0]] + [rel[i] - rel[i - 1] for i in range(1, len(rel))]
    off = [round(d['exits'][0] - e) for e in d['exits']]
    print(f"{d['file'][15:30]} b{d['burst']:<2} V {d['v0']:.2f}/{d['vmin']:.2f} rpm0 {d['rpm0']:.0f} | gaps ms {gaps} | exits {[round(e) for e in d['exits']]} below p1 {off} | {d['st']} dbl {d['dbl']}")
