"""Track hold sharing: equal / yields to the heading hold / heading-first mixing, with TUNED gains."""
from multiprocessing import Pool
import drivesim2d as d

VARS = [('equal (as tuned)', dict()), ('track yields to heading', dict(T_YIELD=True)),
        ('heading first (prio2)', dict(MIX='prio2'))]


def ev(a):
    i, which = a
    g = dict(d.TUNED, **VARS[i][1])
    robots = d.ROBOTS if which == 'train' else d.ROBUST
    sc, parts = d.score(g, robots, detail=True)
    hd = [d.scenarios(g, w) for w in robots]
    return i, which, sc, parts, hd


if __name__ == '__main__':
    res = Pool().map(ev, [(i, w) for i in range(len(VARS)) for w in ('train', 'robust')])
    for i, which, sc, parts, hd in res:
        print('%-26s %-6s score %6.1f  drive part %5.1f still %5.1f | drive hit: heading peak %s | y peak %s | y end %s' % (
            VARS[i][0], which, sc, parts['drive'], parts['still'],
            ' '.join('%.0f' % o['hit_drive_h']['peak'] for o in hd),
            ' '.join('%.0f' % o['hit_drive_y']['peak'] for o in hd),
            ' '.join('%+.0f' % o['hit_drive_y']['final'] for o in hd)))
