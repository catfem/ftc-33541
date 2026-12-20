"""Pick among the gain search's best (tune_best.json): score on the 5 tuning robots, on 6 robots
the search never saw (drivesim2d.ROBUST), and with every gain x1.5 (a robot that reacts 50 %
harder than modelled - margin against wobble). Usage: python drivecheck.py"""
import json
import sys
from multiprocessing import Pool

import drivesim2d as d

GAINS = ('H_KP', 'H_KD', 'H_KS', 'H_KB', 'P_KP', 'P_KD', 'P_KS', 'T_KP', 'T_KD', 'T_KS')


def make(r, kmul=1.0):
    g = d.variant(**d.FIXED)
    g.update({k: v for k, v in r.items() if k != 'score'})
    for k in GAINS:
        g[k] *= kmul
    return g


def ev(args):
    best, i, kmul, which = args
    g = make(best[i], kmul) if i >= 0 else dict(d.BASE)
    return i, kmul, which, d.score(g, d.ROBOTS if which == 'train' else d.ROBUST)


if __name__ == '__main__':
    best = json.load(open(sys.argv[1] if len(sys.argv) > 1 else 'tune_best.json'))
    idx = list(range(len(best))) + [-1]
    jobs = [(best, i, k, w) for i in idx for k in (1.0, 1.5) for w in ('train', 'robust')]
    tab = {(i, k, w): sc for i, k, w, sc in Pool().map(ev, jobs)}
    print(' cand   train  robust | gains x1.5: train  robust | total')
    for i in idx:
        tot = sum(tab[(i, k, w)] for k in (1.0, 1.5) for w in ('train', 'robust'))
        print('%5s  %6.1f  %6.1f |             %6.1f  %6.1f | %6.1f' % (
            'now' if i < 0 else '#%d' % i, tab[(i, 1.0, 'train')], tab[(i, 1.0, 'robust')],
            tab[(i, 1.5, 'train')], tab[(i, 1.5, 'robust')], tot))
