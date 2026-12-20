"""Which speeds: Pinpoint's own (pp), pose change (diff), gyro rate + pose change (mixed); per robot."""
from multiprocessing import Pool
import drivesim2d as d

ALL = d.ROBOTS + d.ROBUST


def ev(a):
    vel, i = a
    return vel, i, d.score(dict(d.TUNED, VEL=vel), [ALL[i]])


if __name__ == '__main__':
    res = {(v, i): sc for v, i, sc in Pool().map(ev, [(v, i) for v in ('pp', 'diff', 'mixed') for i in range(len(ALL))])}
    print('robot  ' + ' '.join('%6s' % ('#%d' % i) for i in range(len(ALL))) + '   total')
    for v in ('pp', 'diff', 'mixed'):
        print('%-6s ' % v + ' '.join('%6.1f' % res[(v, i)] for i in range(len(ALL))) + '  %6.1f' % sum(res[(v, i)] for i in range(len(ALL))))
    print('(#7 and #10 = noisy Pinpoint speeds 0.6 in/s, 0.03 rad/s)')
