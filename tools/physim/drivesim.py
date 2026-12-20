"""FTC 33541 drive + battery + shooter simulation (forward axis).

What it answers:
  1. A full-speed drive reversal (stick full forward -> full back): how low does the battery go,
     how long does the robot take to stop and to reach full speed the other way, and how far
     off is the flywheel while it holds its aim?
  2. Does capping the drive motors' current while they brake ("reversal cap") make the robot
     stop or reverse slower? (it must not: team rule "do not make any movement slower")
  3. Position hold ("counter hit"): the robot stands still, another robot pushes it, how far
     does it go and how fast does it come back?

Physics (all SI):
  - 4 x goBILDA 5203 435 rpm (13.7:1), 104 mm mecanum. Datasheet at 12 V: free 435 rpm,
    stall 18.7 kg*cm = 1.834 N*m, stall 9.2 A, free 0.25 A -> R_m = 1.304 ohm.
  - Mecanum along its rolling direction can push only mu * N / sqrt(2) before it slips (the
    rollers carry the force at 45 deg). Slip -> friction force = mu * 0.85 (kinetic).
  - Battery: V = VOC - R_b * I_battery, R_b = 0.166 ohm fitted on the 19 Dec logs (shooter
    current vs volts, 2481 samples: 12.58 V at 0-1 A ... 11.09 V at 8-9 A).
    A PWM motor at duty u draws u * I_motor from the battery (sign-magnitude, brake off-phase):
    plugging (u = -1 against a forward-spinning motor) draws (V + E) / R_m; braking at a small
    negative duty draws almost nothing from the battery.
  - Shooter: dw/dt = A u V/12 - B w/1000 - C (rpm/s), A B C from the 18:22 Shooter Test,
    held at its aim by the robot's hold law (holdPower + kP * error) * 12 / V_used.
  - Control loop 8 ms; the hub measures volts every VOLT_PERIOD (0.25 s now).

Usage: python drivesim.py            (all scenarios, default robot 14 kg, mu 1.0)
       python drivesim.py 18 1.2     (mass kg, mu)
"""
import math
import sys

G = 9.81
# ---- drive motor (output shaft)
FREE_W = 435 * 2 * math.pi / 60          # rad/s at 12 V
STALL_T = 18.7 * 0.0980665               # N*m
STALL_A, FREE_A = 9.2, 0.25
R_M = 12.0 / STALL_A
KT = STALL_T / STALL_A                    # N*m/A (includes gearbox losses at stall)
KE = (12.0 - FREE_A * R_M) / FREE_W       # V*s/rad
WHEEL_R = 0.052
J_W = 5.5e-4                              # wheel + reflected motor inertia, kg*m^2
# ---- shooter (goBILDA 6000 rpm, 1:1) + flywheel model from the 18:22 Shooter Test
A_S, B_S, C_S = 13272.8, 2781.9, 104.6
R_S = 12.0 / 9.2
KE_S = (12.0 - 0.25 * R_S) / (6000 * 2 * math.pi / 60)
KP_S = 8.667e-4                           # hold law gain (power per rpm)
# ---- battery
VOC, R_B = 12.6, 0.166
I_BASE = 0.6                              # hubs, servos, Limelight ...

DT = 0.0005
LOOP = 0.008


def hold_power(aim):
    return (B_S * aim / 1000.0 + C_S) / A_S


def simulate(mass, mu, cap, volt_mode, volt_period=0.25, t_rev=1.0, t_end=2.2,
             push=None, hold=False, aim=4330.0):
    """volt_mode: 'stale' (one read per volt_period), 'fresh' (read every loop), 'pred'
    (read every volt_period, plus the change of the known motor currents since that read)."""
    n_w = mass * G / 4
    f_max = mu * n_w / math.sqrt(2)       # per wheel, along the rolling direction
    v = 0.0
    w = [0.0] * 4
    x = 0.0
    rpm = aim
    V = VOC
    v_used = VOC
    last_read = -1e9
    v_read = VOC
    i_known_at_read = 0.0
    u = [0.0] * 4
    u_s = 0.0
    t = 0.0
    next_loop = 0.0
    out = dict(vmin=VOC, rpm_lo=aim, rpm_hi=aim, t_stop=None, t_full_back=None, x_stop=None,
               v_max=0.0, x_max=0.0, t_back=None, i_peak=0.0, vmin_rev=VOC)
    hold_x = 0.0
    while t < t_end:
        # ---------------------------------------------------------- control loop (every 8 ms)
        if t >= next_loop:
            next_loop += LOOP
            # volts the robot uses this loop
            i_known = known_current(u, w, V, rpm, u_s, cap)
            if volt_mode == 'fresh' or t - last_read >= volt_period:
                v_read, last_read, i_known_at_read = V, t, i_known
            v_used = v_read
            if volt_mode == 'pred':
                v_used = v_read - R_B * (i_known - i_known_at_read)
            # drive command
            if hold:
                err = hold_x - x
                cmd = max(-HOLD_MAX, min(HOLD_MAX, HOLD_KP * err - HOLD_KD * v))
                if abs(err) < HOLD_DEADBAND and abs(v) < 0.05:
                    cmd = 0.0
            else:
                cmd = 1.0 if t < t_rev else -1.0
            e = [w_i / FREE_W for w_i in w]           # ground-speed estimate == wheel (no slip in est.)
            e_ground = v / WHEEL_R / FREE_W
            for k in range(4):
                uk = cmd
                if cap:
                    uk = reversal_cap(uk, e_ground, v_used)
                u[k] = uk
            # shooter hold law with the volts the robot believes
            u_s = max(0.0, min(1.0, (hold_power(aim) + KP_S * (aim - rpm)) * 12.0 / max(7, v_used)))
        # ---------------------------------------------------------- physics (0.5 ms)
        # solve battery volts (fixed point)
        for _ in range(4):
            i_b = I_BASE
            for k in range(4):
                i_m = (u[k] * V - KE * w[k]) / R_M
                i_b += u[k] * i_m
            w_s = rpm * 2 * math.pi / 60
            i_ms = (u_s * V - KE_S * w_s) / R_S
            i_b += u_s * i_ms
            V = VOC - R_B * i_b
        out['i_peak'] = max(out['i_peak'], i_b)
        f_tot = 0.0
        for k in range(4):
            i_m = (u[k] * V - KE * w[k]) / R_M
            tq = KT * i_m - 0.02 * w[k] / FREE_W * STALL_T   # small gearbox drag
            slip = w[k] * WHEEL_R - v
            f = f_max * math.tanh(slip / 0.03)
            if abs(slip) > 0.05:
                f *= 0.85                                     # kinetic
            w[k] += (tq - f * WHEEL_R) / J_W * DT
            f_tot += f
        if push and push[0] <= t < push[1]:
            f_tot += push[2]
        v += f_tot / mass * DT
        x += v * DT
        rpm += (A_S * u_s * V / 12 - B_S * rpm / 1000 - C_S) * DT
        t += DT
        # ---------------------------------------------------------- metrics
        out['vmin'] = min(out['vmin'], V)
        if t >= t_rev and not hold:
            out['vmin_rev'] = min(out['vmin_rev'], V)
            out['rpm_lo'] = min(out['rpm_lo'], rpm)
            out['rpm_hi'] = max(out['rpm_hi'], rpm)
            if 'x_at_rev' not in out:
                out['x_at_rev'] = x
            if out['t_stop'] is None and v <= 0:
                out['t_stop'] = t - t_rev
                out['x_stop'] = x - out['x_at_rev']
            if out['t_full_back'] is None and v <= -0.9 * out['v_max']:
                out['t_full_back'] = t - t_rev
        else:
            out['v_max'] = max(out['v_max'], v)
        if hold:
            out['x_max'] = max(out['x_max'], abs(x - hold_x))
            if push and t > push[1] and abs(x - hold_x) >= 0.01:
                out['t_back'] = t - push[1]          # last time it was 1 cm or more away
            out['x_end'] = x - hold_x
            out['rpm_lo'] = min(out['rpm_lo'], rpm)
            out['rpm_hi'] = max(out['rpm_hi'], rpm)
    out['x_rev'] = x
    return out


# --------------------------------------------------------------------------- robot's rules
CAP_VOLTS = 12.0          # = 9.2 A (1 x 12 V stall current) * R_m
HOLD_KP, HOLD_KD, HOLD_DEADBAND = 12.0, 1.6, 0.004   # power per m, power per m/s, m
HOLD_MAX = 1.0           # max drive power the position hold may use


def reversal_cap(u, e, volts):
    """Only when the command brakes the wheel: keep the motor current <= CAP_VOLTS / R_m.
    e = wheel speed / free speed at 12 V (from the ground speed). Never limits speeding up."""
    volts = max(6.0, volts)
    emf = 12.0 * e                       # back-EMF volts
    if e > 0 and u < 0 or (e > 0 and u * volts < emf - CAP_VOLTS):
        return max(u, (emf - CAP_VOLTS) / volts)
    if e < 0 and u > 0 or (e < 0 and u * volts > emf + CAP_VOLTS):
        return min(u, (emf + CAP_VOLTS) / volts)
    return u


def known_current(u, w, V, rpm, u_s, cap):
    """Battery current from the motors the robot can see (drive from odometry, shooter)."""
    i = 0.0
    for k in range(4):
        i += u[k] * (u[k] * V - KE * w[k]) / R_M
    w_s = rpm * 2 * math.pi / 60
    i += u_s * (u_s * V - KE_S * w_s) / R_S
    return i


def main():
    mass = float(sys.argv[1]) if len(sys.argv) > 1 else 14.0
    mu = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    print('robot %.0f kg, mu %.2f (mecanum push limit %.0f N, 4 motors at 9.2 A push %.0f N)'
          % (mass, mu, mu * mass * G / math.sqrt(2), 4 * KT * 9.2 / WHEEL_R))
    print('\n1) full forward 1 s, then full back. Shooter holding 4330 rpm.')
    print('%-34s %6s %8s %9s %9s %8s %8s' % ('', 'top m/s', 'min V', 'stop ms', 'stop cm', 'back ms',
                                           'shooter'))
    for name, cap, mode in [('now (volts every 0.25 s)', False, 'stale'),
                            ('volts every loop', False, 'fresh'),
                            ('volts 0.25 s + known currents', False, 'pred'),
                            ('reversal cap, volts 0.25 s', True, 'stale'),
                            ('reversal cap + known currents', True, 'pred'),
                            ('reversal cap + volts every loop', True, 'fresh')]:
        o = simulate(mass, mu, cap, mode)
        print('%-34s %6.2f %8.2f %9.0f %9.1f %8.0f   %+.0f/%+.0f rpm'
              % (name, o['v_max'], o['vmin_rev'], 1000 * o['t_stop'],
                 100 * o['x_stop'],
                 1000 * (o['t_full_back'] or float('nan')), o['rpm_lo'] - 4330, o['rpm_hi'] - 4330))
    print('\n2) position hold: robot still (shooter holding 4330), another robot hits it.')
    global HOLD_MAX
    for label, push in [('bump 100 N x 0.10 s', (0.2, 0.3, 100.0)), ('shove 150 N x 0.30 s', (0.2, 0.5, 150.0))]:
        for hm in (1.0, 0.3):
            HOLD_MAX = hm
            o = simulate(mass, mu, True, 'pred', push=push, hold=True, t_end=3.2)
            print('   %-20s hold power <= %.1f: moved %5.1f cm, back within 1 cm %4.0f ms after it, final %+.1f mm,'
                  ' shooter %+.0f rpm' % (label, hm, 100 * o['x_max'], 1000 * (o['t_back'] or 0),
                                           1000 * o['x_end'], o['rpm_lo'] - 4330))
    HOLD_MAX = 1.0
    global R_B
    print('\n3) same reversal with a healthier battery + wiring (0.08 ohm instead of 0.166):')
    r0 = R_B
    for rb in (0.166, 0.08):
        R_B = rb
        for cap in (False, True):
            o = simulate(mass, mu, cap, 'pred')
            print('   R %.3f ohm, cap %-3s: min V %.2f, stop %3.0f ms, back %4.0f ms, shooter %+.0f rpm'
                  % (rb, 'on' if cap else 'off', o['vmin_rev'], 1000 * o['t_stop'], 1000 * o['t_full_back'],
                     o['rpm_lo'] - 4330))
    R_B = r0


if __name__ == '__main__':
    main()
