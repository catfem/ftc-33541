"""FTC 33541 2-D drive simulation: mecanum on tiles + Pinpoint odometry + the TeleOp's holds.

What it answers:
  1. Wobble: after the right stick is released, after the left stick is released, and while
     standing still, does the heading hold / position hold swing back and forth?
  2. Hits while it stands still (counter hit on): another robot hits ours from the front, the
     back, either side, a corner, off-centre (it also turns it), short hard rams, long shoves,
     and while it shoots. How far is it pushed / turned, how fast is it back on its spot, does it
     go past it and swing? (Driving is the driver's job: no hold then, only the heading hold.)
  3. Which gains are best for all of that on every robot we might have (mass, grip, loop time).

Physics (SI):
  - 4 x goBILDA 5203 435 rpm on 104 mm mecanum (same motor model as drivesim.py): i = (uV - Ke w)/R,
    torque Kt i, wheels stick below ~5 % power (gearbox), BRAKE at zero power (windings shorted).
  - Each mecanum wheel can push only across its rollers (45 deg): slip across the rollers
    -> force mu N tanh(slip / 3 cm/s) (x 0.85 once really sliding); along the rollers it rolls
    freely (small roller drag).
  - Robot: mass m, yaw inertia I (uniform 18 in square by default), wheels at +-107.5 mm,
    +-145 mm (CAD). Battery 12.6 V open circuit, 0.166 ohm.
  - Hit: a force (N) in the field frame for a time, at a point on the robot (so it also turns it).
Robot side (copied from the Java, same names):
  - Localizer: Pinpoint read every ODO_PERIOD_S (20 ms), in between carried on with the last speeds.
    Speeds either from the pose change (0.6 filter, as before) or the Pinpoint's own speeds
    (its gyro's turn rate, its velocity registers; read in the same bulk read).
  - DriveAssist: heading hold, field-centric, position hold ("counter hit"),
    Drivetrain: |f|+|s|+|t| normalisation, reversal cap.
  - Loop time: base +- jitter, with occasional long loops (the 18 Dec logs: median 4.7 ms,
    p99 18 ms before the drive and the Pinpoint were added; ~10 ms assumed now).

Usage: python drivesim2d.py            (baseline vs tuned, all scenarios)
       python drivesim2d.py tune       (search the gains; slow, uses all cores)
       python drivesim2d.py pins       (pin guard: ours pressing on a braced robot vs others pushing / pinning ours)
       python drivesim2d.py aim        (auto aim: turning to the hive from any angle, and keeping on it while driving / hit)
       python drivesim2d.py hold       (counter hit with a broken pod / before driving, where turns end; 22 Dec)
       python drivesim2d.py nose       (full stick at an angle to the nose: turn the nearest end that way while driving?)
       python drivesim2d.py real       (the robot's own loop, 21 Dec log: standing still, does the heading swing?)
"""
import math
import random
import sys

G = 9.81
IN = 0.0254
# ---- drive motor (output shaft), as drivesim.py
FREE_W = 435 * 2 * math.pi / 60
STALL_T = 18.7 * 0.0980665
STALL_A, FREE_A = 9.2, 0.25
R_M = 12.0 / STALL_A
KT = STALL_T / STALL_A
KE = (12.0 - FREE_A * R_M) / FREE_W
WHEEL_R = 0.052
J_W = 5.5e-4
STICK_T = 0.05 * STALL_T          # gearbox static friction: wheels stick below ~5 % power
R_B, I_BASE = 0.166, 0.6
LX, LY = 0.1075, 0.145            # half wheelbase, half track (m)
SQ2 = math.sqrt(2)
# wheel order as Drivetrain: fl, bl, fr, br ; (x, y) robot frame (forward, left), roller sign c
WHEELS = [(LX, LY, 1), (-LX, LY, -1), (LX, -LY, -1), (-LX, -LY, 1)]
FREE_IPS = 435 * 2 * math.pi / 60 * 52 / 25.4
TURN_ARM_IN = 252 / 25.4

DT = 0.0005
AIM_EXIT_RIGHT_IN = 0.0          # the exit is this far right of the tracked point (CAD: on the middle line)


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a


def sgn(x):
    return (x > 0) - (x < 0)


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


# =============================================================================== robot code
BASE = dict(
    # heading hold (RobotConstants)
    H_KP=1.2, H_KD=0.08, H_KS=0.04, H_DB=0.009, H_DELAY=0.25, H_LOCK_W=0.3, H_KB=0.08,
    # ... or the turning speed the gyro reports is controlled (TurnLoop.java; T_KP 0 = off)
    T_KP=0.0, T_PER_RAD=8.5, T_BRAKE=9.0, T_MAX=7.0, T_KI=1.0, T_PUSH=0.15, T_BELOW=0.6,
    # ... and rests (no turn power) once it stands within T_REST deg; again from T_WAKE deg or T_WAKE_W rad/s on (0 = never rests)
    T_REST=0.0, T_WAKE=1.0, T_REST_W=0.05, T_WAKE_W=0.25,
    # position hold
    P_KP=0.30, P_KD=0.04, P_KS=0.06, P_DB=0.15, P_ENGAGE=2.0, P_MAX=1.0, P_MAX_SHOOT=0.3,
    # localizer
    MIX='equal',         # see mix()
    V_NEW=0.6,           # share of the newest read in the counted speeds (1 = no filter)
    VEL='diff',          # 'diff' = pose change + 0.6 filter (old), 'pp' = Pinpoint's own speeds
    LOCK='old',          # 'old' = lock at 0.25 s or |w| < 0.3 ; 'stop' = lock once |w| < H_LOCK_W
    ODO_PERIOD=0.02,
    RUN_S=0.2,           # guard: seconds of pushing one way while turning (not slowing) the other way
    # pin guard (counter hit): G421, a robot may not PIN an opponent more than 3 s
    PIN=False,           # off = as before
    PIN_MIN_IN=0.35,     # only this far or more off its spot (0.75 until 22 Dec: nearer ones were never let go)
    PIN_PUSH=0.15,       # ... and pushing at least this share of its max power
    PIN_STILL_IPS=1.5,   # "not getting back": slower than this towards (or away from) the spot
    PIN_STALL_S=0.6,     # pushing this long without getting back -> check
    PIN_EASE_S=0.25,     # 1) push nothing this long: pushed away PIN_PUSHED_IN -> a robot pushes us: fight
    PIN_PUSHED_IN=0.3,   #    (less than PIN_FREE_IN: a gap behind us is used up here, not taken for "free")
    PIN_BACK_S=0.3,      # 2) back off gently (PIN_BACK_POWER): moved PIN_FREE_IN -> we were pressing on
    PIN_BACK_POWER=0.25, #    something: let go (new spot here); can't move -> pinned against something: fight
    PIN_FREE_IN=0.4,     #    ... and still backing away at PIN_FREE_IPS: free (a robot turned against a
    PIN_FREE_IPS=4.0,    #    wall creeps back slowly into the room its squaring up makes: not free)
    PIN_FREE_TURN=0.15,  #    ... and not turning faster than this (rad/s; squaring up against a wall)
    PIN_REPROBE_S=2.0,   # after "fight": check again only after this long
    # a direction a pod counts nothing in (PodDirections; None = that check is off)
    BLIND=None,          # what the hold does with the error it can't undo: 'old' = 22 Dec 11:48 (it still
                         # took the power from the other axis), 'ignore' = left out, 'giveup' = the spot moves there
    BLIND_S=0.4,         # a hold pushed a way the pod never counted in for this long without a count: stop
    BLIND_PART=0.07,     # "without a count": slower than this share of the wheels' free speed at that power
    BLIND_BOTH=False,    # True: only while the pod stands still (moving the other way = being pushed: no check)
    # full speed sideways (DriveAssist.straighten and DRIVE_YAW_FF; `drivesim2d.py strafe`)
    SNAP=0.0,            # deg: at full stick this close to straight or sideways (of the robot) = exactly that
    START_V=8.0, START_S=0.0,   # a wheel that starts gets this many volts, all of them START_S later (0 = off)
    # nose first (control/NoseFirst.java; `drivesim2d.py nose`): at full stick the nearest end turns the way it drives
    IDLE_TURN=False,     # Drivetrain.mix: the wheels with power left do the turning
    NOSE=False, NOSE_STICK=0.9, NOSE_AFTER=0.45, NOSE_FROM=12.0, NOSE_TO=65.0, NOSE_DONE=3.0, NOSE_W=2.0,
    YAW_FF=0.0,          # turn power against the turn that driving sideways makes, per sideways power
)


class PodAxis:
    """PodDirections.Axis, the blind check of a hold (the driver's drives aren't simulated here)."""
    def __init__(s, seen):
        s.push = 0.0
        s.strikes = [0, 0]       # [forward / left, backward / right]
        s.seen = list(seen)      # it counted that way before
        s.pushedS = s.countedS = 0.0

    def update(s, g, dt, power, speed):
        s.push += (power - s.push) * (1 - math.exp(-dt / 0.2))
        if power * s.push <= 0 or abs(s.push) < 0.3:
            s.pushedS = s.countedS = 0.0
            return
        d = 0 if s.push > 0 else 1
        part = speed * sgn(s.push) / (abs(s.push) * 93)
        if part > 0.2:
            s.countedS += dt
            if s.countedS >= 0.1:
                s.strikes[d], s.seen[d] = 0, True
        elif (abs(part) if g['BLIND_BOTH'] else part) < g['BLIND_PART']:
            s.pushedS += dt
            if not s.seen[d] and s.pushedS >= g['BLIND_S']:
                s.strikes[d] = 2

    def sees(s, power):
        return s.strikes[0 if power >= 0 else 1] < 2


class Robot:
    """The Java side: Localizer + DriveAssist + Drivetrain, per loop."""

    def __init__(s, g, has_pose=True):
        s.g = g
        s.startT, s.uBefore = [None] * 4, [0.0] * 4
        s.has_pose = has_pose
        s.ppTryT = -1.0
        s.ppReadT = -1.0
        s.ppX = s.ppY = s.ppH = 0.0
        s.ppVx = s.ppVy = s.ppW = 0.0
        s.heading = s.ox = s.oy = s.omega = s.vx = s.vy = 0.0
        s.driverZero = 0.0
        s.hLocked = False
        s.hTarget = 0.0
        s.turnIdleT = 0.0
        s.pLocked = False
        s.holdX = s.holdY = 0.0
        s.lastLoop = 0.0
        s.backwards = False
        s.strikes = 0
        s.pauseUntil = -1.0
        s.tripT = None
        s.runS = 0.0
        s.runW0 = 0.0
        s.pinStage = 0           # 0 = holding, 1 = easing off, 2 = backing off
        s.pinStill = 0.0
        s.pinT0 = s.pinD0 = 0.0
        s.pinNext = -1.0
        s.letGo = []             # times the pin guard let go
        s.fights = 0             # checks that ended in "fight on"
        s.podF, s.podL = PodAxis((True, True)), PodAxis((True, True))
        s.lastF = s.lastL = 0.0  # the drive's power in the last loop
        s.push = 0.0             # the speed loop's growing part
        s.resting = False        # ... and whether it rests
        s.pDist = 0.0            # how far the position hold was off in the last loop
        s.nFull = s.nEnd = None  # nose first: full stick since, the end that turns that way (0 front, pi back)
        s.moving = False
        s.nQuiet = False         # ... the driver turned by hand: not before the left stick was let go
        s.aim = None             # auto aim: function t -> (x, y) of the hive cell, odometry frame (in), or None

    # ------------------------------------------------------------------ Localizer.update
    def localize(s, now, pp):
        g = s.g
        if s.ppTryT < 0 or now - s.ppTryT >= g['ODO_PERIOD']:
            s.ppTryT = now
            x, y, h, vxp, vyp, wp = pp(now)
            if s.ppReadT >= 0:
                dt = now - s.ppReadT
                if g['VEL'] == 'diff':
                    if 1e-3 < dt < 0.2:
                        s.ppVx += g['V_NEW'] * ((x - s.ppX) / dt - s.ppVx)
                        s.ppVy += g['V_NEW'] * ((y - s.ppY) / dt - s.ppVy)
                        s.ppW += 0.6 * ((h - s.ppH) / dt - s.ppW)
                elif g['VEL'] == 'mixed':                  # gyro turn rate, speeds from the pose change
                    if 1e-3 < dt < 0.2:
                        s.ppVx += g['V_NEW'] * ((x - s.ppX) / dt - s.ppVx)
                        s.ppVy += g['V_NEW'] * ((y - s.ppY) / dt - s.ppVy)
                    s.ppW = wp
                else:
                    s.ppVx, s.ppVy, s.ppW = vxp, vyp, wp
                if g['BLIND'] and 1e-3 < dt < 0.2:
                    m = (h + s.ppH) / 2
                    c, sn = math.cos(m), math.sin(m)
                    dx, dy = x - s.ppX, y - s.ppY
                    s.podF.update(g, dt, s.lastF, (dx * c + dy * sn) / dt)
                    s.podL.update(g, dt, s.lastL, (-dx * sn + dy * c) / dt)
            s.ppX, s.ppY, s.ppH = x, y, h
            s.ppReadT = now
        age = min(now - s.ppReadT, 0.1)
        s.heading = s.ppH + s.ppW * age
        s.ox = s.ppX + s.ppVx * age
        s.oy = s.ppY + s.ppVy * age
        s.omega = s.ppW
        c, sn = math.cos(s.heading), math.sin(s.heading)
        s.vx = s.ppVx * c + s.ppVy * sn
        s.vy = -s.ppVx * sn + s.ppVy * c

    # ------------------------------------------------------------------ NoseFirst.update
    def nose(s, now, forward, strafe, turning, may):
        """What is left to turn (rad, + = left), None = not turning the nose."""
        g = s.g
        full = math.hypot(forward, strafe) >= g['NOSE_STICK']
        if not full:
            s.nQuiet = False
        elif turning:
            s.nQuiet = True
        if not full or not may or s.nQuiet:
            s.nFull = s.nEnd = None
            return None
        if s.nFull is None:
            s.nFull = now
        off = wrap(math.atan2(-strafe, forward) - (s.heading - s.driverZero))
        if s.nEnd is None:
            end = 0.0 if abs(off) <= math.pi / 2 else math.pi
            left = abs(wrap(off - end))
            if now - s.nFull < g['NOSE_AFTER'] or not math.radians(g['NOSE_FROM']) <= left <= math.radians(g['NOSE_TO']):
                return None
            s.nEnd = end
        left = wrap(off - s.nEnd)
        if abs(left) <= math.radians(g['NOSE_DONE']) or abs(left) > math.radians(g['NOSE_TO'] + 15):
            s.nEnd = None
            return None
        return left

    # ------------------------------------------------------------------ TurnLoop.power
    def turn_loop(s, err, rate, may_push, dt, may_rest=False, most=None):
        g = s.g
        e = abs(err)
        if not may_rest or abs(rate) > g['T_REST_W'] or abs(s.omega) > g['T_WAKE_W'] or e > math.radians(g['T_WAKE']):
            s.resting = False
        elif e <= math.radians(g['T_REST']) and abs(s.omega) < g['T_REST_W']:
            s.resting = True
        if s.resting:
            s.push = 0.0
            return 0.0
        there = e < g['H_DB']
        want = 0.0 if there else sgn(err) * min(most or g['T_MAX'], g['T_PER_RAD'] * e, math.sqrt(2 * g['T_BRAKE'] * e))
        slow = want + rate - s.omega
        p = (want + rate) * TURN_ARM_IN / FREE_IPS + g['T_KP'] * slow + g['H_KS'] * sgn(want)
        if there or not may_push or (s.push * slow < 0 and abs(s.omega) > 0.15):
            s.push = 0.0
        elif abs(p + s.push) < 1 and abs(s.omega) < g['T_BELOW']:
            s.push = clamp(s.push + g['T_KI'] * slow * dt, -g['T_PUSH'], g['T_PUSH'])
        return p + s.push

    # ------------------------------------------------------------------ DriveAssist.drive
    def assist(s, now, forward, strafe, turn, shooting):
        g = s.g
        dt = min(now - s.lastLoop, 0.1)
        s.lastLoop = now
        moving = s.moving = forward != 0 or strafe != 0
        turning = turn != 0
        # ---- heading hold (tc = the hold's turn, a correction; the driver's turn is 'turn')
        tc = 0.0
        active = False
        cell = s.aim(now) if s.aim else None
        rate = 0.0
        if cell and not turning and s.has_pose and not s.backwards:      # auto aim: face the cell
            dx, dy = cell[0] - s.ox, cell[1] - s.oy
            face = math.atan2(dy, dx) - s.heading
            r = math.hypot(dx, dy)
            rate = (-s.vy * math.cos(face) + s.vx * math.sin(face)) / r  # how fast that way turns, rad/s
            s.hLocked = True
            s.hTarget = s.heading + wrap(face + math.asin(min(1.0, AIM_EXIT_RIGHT_IN / r)))
        was = s.nEnd is not None
        nose = s.nose(now, forward, strafe, turning, g['NOSE'] and not cell and not s.backwards and now >= s.pauseUntil)
        if nose is not None:
            s.hLocked = True
            s.hTarget = s.heading + nose
        elif was and not turning and abs(wrap(s.hTarget - s.heading)) > math.radians(g['NOSE_DONE'] + 2):
            s.hLocked = False                                   # let go in mid-turn: stop turning here
            s.turnIdleT = now
        if turning or s.backwards or now < s.pauseUntil:
            s.hLocked = False
            s.push = 0.0
            s.turnIdleT = now
        else:
            if not s.hLocked:
                s.push = 0.0
                if g['LOCK'] == 'old':
                    ok = now - s.turnIdleT >= g['H_DELAY'] or abs(s.omega) < 0.3
                else:                       # 'brake': stop the turn first, lock where it stopped
                    ok = abs(s.omega) < g['H_LOCK_W'] or now - s.turnIdleT >= 1.0
                    if not ok:
                        tc = clamp(g['H_KB'] * s.omega, -1, 1)
                        active = True
                if ok:
                    s.hLocked = True
                    s.hTarget = s.heading
            if s.hLocked:
                err = wrap(s.hTarget - s.heading)
                if abs(err) < g['H_DB']:
                    ccw = -g['H_KD'] * (s.omega - rate)
                else:
                    ccw = g['H_KP'] * err - g['H_KD'] * (s.omega - rate) + g['H_KS'] * sgn(err)
                ccw += rate * TURN_ARM_IN / FREE_IPS * g.get('AIM_FF', 1.0)      # the power that turn rate takes
                if g['T_KP']:                    # control the turning speed the gyro reports instead (TurnLoop.java)
                    on_spot = not (s.pLocked and s.pDist > g['PIN_MIN_IN'])
                    ccw = s.turn_loop(err, rate, on_spot, dt, on_spot and not moving, g['NOSE_W'] if nose is not None else None)
                tc = clamp(-ccw, -1, 1)
                active = True
            if active and not s.has_pose:   # guard (no setup only): pushing one way, gyro turning the other
                cmd = -tc
                if abs(cmd) >= 0.4 and s.omega * sgn(cmd) <= -1.5:
                    if s.runS == 0:
                        s.runW0 = abs(s.omega)
                    s.runW0 = max(s.runW0, abs(s.omega))     # peak turn rate in this push
                    s.runS += dt
                    if abs(s.omega) < 0.8 * s.runW0:
                        s.runS = 0.0                         # slowing down: the hold is working
                    elif s.runS >= g['RUN_S']:
                        s.strikes += 1
                        s.runS = 0.0
                        if s.strikes >= 2:
                            s.backwards = True                 # second time: off for the run
                        else:
                            s.pauseUntil = now + 2.0           # first time: pause 2 s
                        if s.tripT is None:
                            s.tripT = now
                        s.hLocked = False
                        tc = 0.0
                else:
                    s.runS = 0.0
        # ---- field-centric
        f, st = forward, strafe
        if moving:
            th = s.heading - s.driverZero
            c, sn = math.cos(th), math.sin(th)
            f = forward * c - strafe * sn
            st = forward * sn + strafe * c
            if not turning and s.hLocked and nose is None and not (cell and abs(wrap(s.hTarget - s.heading)) > math.radians(2)):
                f, st = straighten(f, st, math.radians(g['SNAP']))
        fc = sc = 0.0
        # ---- position hold
        speed = math.hypot(s.vx, s.vy)
        if moving or turning or not s.has_pose or s.backwards:
            s.pLocked = False
            s.pinStage, s.pinStill = 0, 0.0          # the driver's: a check stops
        elif not s.pLocked and speed < g['P_ENGAGE']:
            s.pLocked = True
            s.holdX, s.holdY = s.ox, s.oy
        if s.pLocked:
            ex, ey = s.holdX - s.ox, s.holdY - s.oy
            h = s.heading
            c, sn = math.cos(h), math.sin(h)
            exr, eyr = ex * c + ey * sn, -ex * sn + ey * c
            if g['BLIND'] in ('ignore', 'giveup'):           # a way the pod can't see: that error is left out
                if exr and not s.podF.sees(exr):
                    if g['BLIND'] == 'giveup':
                        s.holdX, s.holdY = s.holdX - exr * c, s.holdY - exr * sn
                    exr = 0.0
                if eyr and not s.podL.sees(eyr):
                    if g['BLIND'] == 'giveup':
                        s.holdX, s.holdY = s.holdX + eyr * sn, s.holdY - eyr * c
                    eyr = 0.0
            dist = s.pDist = math.hypot(exr, eyr)
            fw = lf = 0.0
            if dist > g['P_DB']:
                fw = g['P_KP'] * exr - g['P_KD'] * s.vx + g['P_KS'] * exr / dist
                lf = g['P_KP'] * eyr - g['P_KD'] * s.vy + g['P_KS'] * eyr / dist
                if g['BLIND'] in ('ignore', 'giveup'):
                    fw, lf = s.seen_only(fw, lf)             # braking that way neither
            mx = g['P_MAX_SHOOT'] if shooting else g['P_MAX']
            mag = math.hypot(fw, lf)
            if mag > mx:
                fw, lf = fw * mx / mag, lf * mx / mag
            if g['BLIND'] == 'old':
                fw, lf = s.seen_only(fw, lf)
            if g['PIN']:
                fw, lf = s.pin_guard(now, dt, exr, eyr, dist, fw, lf, mx)
            else:
                s.pinStage = 0
            if g['BLIND']:
                fw, lf = s.seen_only(fw, lf)                 # the pin guard's backing off too
            f, st = 0.0, 0.0
            fc, sc = fw, -lf
        out = mix(g['MIX'], (f, st, turn), (fc, sc, tc), g.get('P_FLOOR', 0.0))
        s.lastF, s.lastL = out[0], -out[1]
        return out

    def seen_only(s, fw, lf):
        return fw if s.podF.sees(fw) else 0.0, lf if s.podL.sees(lf) else 0.0

    def pin_guard(s, now, dt, exr, eyr, dist, fw, lf, mx):
        """The counter hit pushes hard but doesn't get back: is it pressing on something (a robot
        against a wall: OUR pin -> let go) or is something pushing it (fight on)?"""
        g = s.g
        v_to = (s.vx * exr + s.vy * eyr) / dist if dist > 1e-6 else 0.0     # in/s towards the spot
        if s.pinStage == 0:
            if dist > g['PIN_MIN_IN'] and abs(v_to) < g['PIN_STILL_IPS'] and math.hypot(fw, lf) >= g['PIN_PUSH'] * mx:
                s.pinStill += dt
            else:
                s.pinStill = 0.0
            if s.pinStill >= g['PIN_STALL_S'] and now >= s.pinNext:
                s.pinStage, s.pinT0, s.pinD0 = 1, now, dist
        if s.pinStage == 1:                                  # 1) push nothing: does something push us?
            if dist - s.pinD0 >= g['PIN_PUSHED_IN']:
                s.pinStage, s.pinStill, s.pinNext = 0, 0.0, now + g['PIN_REPROBE_S']
                s.fights += 1
                return fw, lf                                # a robot pushes us: fight on
            if now - s.pinT0 < g['PIN_EASE_S']:
                return 0.0, 0.0
            s.pinStage, s.pinT0, s.pinD0 = 2, now, dist
        if s.pinStage == 2:                                  # 2) back off gently: can we?
            if dist - s.pinD0 >= g['PIN_FREE_IN'] and -v_to >= g['PIN_FREE_IPS'] and abs(s.omega) < g['PIN_FREE_TURN']:
                s.holdX, s.holdY = s.ox, s.oy                # nothing behind: we pressed on something
                s.pinStage, s.pinStill = 0, 0.0
                s.letGo.append(now)
                return 0.0, 0.0
            if now - s.pinT0 >= g['PIN_BACK_S']:
                s.pinStage, s.pinStill, s.pinNext = 0, 0.0, now + g['PIN_REPROBE_S']
                s.fights += 1
                return fw, lf                                # can't back off: pinned against something
            k = g['PIN_BACK_POWER'] / max(dist, 1e-6)
            return -exr * k, -eyr * k
        return fw, lf

    # ------------------------------------------------------------------ Drivetrain
    def wheels(s, f, st, t, volts):
        t -= s.g['YAW_FF'] * st / max(1.0, abs(f) + abs(st) + abs(t))      # Drivetrain: DRIVE_YAW_FF
        u = mix_wheels(f, st, t, s.g['IDLE_TURN'] and s.moving and not s.aim)
        if s.has_pose:
            turn = s.omega * TURN_ARM_IN
            e = [(s.vx - s.vy - turn) / FREE_IPS, (s.vx + s.vy - turn) / FREE_IPS,
                 (s.vx + s.vy + turn) / FREE_IPS, (s.vx - s.vy + turn) / FREE_IPS]
            v = max(6.0, volts)
            for k in range(4):
                emf = 12.0 * e[k]
                if e[k] > 0 and u[k] * v < emf - 12.0:
                    u[k] = min(1, (emf - 12.0) / v)
                elif e[k] < 0 and u[k] * v > emf + 12.0:
                    u[k] = max(-1, (emf + 12.0) / v)
        for k in range(4):                       # start cap (Drivetrain.startCap)
            if abs(u[k]) < 0.3:
                s.startT[k] = None
            elif s.startT[k] is None or u[k] * s.uBefore[k] < 0:
                s.startT[k] = s.lastLoop
            if s.startT[k] is not None and s.lastLoop - s.startT[k] < s.g['START_S']:
                most = (s.g['START_V'] + (13 - s.g['START_V']) * (s.lastLoop - s.startT[k]) / s.g['START_S']) / max(6.0, volts)
                u[k] = clamp(u[k], -most, most)
            s.uBefore[k] = u[k]
        return u


def straighten(f, st, snap):
    """The stick within `snap` (rad) of the robot's own axes: exactly along them (the motors share |f| + |s| + |t| <= 1,
    so a few degrees off take 10-15 % of the speed). In between it is stretched, no jumps. Only near full stick."""
    size = math.hypot(f, st)
    snap *= clamp((abs(f) + abs(st) - 0.7) / 0.3, 0, 1)
    if size == 0 or snap <= 0:
        return f, st
    small = math.atan2(min(abs(f), abs(st)), max(abs(f), abs(st)))
    q = math.pi / 4
    small = max(0.0, small - snap) * q / (q - snap)
    a, b = size * math.cos(small), size * math.sin(small)
    if abs(f) < abs(st):
        a, b = b, a
    return math.copysign(a, f), math.copysign(b, st)


def mix_wheels(f, st, t, idle):
    """Drivetrain.mix: powers of fl, bl, fr, br. idle: the wheels that have power left do the turning (fl and br push along
    one diagonal, bl and fr along the other), so a turn costs a diagonal drive nothing; False = all 4 alike."""
    a, b = f + st, f - st
    if not idle:
        den = max(abs(f) + abs(st) + abs(t), 1.0)
        return [(a + t) / den, (b + t) / den, (b - t) / den, (a - t) / den]
    k = min(1.0, 1 / max(abs(a), abs(b), 1e-9), 2 / max(abs(a) + abs(b) + 2 * abs(t), 1e-9))
    a, b, t = a * k, b * k, t * k
    roomA, roomB = 1 - abs(a), 1 - abs(b)
    tA = tB = abs(t)
    if tA > roomA:
        tA, tB = roomA, 2 * abs(t) - roomA
    elif tB > roomB:
        tA, tB = 2 * abs(t) - roomB, roomB
    tA, tB = math.copysign(tA, t), math.copysign(tB, t)
    return [a + tA, b + tB, b - tB, a - tA]


def mix(mode, drv, cor, floor=0.0):
    """'equal': add, and the drivetrain shares the power out (|f|+|s|+|t| <= 1) - a hold's
    correction and the driver's stick are cut by the same factor. 'prio': the holds' corrections
    are kept, the driver's stick gets the rest (only cut while a correction needs the power)."""
    if mode == 'stand':          # standing (no stick): heading hold first, the position hold gets the
        if drv == (0, 0, 0):     # rest; driving: 'equal' (the driver's stick is never cut for a hold)
            mode = 'prio2'
        else:
            mode = 'equal'
    if mode == 'equal':
        return drv[0] + cor[0], drv[1] + cor[1], drv[2] + cor[2]
    if mode == 'prio2':          # heading hold first, then the position hold, then the stick
        tc = clamp(cor[2], -1, 1)
        room = max(floor, 1.0 - abs(tc))   # the position hold keeps at least `floor`
        tr = abs(cor[0]) + abs(cor[1])
        k = room / tr if tr > room else 1.0
        cor = (cor[0] * k, cor[1] * k, tc)
    def tot(k):
        return sum(abs(c + k * d) for c, d in zip(cor, drv))
    if tot(0.0) >= 1.0:
        sc = 1.0 / tot(0.0)
        return cor[0] * sc, cor[1] * sc, cor[2] * sc
    if tot(1.0) <= 1.0:
        k = 1.0
    else:
        lo, hi = 0.0, 1.0
        for _ in range(14):
            m = 0.5 * (lo + hi)
            if tot(m) <= 1.0:
                lo = m
            else:
                hi = m
        k = lo
    return tuple(c + k * d for c, d in zip(cor, drv))


# =============================================================================== physics
class World:
    def __init__(s, mass=14.0, mu=1.0, inertia_k=1.0, voc=12.6, loop=0.010, jitter=0.3,
                 vel_noise=0.15, w_noise=0.004, seed=1, flip=False, odo_fwd=1.0, odo_side=1.0,
                 pp_lag=0.0, cmd_at=0.5, stick=0.05, read_cost=0.0, drag=3.0, pod_back=1.0, cg=0.0, weak_lb=1.0,
                 loose=1.0, drift=0.0):
        s.m = mass
        s.I = inertia_k * mass * (0.457 ** 2 + 0.457 ** 2) / 12
        s.mu = mu
        s.voc = voc
        s.loop = loop
        s.jitter = jitter
        s.vel_noise = vel_noise
        s.w_noise = w_noise
        s.rng = random.Random(seed)
        s.flip = -1.0 if flip else 1.0
        # odo_side / odo_fwd = -1: that pod reads BACKWARDS with its offset flipped too (a wrong
        # setup): turning in place still reads right, a push that way reads the other way
        s.odo_fwd, s.odo_side = odo_fwd, odo_side
        # pp_lag (s): what the Pinpoint returns is this old (its own filtering); cmd_at: the loop's
        # motor command reaches the motors this share of a loop after the read (0.5 = mid-loop;
        # the robot reads the Pinpoint first and writes the motors at the end of a ~21 ms loop)
        s.pp_lag, s.cmd_at = pp_lag, cmd_at
        s.stick_t = stick * STALL_T     # gearbox / roller static friction: wheels stick below ~stick power
        s.loose = loose                 # ... and to break loose they need this many times as much (23 Dec logs: it jerks)
        s.drift = math.radians(drift)   # the gyro's heading creeps this many deg per s
        # read_cost (s): a loop that reads the Pinpoint is this much longer, and `loop` is then a loop
        # WITHOUT a read (21 Dec robot log, flywheel off: ~12 ms loops, ~18 ms with the read)
        s.read_cost = read_cost
        s.drag = drag                   # N per m/s along each wheel's rollers
        # pod_back: the share the forward pod counts when it rolls BACKWARD (0 = the robot of 22 Dec: its
        # wheel didn't roll on the floor that way)
        s.pod_back = pod_back
        # cg (in): the centre of mass this far in front of the middle of the wheels (- = behind it). The wheels there
        # carry more, and driving sideways turns the robot (22 Dec logs: right = clockwise, left = counterclockwise)
        s.cg = cg * IN
        s.push = [1.0, weak_lb, 1.0, 1.0]    # share of the motor's torque that arrives at each wheel (fl, bl, fr, br)
        s.odx = s.ody = 0.0
        s.x = s.y = s.h = 0.0
        s.vX = s.vY = s.w = 0.0
        s.ww = [0.0] * 4
        s.V = voc
        s.hist = []            # (t, x, y, h, vX, vY, w) every 1 ms, for the Pinpoint's speeds

    def odo_true(s):
        return s.odo_fwd == 1 and s.odo_side == 1 and s.pod_back == 1

    def pinpoint(s, t):
        """What one bulk read returns (inches, rad): pose now; speeds = 3 ms average + noise."""
        end = len(s.hist)
        if s.pp_lag > 0 and s.hist:                    # an older reading (its own filtering)
            while end > 1 and s.hist[end - 1][0] > t - s.pp_lag:
                end -= 1
        if s.hist:
            k = max(0, end - 6)
            n = end - k
            vx = sum(r[4] for r in s.hist[k:end]) / n
            vy = sum(r[5] for r in s.hist[k:end]) / n
            w = sum(r[6] for r in s.hist[k:end]) / n
        else:
            vx = vy = w = 0.0
        g = s.rng.gauss
        ox, oy = (s.x, s.y) if s.odo_true() else (s.odx, s.ody)
        hh = s.h
        if s.pp_lag > 0 and s.hist:
            r = s.hist[end - 1]
            ox, oy, hh = r[1], r[2], r[3]
        hh += s.drift * t
        return (ox / IN, oy / IN, s.flip * hh,
                vx / IN + g(0, s.vel_noise), vy / IN + g(0, s.vel_noise), s.flip * w + g(0, s.w_noise))

    def run(s, robot, sticks, t_end, hits=(), shooting=lambda t: False, rec_every=0.005, walls=()):
        """sticks(t) -> (forward, strafe, turn) driver sticks. hits: (t0, t1, FxN, FyN, ox, oy)
        field-frame force at robot-frame point (ox, oy) m [, pusher's top speed m/s]. walls: things
        ours can't go into (see wall()). Returns a trace."""
        walls = [dict(wl) for wl in walls]
        s.press_s = s.press_run = s.press_max = 0.0     # time pressing (> 20 N) on an 'opp' wall
        s.touch_run = s.touch_max = 0.0                 # time touching it (what a PIN count sees)
        n_w = s.m * G / 4
        load = [1 + sgn(w[0]) * s.cg / LX for w in WHEELS]      # share of the weight on each wheel
        u = [0.0] * 4
        pend = None                     # command waiting to reach the motors
        t = 0.0
        next_loop = 0.0
        next_rec = 0.0
        next_hist = 0.0
        trace = []
        cr = s.drag
        while t < t_end:
            if t >= next_loop:
                if pend:                # the last loop wrote its powers before this one began
                    u, pend = pend[1], None
                fw, sf, tn = sticks(t)
                robot.localize(t, s.pinpoint)
                f, st, to = robot.assist(t, fw, sf, tn, shooting(t))
                pend = (t + s.cmd_at * s.loop, robot.wheels(f, st, to, s.V))
                lp = s.loop * (1 + s.jitter * (s.rng.random() - 0.5))
                if s.read_cost > 0 and robot.ppTryT == t:
                    lp += s.read_cost
                if s.rng.random() < 0.02:
                    lp += 0.008 + 0.010 * s.rng.random()      # telemetry / long loops
                next_loop += lp
            if pend and t >= pend[0]:
                u = pend[1]
                pend = None
            c, sn = math.cos(s.h), math.sin(s.h)
            vxr = s.vX * c + s.vY * sn
            vyr = -s.vX * sn + s.vY * c
            # battery
            V = s.V
            for _ in range(3):
                ib = I_BASE
                for k in range(4):
                    ib += u[k] * (u[k] * V - KE * s.ww[k]) / R_M
                V = s.voc - R_B * ib
            s.V = V
            Fx = Fy = tau = 0.0
            for k in range(4):
                px, py, cs = WHEELS[k]
                px -= s.cg
                fmax = s.mu * n_w * load[k]
                vcx = vxr - s.w * py
                vcy = vyr + s.w * px
                wk = s.ww[k]
                slip = (WHEEL_R * wk - vcx + cs * vcy) / SQ2
                fp = fmax * math.tanh(slip / 0.03)
                if abs(slip) > 0.05:
                    fp *= 0.85
                va = (cs * vcx + vcy) / SQ2
                fx = fp / SQ2 - cr * load[k] * va * cs / SQ2
                fy = -cs * fp / SQ2 - cr * load[k] * va / SQ2
                Fx += fx
                Fy += fy
                tau += px * fy - py * fx
                # wheel
                i_m = (u[k] * V - KE * wk) / R_M
                tq = KT * i_m * s.push[k] - WHEEL_R * fp / SQ2
                if abs(wk) < 0.3 and abs(tq) <= s.stick_t * (s.loose if wk == 0 else 1.0):
                    s.ww[k] = 0.0
                else:
                    s.ww[k] = wk + (tq - s.stick_t * (sgn(wk) if wk != 0 else sgn(tq))) / J_W * DT
            # hits (field frame force at a robot point)
            for hh in hits:
                h0, h1, hx, hy, ox, oy = hh[:6]
                if h0 <= t < h1:
                    if len(hh) > 6:     # a robot pushing: its push fades as we go its way near its top speed
                        k = max(0.0, 1.0 - (s.vX * hx + s.vY * hy) / math.hypot(hx, hy) / hh[6])
                        hx, hy = hx * k, hy * k
                    hxr, hyr = hx * c + hy * sn, -hx * sn + hy * c
                    Fx += hxr
                    Fy += hyr
                    tau += ox * hyr - oy * hxr
            FX, FY = Fx * c - Fy * sn, Fx * sn + Fy * c
            pressing = touching = False
            for wl in walls:            # a wall / a robot that doesn't move: stiff contact, pushes only
                if wl['t0'] <= t < wl['t1']:
                    nx, ny = wl['n']
                    e = HALF * (abs(nx * c + ny * sn) + abs(-nx * sn + ny * c))
                    if wl.get('d') is None:                     # appears touching ours
                        wl['d'] = nx * s.x + ny * s.y + e + 0.002
                    pen = nx * s.x + ny * s.y + e - wl['d']
                    if pen > 0:
                        fn = max(0.0, 2e5 * pen + 1700 * (nx * s.vX + ny * s.vY))
                        FX -= fn * nx
                        FY -= fn * ny
                        if wl.get('opp') and fn > 20:
                            pressing = True
                        if wl.get('opp'):
                            touching = True
            if pressing:
                s.press_s += DT
                s.press_run += DT
                s.press_max = max(s.press_max, s.press_run)
            else:
                s.press_run = 0.0
            s.touch_run = s.touch_run + DT if touching else 0.0
            s.touch_max = max(s.touch_max, s.touch_run)
            s.vX += FX / s.m * DT
            s.vY += FY / s.m * DT
            s.w += tau / s.I * DT
            s.x += s.vX * DT
            s.y += s.vY * DT
            ovX, ovY = s.vX, s.vY
            if not s.odo_true():                        # what a wrongly set-up Pinpoint / a bad pod integrates
                ovr = s.odo_fwd * (s.vX * c + s.vY * sn)
                if ovr < 0:
                    ovr *= s.pod_back
                ovs = s.odo_side * (-s.vX * sn + s.vY * c)
                ovX, ovY = ovr * c - ovs * sn, ovr * sn + ovs * c
                s.odx += ovX * DT
                s.ody += ovY * DT
            s.h += s.w * DT
            t += DT
            if t >= next_hist:
                next_hist += 0.001
                s.hist.append((t,) + ((s.x, s.y) if s.odo_true() else (s.odx, s.ody)) + (s.h, ovX, ovY, s.w))
                if len(s.hist) > 50 + int(1000 * s.pp_lag):
                    del s.hist[:25]
            if t >= next_rec:
                next_rec += rec_every
                trace.append((t, s.x / IN, s.y / IN, math.degrees(s.h), s.vX / IN, s.vY / IN,
                              s.w, robot.hLocked, robot.pLocked, s.V))
        return trace


# =============================================================================== scenarios
HALF = 0.2286                     # half of an 18 in robot (m)


def hit(t0, newtons, dur, frm, off=0.0, vmax=None):
    """Another robot hits ours (standing at heading 0) from direction `frm` (deg, robot frame:
    0 = from the front, 90 = from the left, 180 = from behind, -90 = from the right), `off` m
    from the middle of that side (off-centre: it also turns ours; 45 deg = on the corner). The
    force pushes towards -frm in the field frame (the other robot keeps pushing its own way).
    vmax: a robot driving into ours (m/s top speed): like a motor, its push fades to nothing as
    ours goes its way at that speed."""
    a = math.radians(frm)
    ux, uy = math.cos(a), math.sin(a)
    k = HALF / max(abs(ux), abs(uy))
    h = (t0, t0 + dur, -newtons * ux, -newtons * uy, ux * k - uy * off, uy * k + ux * off)
    return h + (vmax,) if vmax else h


def wall(t0, t1, frm, at_in=None, opp=False):
    """Something ours can't push away, from t0 to t1, on its `frm` side (deg, like hit(): 0 = in
    front, 180 = behind, field frame, robot starting at heading 0). at_in: that many inches from
    the robot's side as it stood at the start; None = it appears touching ours at t0 (a robot that
    just pushed ours and now stays, braced against a field element). opp = a robot (pin count)."""
    a = math.radians(frm)
    n = (math.cos(a), math.sin(a))
    d = None if at_in is None else HALF * (abs(n[0]) + abs(n[1])) + at_in * IN
    return dict(t0=t0, t1=t1, n=n, d=d, opp=opp)


def hit_side(t0, newtons=150.0, dur=0.15, from_left=True, ahead=0.15):
    """Side hit `ahead` m in front of our centre (also turns it)."""
    return hit(t0, newtons, dur, 90 if from_left else -90, -ahead if from_left else ahead)


# standing still (counter hit on), hit at 0.5 s: name, (newtons, seconds, from deg, off m[, pusher m/s]), shooting
STAND = [
    ('front',       (150, 0.15, 0, 0.0), False),
    ('front corner', (150, 0.15, 0, 0.17), False),       # pushed back and turned
    ('back',        (150, 0.15, 180, -0.08), False),
    ('left',        (150, 0.15, 90, -0.15), False),
    ('right',       (150, 0.15, -90, 0.0), False),
    ('corner 45',   (150, 0.15, 45, 0.0), False),         # on the front-left corner, at the centre
    ('back corner', (150, 0.15, -135, 0.1), False),
    ('spin',        (200, 0.10, -90, 0.21), False),       # sideways at the very corner: mostly turns it
    ('ram',         (500, 0.04, 30, 0.05), False),        # short and hard
    ('shove 0.6 s', (150, 0.60, -60, -0.05, 1.5), False),  # a robot driving into ours 0.6 s (1.5 m/s top)
    ('bump',        (80, 0.12, -90, -0.10), False),       # ordinary small bump
    ('front shoot', (150, 0.15, 0, 0.08), True),          # while shooting: hold gentle (0.3)
    ('left shoot',  (150, 0.15, 90, -0.15), True),
]


def hold_metrics(tr, t0):
    """Hit at t0 while on its spot (0, 0), heading 0. peak = pushed this far (in); over = went past
    its spot coming back (in, along the way it was pushed); rev = back-and-forth; settle = back
    within 0.5 in after (s); final = still this far off at the end. h = the same for the heading
    (deg, band 0.5 deg; as the hold sees it: turned past 180 deg = the short way back)."""
    pts = [p for p in tr if p[0] >= t0]
    T = [p[0] for p in pts]
    d = [math.hypot(p[1], p[2]) for p in pts]
    k = max(range(len(d)), key=lambda i: d[i])
    ux, uy = pts[k][1] / max(d[k], 1e-9), pts[k][2] / max(d[k], 1e-9)
    along = [p[1] * ux + p[2] * uy for p in pts]
    over = max([0.0] + [-v for v in along[k:]])
    settle = 0.0
    for ti, di in zip(T, d):
        if di > 0.5:
            settle = ti - t0
    return dict(peak=d[k], over=over, rev=wobble(along, T, t0, 0.25, ref=0.0)['rev'], settle=settle,
                final=d[-1], h=wobble([(p[3] + 180) % 360 - 180 for p in pts], T, t0, 0.5, ref=0.0))


def wobble(vals, t, t_from, band, ref=None):
    """After t_from: overshoot = how far it goes past its final value (or ref) the other way after
    the first peak; reversals = direction changes bigger than band; settle = last time outside band."""
    pts = [(ti, v) for ti, v in zip(t, vals) if ti >= t_from]
    if not pts:
        return dict(peak=0, over=0, rev=0, settle=0, final=0)
    last = pts[-1][1]
    final = last if ref is None else ref
    dev = [(ti, v - final) for ti, v in pts]
    k = max(range(len(dev)), key=lambda i: abs(dev[i][1]))
    peak = dev[k][1]
    over = 0.0
    for ti, d in dev[k:]:
        if d * peak < 0:
            over = max(over, abs(d))
    rev = 0
    ext = dev[0][1]
    direction = 0
    for ti, d in dev:
        if direction >= 0 and d < ext - band:
            if direction > 0:
                rev += 1
            direction, ext = -1, d
        elif direction <= 0 and d > ext + band:
            if direction < 0:
                rev += 1
            direction, ext = 1, d
        elif (direction > 0 and d > ext) or (direction < 0 and d < ext):
            ext = d
    settle = 0.0
    for ti, d in dev:
        if abs(d) > band:
            settle = ti - t_from
    return dict(peak=abs(peak), over=over, rev=rev, settle=settle, final=last)


def scenarios(g, w_kw, has_pose=True):
    """Runs every scenario on one robot; returns a dict of metrics."""
    out = {}

    vmin = [99.0]

    def run(sticks, t_end, hits=(), shooting=lambda t: False, hp=has_pose):
        w = World(**w_kw)
        r = Robot(g, hp)
        tr = w.run(r, sticks, t_end, hits, shooting)
        T = [p[0] for p in tr]
        vmin[0] = min(vmin[0], min(p[9] for p in tr))
        return tr, T

    # 1) full right-stick turn 0.6 s, released: does the heading bounce back / wobble?
    tr, T = run(lambda t: (0, 0, 1.0 if t < 0.6 else 0), 2.6)
    m = wobble([p[3] for p in tr], T, 0.6, 0.5)
    out['turn_release'] = m
    # 2) small turn (0.25 stick, 0.4 s)
    tr, T = run(lambda t: (0, 0, 0.25 if t < 0.4 else 0), 2.4)
    out['turn_small'] = wobble([p[3] for p in tr], T, 0.4, 0.5)
    # 3) full forward 0.8 s, released: position hold catches it - overshoot back?
    tr, T = run(lambda t: (1.0 if t < 0.8 else 0, 0, 0), 2.8)
    out['stop'] = wobble([p[1] for p in tr], T, 0.8, 0.25)
    out['stop']['hd'] = max(abs(p[3]) for p in tr)
    # 4) standing still: hits from every side (also while shooting)
    for nm, args, shoot in STAND:
        tr, T = run(lambda t: (0, 0, 0), 0.5 + args[1] + 2.0, hits=[hit(0.5, *args)],
                    shooting=lambda t, sh=shoot: sh)
        out[nm] = hold_metrics(tr, 0.5)
    # 8) still: does anything buzz / wobble on its own (limit cycle)?
    tr, T = run(lambda t: (0, 0, 0), 3.0, hits=[(0.2, 0.25, 0.0, 40.0, 0.15, -0.2)])
    hh = [p[3] for p in tr if p[0] > 1.5]
    yy = [p[2] for p in tr if p[0] > 1.5]
    out['idle_h_pp'] = max(hh) - min(hh)
    out['idle_y_pp'] = max(yy) - min(yy)
    # 9) full forward, no hit: is the top speed kept (the heading hold must not slow it)?
    tr, T = run(lambda t: (1.0, 0, 0), 1.2)
    out['top_ips'] = (tr[-1][1] - next(p[1] for p in tr if p[0] >= 0.8)) / (tr[-1][0] - 0.8)
    out['vmin'] = vmin[0]
    return out


TOP = {}
W_HIT = {'bump': 1.5, 'front shoot': 0.5, 'left shoot': 0.5}


def hit_cost(m):
    h = m['h']
    return (0.12 * m['peak'] + 20 * m['over'] + m['rev'] + 1.5 * m['settle'] + 2 * m['final']
            + 0.03 * h['peak'] + 1.5 * h['over'] + h['rev'] + 1.5 * h['settle'] + 0.5 * abs(h['final']))


def score(g, robots=None, detail=False):
    """Lower = better. Weights: overshoot (wobble) and back-and-forth count most."""
    tot = 0.0
    parts = {}
    for i, w in enumerate(robots or ROBOTS):
        o = scenarios(g, w)
        top0 = TOP.get(i)
        q = dict(
            turn=4 * o['turn_release']['over'] + 1.5 * o['turn_release']['rev'] + o['turn_release']['settle']
                 + 4 * o['turn_small']['over'] + 1.5 * o['turn_small']['rev'],
            stop=20 * o['stop']['over'] + 2 * o['stop']['rev'] + o['stop']['settle'],
            idle=20 * o['idle_h_pp'] + 40 * o['idle_y_pp'],
            volts=5 * max(0.0, 8.0 - o['vmin']),
            top=5 * max(0.0, (top0 or o['top_ips']) - o['top_ips'] - 0.3),
        )
        for nm, _, _ in STAND:
            q[nm] = W_HIT.get(nm, 1.0) * hit_cost(o[nm])
        for k, v in q.items():
            parts[k] = parts.get(k, 0.0) + v
        tot += sum(q.values())
    return (tot, parts) if detail else tot


ROBOTS = [
    dict(),                                                         # 14 kg, mu 1, 10 ms
    dict(mass=11.0, inertia_k=0.7, mu=1.2, voc=13.2, loop=0.006),   # light, grippy, fresh battery, fast loop
    dict(mass=18.0, inertia_k=1.4, mu=0.8, voc=12.0, loop=0.016),   # heavy, slippery, slow loop
    dict(mass=11.0, inertia_k=1.0, mu=1.0, voc=13.2, loop=0.016),   # light, fresh battery, slow loop
    dict(mass=14.0, inertia_k=0.7, mu=1.2, voc=13.2, loop=0.010, seed=7),
]


ROBUST = [
    dict(mass=9.0, inertia_k=0.6, mu=1.3, voc=13.4, loop=0.005),
    dict(mass=20.0, inertia_k=1.6, mu=0.6, voc=11.8, loop=0.025),
    dict(mass=14.0, mu=1.0, loop=0.010, vel_noise=0.6, w_noise=0.03, seed=11),     # noisy Pinpoint speeds
    dict(mass=11.0, inertia_k=0.8, mu=1.3, voc=13.4, loop=0.025, seed=4),
    dict(mass=20.0, inertia_k=1.2, mu=1.2, voc=13.4, loop=0.005, seed=9),
    dict(mass=14.0, mu=0.7, voc=12.4, loop=0.020, vel_noise=0.6, w_noise=0.03, seed=2),
]

# The robot's own loop (21 Dec hub log, flywheel off): ~12 ms loops, +6 ms on the loops that read
# the Pinpoint (every ~30 ms: ODO_PERIOD 0.02 s), the motor powers go out at the END of the loop,
# and the Pinpoint's reading is ~5 ms old. Turning inertia 0.15-1.0 x the sim's: a robot that turns
# more easily than modelled. With the 20 Dec gains (KD 0.36) the light-turning ones swing +-4-6 deg
# 8-10 times a second standing still, like the robot did on 21 Dec (+-1.5-3 deg, ~6.5 a second).
RB = dict(loop=0.012, jitter=0.4, read_cost=0.006, cmd_at=1.0, pp_lag=0.005)
REAL = [
    dict(RB, mass=14.0, inertia_k=0.15, seed=21),
    dict(RB, mass=10.0, inertia_k=0.25, mu=1.2, voc=13.2, seed=22),
    dict(RB, mass=14.0, inertia_k=0.4, mu=0.8, seed=23),
    dict(RB, mass=18.0, inertia_k=1.0, seed=24),
    dict(RB, loop=0.016, read_cost=0.008, mass=14.0, inertia_k=0.25, seed=25),   # flywheel on: ~24 ms loops
    dict(RB, mass=14.0, inertia_k=0.7, vel_noise=0.6, w_noise=0.03, seed=26),
]


# Two robots (22 Dec 2026, the team changed from a wooden prototype to aluminium), each a list of variants because
# nobody knows its numbers exactly. `python drivesim2d.py hold alu`, `... wood`; without a name: both.
LOG = dict(loop=0.022, read_cost=0.004, jitter=0.4, pp_lag=0.005, drag=7.0)
# ALU = the robot now: 11.35 kg (the team, 24 Dec; 12 until then: at the tiles' grip the weight changes nothing, both match 268 real
# drives equally well). The other numbers of the first one are the best of 1760 tried on 49
# clean drives of the 22 Dec logs, compared after 0.2, 0.4, 0.8 s and at the end (drivereplay.py): it goes forward 1.09 x,
# sideways 1.00 x and turns 1.19 x as far as the real one. What the 19 kg robots below got wrong was the grip: 0.49, not 1.
# weak_lb, cg: the 47 drives of 22 Dec needed turn power the same way every time (forward and right one way, back and left the
# other). Of 20 explanations the left back wheel pushing 12-20 % less fits best, with the weight ~0.3 in to the front
# (drivereplay.py: turned meanwhile). In 98.8 % of the resampled drives it is better than 4 equal wheels.
ALU_LOG = dict(LOG, mass=11.35, inertia_k=0.78, stick=0.105, drag=8.4, mu=0.49, cg=0.3, weak_lb=0.85)
ALU = [
    dict(ALU_LOG, cmd_at=0.8, seed=71),
    dict(ALU_LOG, inertia_k=0.40, stick=0.13, cmd_at=1.0, seed=72),
    dict(ALU_LOG, inertia_k=1.20, stick=0.12, drag=6.0, mu=0.44, cmd_at=0.8, voc=12.0, seed=73),
    dict(ALU_LOG, mass=10.5, mu=0.65, stick=0.09, cmd_at=1.0, voc=13.2, seed=74),
    dict(ALU_LOG, mass=12.3, mu=0.40, stick=0.12, cmd_at=0.6, vel_noise=0.6, w_noise=0.03, seed=75),
    dict(ALU_LOG, loop=0.028, inertia_k=0.30, stick=0.12, cmd_at=1.0, pp_lag=0.012, seed=76),
]
# QUICK = the aluminium robot as it answers small turn powers (log of 23 Dec 14:03, fresh battery): ~84 rad/s2 per full power at 12 V
# (the ones above ~25), little friction once it moves, ~30 ms late. With T_KP 0.18 it swung +-1-2 deg, 5 times a second, in 20 of 96
# standing seconds. Of 700 tried, 34 did that at 13.8 V and not at 12.6 V, like ours; these are every third of them.
QUICK = [
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.23, stick=0.023, loose=1.7, pp_lag=0.005, loop=0.017, cmd_at=0.7, mu=0.51, seed=1370),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.25, stick=0.060, loose=1.9, pp_lag=0.019, loop=0.015, cmd_at=0.9, mu=0.48, seed=1164),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.27, stick=0.026, loose=1.3, pp_lag=0.009, loop=0.019, cmd_at=0.7, mu=0.47, seed=1083),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.31, stick=0.046, loose=1.4, pp_lag=0.019, loop=0.018, cmd_at=0.7, mu=0.58, seed=1197),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.34, stick=0.043, loose=2.0, pp_lag=0.018, loop=0.015, cmd_at=0.8, mu=0.66, seed=1184),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.36, stick=0.043, loose=2.1, pp_lag=0.017, loop=0.018, cmd_at=0.8, mu=0.52, seed=1639),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.38, stick=0.054, loose=1.6, pp_lag=0.020, loop=0.017, cmd_at=0.9, mu=0.61, seed=1306),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.40, stick=0.033, loose=1.8, pp_lag=0.013, loop=0.015, cmd_at=1.0, mu=0.63, seed=1437),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.46, stick=0.035, loose=1.4, pp_lag=0.015, loop=0.017, cmd_at=0.8, mu=0.45, seed=1623),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.51, stick=0.030, loose=2.1, pp_lag=0.018, loop=0.020, cmd_at=0.6, mu=0.69, seed=1011),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.53, stick=0.029, loose=1.2, pp_lag=0.020, loop=0.020, cmd_at=0.6, mu=0.67, seed=1288),
    dict(ALU_LOG, voc=13.8, read_cost=0.0, inertia_k=0.59, stick=0.024, loose=1.8, pp_lag=0.010, loop=0.020, cmd_at=1.0, mu=0.60, seed=1640),
]
# WOOD = the prototype, slower. No log is known to be from it (the positions in the logs begin on 21 Dec, and those
# drives look like today's), so this is a wide guess: the heavy robots everything was tuned on until 22 Dec 12:42.
WOOD = [
    dict(LOG, mass=19.0, inertia_k=0.60, stick=0.11, cmd_at=0.8, seed=51),
    dict(LOG, mass=19.0, inertia_k=0.30, stick=0.14, cmd_at=0.8, seed=52),
    dict(LOG, mass=16.0, inertia_k=0.45, stick=0.11, cmd_at=1.0, mu=1.2, voc=13.2, seed=53),
    dict(LOG, mass=19.0, inertia_k=0.80, stick=0.08, cmd_at=0.6, mu=0.8, voc=12.0, seed=54),
    dict(LOG, mass=17.0, inertia_k=0.45, stick=0.13, cmd_at=0.8, vel_noise=0.6, w_noise=0.03, seed=55),
    dict(LOG, mass=14.0, inertia_k=0.40, stick=0.09, cmd_at=1.0, voc=13.2, seed=56),
    # ... and ones that swing with the gains of 20 Dec like ours did on 21 Dec (1-6 deg, ~6 a second)
    dict(LOG, mass=19.0, inertia_k=0.20, stick=0.14, cmd_at=1.0, seed=61),
    dict(LOG, loop=0.028, mass=19.0, inertia_k=0.20, stick=0.12, cmd_at=1.0, seed=62),
    dict(LOG, mass=14.0, inertia_k=0.20, stick=0.10, cmd_at=1.0, pp_lag=0.012, seed=63),
    dict(LOG, loop=0.028, mass=19.0, inertia_k=0.30, stick=0.11, cmd_at=1.0, pp_lag=0.012, seed=64),
]
KINDS = {'alu': ALU, 'quick': QUICK, 'wood': WOOD}
TEAM, OTHERS = ALU + QUICK + WOOD, True   # main() keeps one of them alone if it is named


def still_wobble(g, w_kw, has_pose, newtons):
    """Standing still, nudged at 0.3 s: heading peak-to-peak (deg) from 2 to 5 s (a limit cycle)."""
    W = World(**w_kw)
    r = Robot(g, has_pose)
    tr = W.run(r, lambda t: (0, 0, 0), 5.0, hits=[(0.3, 0.4, 0.0, newtons, 0.2, -0.2)])
    hs = [p[3] for p in tr if p[0] >= 2.0]
    return max(hs) - min(hs)


def _still_one(args):
    """still_test: one robot left standing 12 s -> share of the time with turn power, jerks, swing and distance off (deg) from 4 s on"""
    g, wkw, kind = args
    W, r, turns = World(**wkw), Robot(g, True), []
    wheels = r.wheels

    def seen(f, st, t, v):
        turns.append(t)
        return wheels(f, st, t, v)
    r.wheels = seen
    sticks = {'turned': lambda t: (0, 0, 0.5 if t < 0.5 else 0), 'driven': lambda t: (0.5, 0.4, 0) if t < 0.8 else (0, 0, 0)}
    if kind == 'aimed':
        r.aim = lambda t: (40 * math.cos(math.radians(20)), 40 * math.sin(math.radians(20))) if t >= 0.5 else None
    tr = W.run(r, sticks.get(kind, lambda t: (0, 0, 0)), 12.0, [(0.3, 0.4, 0.0, 40.0, 0.2, -0.2)] if kind == 'nudged' else [])
    tail, late = turns[len(turns) // 3:], [p for p in tr if p[0] > 4]
    w, h = [abs(p[6]) for p in late], [p[3] for p in late]
    return (sum(abs(t) >= 0.02 for t in tail) / len(tail), sum(b >= 0.03 > a for a, b in zip(w, w[1:])), max(h) - min(h),
            max(abs(math.degrees(wrap(math.radians(p[3] + wkw.get('drift', 0.0) * p[0]) - r.hTarget))) for p in late))


def still_test(now):
    """python drivesim2d.py still: does it jerk while it only stands? On 24 aluminium robots that need more power to break loose than
    to keep turning, some with a gyro that creeps. Without the rest they do what the logs of 23 Dec show (turn power on 32-75 % of
    the standing time, a jerk every 1.4-2.6 s of it). And on the QUICK ones, which swing fast with T_KP 0.18 (log of 14:03)."""
    from multiprocessing import Pool
    robots = [dict(w, loose=l, stick=w['stick'] * k, drift=dr) for l, k, dr in ((1.3, .8, .02), (1.6, .65, 0.0), (1.6, .65, .03), (2.0, .5, .02))
              for w in ALU]
    sets = [('%s, T_KP %.2f, rests at %.1f deg' % (who, k, a), dict(now, T_KP=k, T_REST=a), rob) for who, rob in (('jerking', robots), ('quick', QUICK))
            for k, a in ((0.18, 0.0), (0.18, now['T_REST']), (now['T_KP'], now['T_REST']))]
    with Pool() as pool:
        for label, g, rob in sets:
            for kind in ('nudged', 'turned', 'driven', 'aimed'):
                rs = pool.map(_still_one, [(g, w, kind) for w in rob], chunksize=2)
                m = [(sum(r[i] for r in rs) / len(rs), max(r[i] for r in rs)) for i in range(4)]
                print('%-38s %s: turn power on %3.0f %% | jerks in 8 s %.1f (worst %d) | swings %.2f (%.2f) deg | off %.2f (%.2f) deg' % (
                    label, kind, 100 * m[0][0], *m[1], *m[2], *m[3]))


def guard_test(g):
    """Pinpoint upside down, no setup (heading only): a bump starts the heading hold the wrong way."""
    print('\nupside-down Pinpoint (no setup): does the guard stop the runaway?')
    for name, sticks in [('bump while still', lambda t: (0, 0, 0)),
                         ('full turn released', lambda t: (0, 0, 1.0 if t < 0.6 else 0)),
                         ('small turn released', lambda t: (0, 0, 0.25 if t < 0.4 else 0))]:
        for w in (dict(), dict(mass=18.0, inertia_k=1.4, mu=0.8, loop=0.016)):
            wo = World(flip=True, **w)
            r = Robot(g, has_pose=False)
            tr = wo.run(r, sticks, 8.0, hits=[(0.2, 0.25, 0.0, 40.0, 0.15, -0.2), (4.0, 4.05, 0.0, -40.0, 0.15, 0.2)])
            t0 = 0.6 if 'full' in name else 0.4 if 'small' in name else 0.2
            h0 = next(p[3] for p in tr if p[0] >= t0)
            h3 = next(p[3] for p in tr if p[0] >= 3.9)
            print('   %-20s %5.0f kg: 1st trip %s (turned %.0f deg), %s; turned %.0f deg more after a 2nd bump; %.1f rad/s at 8 s'
                  % (name, wo.m, '%.2f s' % r.tripT if r.tripT else 'NO', abs(h3 - h0),
                     'OFF for the run' if r.backwards else '%d strike(s)' % r.strikes, abs(tr[-1][3] - h3), abs(tr[-1][6])))
    for name, sticks, hits in [
            ('normal gyro, full turn released', lambda t: (0, 0, 1.0 if t < 0.6 else 0), []),
            ('normal gyro, still, 2 hard hits', lambda t: (0, 0, 0), [hit_side(0.7), hit_side(1.6, 150, 0.15, False, -0.15)]),
            ('normal gyro, driving, 2 hard hits', lambda t: (1.0, 0, 0), [hit_side(0.7), hit_side(1.6, 150, 0.15, False, -0.15)]),
            ('normal gyro, still, 0.5 s shove', lambda t: (0, 0, 0), [hit_side(0.7, 120, 0.5, True, 0.2)]),
            ('normal gyro, driving, 0.5 s shove', lambda t: (0.6, 0.3, 0), [hit_side(0.7, 120, 0.5, False, 0.2)])]:
        res = []
        for hp in (True, False):
            trips = offs = 0
            for w in ROBOTS + ROBUST:
                wo = World(**w)
                r = Robot(g, has_pose=hp)
                wo.run(r, sticks, 3.0, hits=hits)
                trips += r.tripT is not None
                offs += r.backwards
            res.append((trips, offs))
        print('   %-34s false trips: set up %d of %d; no setup %d paused 2 s, %d off for the run'
              % (name, res[0][0], len(ROBOTS) + len(ROBUST), res[1][0], res[1][1]))


def show(name, g, robots=None):
    robots = robots or ROBOTS
    outs = [scenarios(g, w) for w in robots]
    print('\n=== %s  (%d robots: range, or the worst of them)' % (name, len(robots)))
    print('%-13s %-11s %-6s %-6s %-7s %-6s| %-11s %-6s %-6s %s' % (
        'standing hit', 'pushed in', 'past', 'swing', 'back', 'left', 'turned deg', 'past', 'swing', 'back'))
    for nm, _, _ in STAND:
        ms = [o[nm] for o in outs]
        print('%-13s %4.1f-%-6.1f %-6.2f %-6d %-7s %-6.2f| %4.1f-%-6.1f %-6.2f %-6d %.2fs' % (
            nm, min(m['peak'] for m in ms), max(m['peak'] for m in ms), max(m['over'] for m in ms),
            max(m['rev'] for m in ms), '%.2fs' % max(m['settle'] for m in ms), max(m['final'] for m in ms),
            min(m['h']['peak'] for m in ms), max(m['h']['peak'] for m in ms), max(m['h']['over'] for m in ms),
            max(m['h']['rev'] for m in ms), max(m['h']['settle'] for m in ms)))
    print('turn released: swing back up to %.1f deg (%d swings), small turn %.1f deg | stick let go at full'
          ' speed: past its spot %.2f in | still: %.2f deg %.2f in | top %.0f-%.0f in/s | battery >= %.1f V' % (
              max(o['turn_release']['over'] for o in outs), max(o['turn_release']['rev'] for o in outs),
              max(o['turn_small']['over'] for o in outs), max(o['stop']['over'] for o in outs),
              max(o['idle_h_pp'] for o in outs), max(o['idle_y_pp'] for o in outs),
              min(o['top_ips'] for o in outs), max(o['top_ips'] for o in outs), min(o['vmin'] for o in outs)))


SPACE = [  # name, low, high, log scale
    ('H_KP', 0.5, 5.0, 1), ('H_KD', 0.02, 0.8, 1), ('H_KS', 0.0, 0.08, 0), ('H_DB', 0.0015, 0.02, 1),
    ('H_KB', 0.03, 0.4, 1), ('H_LOCK_W', 0.1, 0.8, 1),
    ('P_KP', 0.1, 1.0, 1), ('P_KD', 0.01, 0.15, 1), ('P_KS', 0.0, 0.1, 0), ('P_DB', 0.05, 0.4, 1),
]
FIXED = dict(VEL='mixed', LOCK='brake')
MIXES = ['stand']


def sample(rng, around=None, spread=0.25):
    g = dict(BASE)
    g.update(FIXED)
    for name, lo, hi, lg in SPACE:
        if around is None:
            v = math.exp(rng.uniform(math.log(lo), math.log(hi))) if lg else rng.uniform(lo, hi)
        else:
            c = around[name]
            v = c * math.exp(rng.gauss(0, spread)) if lg or c > 0 else rng.uniform(lo, lo + 0.2 * (hi - lo))
            if not lg:
                v = c + rng.gauss(0, spread * 0.5 * (hi - lo))
            v = min(hi, max(lo, v))
        g[name] = v
    g['MIX'] = around['MIX'] if around else rng.choice(MIXES)
    return g


def _eval(g):
    return score(g), g


def tune(n_random=400, n_local=800, seed=8):
    from multiprocessing import Pool
    rng = random.Random(seed)
    pool = Pool()
    cands = [sample(rng) for _ in range(n_random)]
    try:                                     # start also from the last search's best
        import json
        for r in json.load(open('tune_best.json')):
            g = dict(BASE)
            g.update(FIXED)
            g.update({k: v for k, v in r.items() if k != 'score'})
            if g['MIX'] not in MIXES:        # an older search's sharing mode: use this one's
                g['MIX'] = MIXES[0]
            cands.append(g)
    except (OSError, ValueError):
        pass
    cands.append(dict(TUNED, MIX=MIXES[0], **FIXED))   # and from the gains in the code
    res = sorted(pool.map(_eval, cands, chunksize=4), key=lambda r: r[0])
    print('random search: best %.1f, 5th %.1f' % (res[0][0], res[4][0]), flush=True)
    best = res[:8]
    for rnd in range(4):
        cands = []
        for i in range(n_local // 4):
            base = best[i % len(best)][1]
            cands.append(sample(rng, base, 0.25 / (rnd + 1)))
        res = sorted(best + pool.map(_eval, cands, chunksize=4), key=lambda r: r[0])
        best = res[:8]
        print('refine %d: best %.1f (%s)' % (rnd, best[0][0], best[0][1]['MIX']), flush=True)
    for mode in ('equal', 'prio2'):
        b = [r for r in best + res if r[1]['MIX'] == mode]
        if b:
            print('best %s: %.1f' % (mode, b[0][0]))
    g = best[0][1]
    names = [n[0] for n in SPACE] + ['MIX']
    import json
    with open('tune_best.json', 'w') as fh:
        json.dump([dict(score=r[0], **{k: r[1][k] for k in names}) for r in best], fh, indent=1)
    print('BEST', {k: round(g[k], 4) if isinstance(g[k], float) else g[k] for k in names}, flush=True)
    return g


# chosen 20 Dec (standing hits from every side): tune_best #0 of the standing search, rounded, with
# the position start kick 0.084 -> 0.05 and "in place" 0.165 -> 0.25 in: with the search's values a
# robot reacting 50 % harder (gains x1.5) or with noisy sensors buzzed standing still (0.8 in).
# Best of the candidates on the 6 unseen robots and with gains x1.5 (drivecheck.py + that check).
# Speeds 'mixed' (gyro turn rate + pose-change speeds). P_FLOOR = HOLD_MIN_SHARE: standing, the
# heading hold gets the power first, the position hold at least 0.5 (0: pushed further, turned
# less; 1 = 'equal': light robots spun around). These are the values in RobotConstants.
# 21 Dec: heading gains retuned with REAL (the robot's own loop) in the search, see REAL above
# (20 Dec: H_KD 0.36, H_KS 0.035, H_DB 0.0047, H_KB 0.23, H_LOCK_W 0.41: swung standing still).
# 22 Dec: position hold retuned on TEAM (the robot as its own logs show it): 0.215 / 0.035 -> 0.23 / 0.032.
# Heading hold and turn brake stay: every calmer set that was found turned back later.
TUNED = dict(BASE, VEL='mixed', LOCK='brake', MIX='stand',
             H_KP=2.2, H_KD=0.24, H_KS=0.017, H_DB=0.0016, H_KB=0.16, H_LOCK_W=0.47,
             T_KP=0.10, V_NEW=1.0,                         # (then H_KP and H_KD are not used)
             P_KP=0.25, P_KD=0.042, P_KS=0.05, P_DB=0.25, P_FLOOR=0.5, PIN=True,
             BLIND='ignore', BLIND_BOTH=True, BLIND_S=0.15,
             SNAP=8.0, YAW_FF=0.07, START_S=0.10, T_REST=0.7, T_WAKE=1.2, NOSE=True, IDLE_TURN=True)


# pin guard (rule G421): 'we' = ours returns to its spot into a robot that shoved it and then stays,
# braced (our pin: must let go well before 3 s); 'they' = others push / pin ours (must fight on)
PIN_SCEN = [
    ('we: shoved from front, it stays', [hit(0.5, 150, 0.6, 0, 0.0, 1.5)], [wall(1.1, 99, 0, None, True)], 6.0, 'we'),
    ('we: shoved from left, it stays', [hit(0.5, 150, 0.6, 90, -0.05, 1.5)], [wall(1.1, 99, 90, None, True)], 6.0, 'we'),
    ('we: front corner shove, it stays', [hit(0.5, 150, 0.6, 30, 0.1, 1.5)], [wall(1.1, 99, 30, None, True)], 6.0, 'we'),
    ('we: short hit from front, it stays', [hit(0.5, 150, 0.15, 0, 0.08)], [wall(0.65, 99, 0, None, True)], 6.0, 'we'),
    ('we: shoved back-left, it stays', [hit(0.5, 150, 0.6, 135, 0.0, 1.5)], [wall(1.1, 99, 135, None, True)], 6.0, 'we'),
] + [
    ('we: short hit from %s, stops %s' % (n, k), [hit(0.5, 150, 0.15, d, 0.05)], [wall(t, 99, d, None, True)], 6.0, 'we')
    for d, n in ((0, 'front'), (90, 'left'), (150, 'back left')) for t, k in ((0.57, 'close'), (0.61, 'near'), (0.7, 'further'))
] + [
    ('they: pin ours on a wall 8 in behind', [hit(0.5, 200, 4.0, 0, 0.0, 1.5)], [wall(0, 99, 180, 8)], 7.5, 'they'),
    ('they: pin ours on a wall at its left', [hit(0.5, 200, 4.0, -90, 0.0, 1.5)], [wall(0, 99, 90, 6)], 7.5, 'they'),
    ('they: pin on a wall behind, off-centre', [hit(0.5, 200, 4.0, 15, 0.12, 1.5)], [wall(0, 99, 180, 8)], 7.5, 'they'),
    ('they: pin on a wall at its left, corner', [hit(0.5, 200, 4.0, -80, 0.15, 1.5)], [wall(0, 99, 90, 6)], 7.5, 'they'),
    ('they: pin on a wall behind, 120 N', [hit(0.5, 120, 4.0, 0, 0.05, 1.5)], [wall(0, 99, 180, 4)], 7.5, 'they'),
    ('they: push 4 s in the open, 70 N', [hit(0.5, 70, 4.0, 0, 0.0, 1.5)], [], 7.5, 'they'),
    ('they: push 4 s in the open, 100 N', [hit(0.5, 100, 4.0, 0, 0.0, 1.5)], [], 7.5, 'they'),
    ('they: push 4 s in the open, 140 N', [hit(0.5, 140, 4.0, 0, 0.0, 1.5)], [], 7.5, 'they'),
]


def _pin_one(args):
    g, wkw, sc = args
    name, hits, walls, t_end, kind = sc
    w = World(**wkw)
    r = Robot(g, True)
    tr = w.run(r, lambda t: (0, 0, 0), t_end, hits, walls=walls)
    return dict(touch=w.touch_max, let=[t - max(h[1] for h in hits) for t in r.letGo], fights=r.fights,
                peak=max(math.hypot(p[1], p[2]) for p in tr))


def _pin_count(args):
    g, wkw = args
    made = []
    orig = Robot.__init__

    def init(self, *a, **k):
        orig(self, *a, **k)
        made.append(self)
    Robot.__init__ = init
    try:
        scenarios(g, wkw)
    finally:
        Robot.__init__ = orig
    return sum(len(r.letGo) for r in made), sum(r.fights for r in made), len(made)


def pin_test(g):
    """python drivesim2d.py pins: the pin guard on 15 robots, off vs on."""
    from multiprocessing import Pool
    robots = TEAM + (ROBOTS if OTHERS else [])
    with Pool() as pool:
        for label, gg in (('counter hit without the pin guard', dict(g, PIN=False)), ('with the pin guard', dict(g, PIN=True))):
            res = pool.map(_pin_one, [(gg, w, sc) for sc in PIN_SCEN for w in robots])
            print('\n=== %s, %d robots' % (label, len(robots)))
            for i, sc in enumerate(PIN_SCEN):
                rs = res[i * len(robots):(i + 1) * len(robots)]
                first = [x['let'][0] for x in rs if x['let']]
                print('%-40s pressing on it up to %.1f s, %d of them > 3 s | let go %2d/%d%s | checks -> fight on %2d | pushed %.1f-%.1f in'
                      % (sc[0], max(x['touch'] for x in rs), sum(x['touch'] > 3 for x in rs), len(first), len(rs),
                         ' (%.2f-%.2f s after it touched)' % (min(first), max(first)) if first and sc[4] == 'we' else '',
                         sum(x['fights'] for x in rs), min(x['peak'] for x in rs), max(x['peak'] for x in rs)))
        on = dict(g, PIN=True)
        res = pool.map(_pin_count, [(on, w) for w in robots]
                       + [(dict(on, P_KP=on['P_KP'] * 1.5, H_KP=on['H_KP'] * 1.5, T_KP=on['T_KP'] * 1.5), w) for w in robots])
        print('\nordinary turns, stops, idle and standing hits (also gains x1.5): let go %d, checks %d in %d runs'
              % (sum(r[0] for r in res), sum(r[1] for r in res), sum(r[2] for r in res)))


def backwards_test(g):
    """A wrong odometry setup (21 Dec, the robot flew off towards a push): the sideways pod reads
    backwards with its offset flipped too - turning in place still reads right, so the setup's spin
    check passes, but a push sideways reads the other way. Standing hits, counter hit on."""
    print('%-18s %-16s %9s %9s %9s' % ('hit', 'odometry', 'max off', 'end off', 'top in/s'))
    for nm, frm, off, n, du in (('left', 90, -0.15, 150, 0.15), ('right', -90, 0.0, 150, 0.15),
                                ('front', 0, 0.0, 150, 0.15), ('corner 45', 45, 0.0, 150, 0.15),
                                ('small bump left', 90, -0.1, 80, 0.12)):
        for lab, side in (('right', 1.0), ('sideways BACKWARDS', -1.0)):
            w = World(odo_side=side)
            tr = w.run(Robot(g, True), lambda t: (0, 0, 0), 3.5, hits=[hit(0.5, n, du, frm, off)])
            dd = [math.hypot(p[1], p[2]) for p in tr]
            print('%-18s %-18s %6.1f in %6.1f in %7.0f' % (nm, lab, max(dd), dd[-1],
                                                        max(math.hypot(p[4], p[5]) for p in tr if p[0] > 0.7)))


def _hold_one(args):
    """hold_test: where one hit leaves the robot (in, true), and what a turn on the spot ends at (deg)"""
    g, wkw, h, kind = args
    W = World(pod_back=0.0 if kind == 'broken' else 1.0, **wkw)
    r = Robot(g, True)
    if kind == 'broken':
        r.podF.seen = [True, False]
    if kind == 'fresh':
        r.podF.seen, r.podL.seen = [False, False], [False, False]
    if kind == 'turn':
        a = math.radians(h)
        r.aim = lambda t: (200 * math.cos(a), 200 * math.sin(a))
        tr = W.run(r, lambda t: (0, 0, 0), 2.2)
        e = [math.degrees(wrap(a - math.radians(p[3]))) for p in tr if p[0] > 1.5]
        return abs(sum(e) / len(e)), max(e) - min(e)
    tr = W.run(r, lambda t: (0, 0, 0), 0.5 + h[1] + 2.0, [hit(0.5, *h)])
    return tr[-1][1], tr[-1][2]


def hold_test(now):
    """python drivesim2d.py hold: the counter hit with a forward pod that counts nothing backward (22 Dec), with
    good pods the driver hasn't moved yet, and where the heading hold / auto aim ends; 984ddfc against now."""
    from multiprocessing import Pool
    old = dict(now, P_KP=0.215, P_KD=0.035, V_NEW=0.6, T_KP=0.0, PIN_MIN_IN=0.75, BLIND='old', BLIND_BOTH=False, BLIND_S=0.4)
    hits = [h for n, h, shoot in STAND if not shoot] + [(150, 0.6, 175, 0.05, 1.5), (150, 0.6, 95, -0.05, 1.5)]
    robots = TEAM
    jobs = [(g, w, h, k) for g in (old, now) for k in ('broken', 'fresh') for h in hits for w in robots]
    jobs += [(g, w, d, 'turn') for g in (old, now) for d in (3, -8, 30, -100) for w in robots]
    with Pool() as pool:
        res = list(zip(jobs, pool.map(_hold_one, jobs, chunksize=2)))
    for label, g in (('984ddfc', old), ('now', now)):
        b = [(j[2], r) for j, r in res if j[0] is g and j[3] == 'broken' and j[2][2] in (180, 175, 90, 95, -90)]
        f = [math.hypot(*r) for j, r in res if j[0] is g and j[3] == 'fresh']
        a = [r for j, r in res if j[0] is g and j[3] == 'turn']
        print('%-8s broken pod: sideways %.1f in left (worst), drives at most %4.1f in backward past the spot | not driven yet:'
              ' %d of %d hits not undone | turns end %.2f deg off (worst %.2f)' % (
                  label, max(abs(r[1]) for h, r in b), max(0.0, max(-r[0] for h, r in b if h[2] in (180, 175))),
                  sum(v > 1 for v in f), len(f), sum(r[0] for r in a) / len(a), max(r[0] for r in a)))


def _aim_one(args):
    """One auto aim run. sc: name, cell (in, robot starts at 0, 0 facing +x), sticks, hits, end, t0
    (aim on at 0.5 s; errors count from t0). -> time to within 2 deg for good, overshoot, worst
    error and swing after t0 + 1 s (deg), how far it moved standing (in)"""
    g, wkw, sc = args
    name, cell, sticks, hits, end, t0 = sc
    w = World(**wkw)
    r = Robot(g, True)
    r.aim = lambda t: cell if t >= 0.5 else None
    tr = w.run(r, sticks, end, hits)
    err = []
    for p in tr:
        dx, dy = cell[0] - p[1], cell[1] - p[2]
        want = math.atan2(dy, dx) + math.asin(AIM_EXIT_RIGHT_IN / math.hypot(dx, dy))
        err.append((p[0], math.degrees(wrap(want - math.radians(p[3])))))
    first = next(e for t, e in err if t >= 0.5)
    late = [t for t, e in err if t >= t0 and abs(e) > 2.0]
    over = max([0.0] + [-e * sgn(first) for t, e in err if t >= t0])
    tail = [e for t, e in err if t >= t0 + 1.0]
    return dict(t=(late[-1] - t0 if late else 0.0), over=over, worst=max(map(abs, tail)), swing=max(tail) - min(tail))


def aim_test(g):
    """python drivesim2d.py aim: auto aim on all our robots (weights, grips, loops)."""
    from multiprocessing import Pool
    still = DriveSticks(0, 0, 0, 0)
    at = lambda deg, r=40.0: (r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)))
    scen = [('standing, %d deg off' % d, at(d), still, [], 3.5, 0.5) for d in (5, 20, 45, 90, -135, 179)]
    scen += [('standing 28 in away, 60 deg off', at(60, 28.0), still, [], 3.5, 0.5),
             ('driving past at half stick, 45 in away', (45.0, 30.0), DriveSticks(0.0, -0.5, 0.5, 1.7), [], 3.5, 0.5),
             ('driving past at full stick, 45 in away', (45.0, 40.0), DriveSticks(0.0, -1.0, 0.5, 1.6), [], 3.5, 0.5),
             ('driving at it at an angle, then letting go', (70.0, 25.0), DriveSticks(0.7, 0.0, 0.5, 1.2), [], 3.5, 1.2),
             ('aimed, hit on a corner (150 N, 0.15 s)', at(0), still, [hit(1.5, 150, 0.15, 90, 0.15)], 4.0, 1.5)]
    robots = TEAM + (ROBOTS + ROBUST if OTHERS else [])
    with Pool() as pool:
        for label, gg in (('without the turn-rate feedforward', dict(g, AIM_FF=0.0)), ('auto aim', g)):
            res = pool.map(_aim_one, [(gg, w, sc) for sc in scen for w in robots], chunksize=4)
            print('\n=== %s, %d robots: median (worst)' % (label, len(robots)))
            print('%-44s %18s %16s %20s %16s' % ('', 'on it within 2 deg', 'past it', 'off 1 s later', 'swing then'))
            for i, sc in enumerate(scen):
                rs = res[i * len(robots):(i + 1) * len(robots)]
                m = lambda k: (sorted(x[k] for x in rs)[len(rs) // 2], max(x[k] for x in rs))
                print('%-44s %8.2f (%4.2f) s %7.1f (%4.1f) deg %9.2f (%5.2f) deg %6.2f (%4.2f) deg' % ((sc[0],) + m('t') + m('over') + m('worst') + m('swing')))


def _strafe_one(args):
    """Full stick `deg` off straight sideways for `dur` s: {inches along the stick's way, worst heading error (deg),
    how far off the stick's way it went (deg), turn power needed, sideways power}"""
    g, wkw, (side, deg, dur) = args
    a = math.radians(deg)
    w = World(**wkw)
    rb = Robot(g, True)
    sticks = DriveSticks(math.sin(a), side * math.cos(a), 0.3, 0.3 + dur)
    seen = []
    plain = rb.wheels

    def wheels(f, st, t, volts):
        u = plain(f, st, t, volts)
        seen.append((abs(u[0] + u[1] - u[2] - u[3]) / 4, abs(u[0] - u[1] - u[2] + u[3]) / 4))
        return u
    rb.wheels = wheels
    tr = w.run(rb, sticks, 0.3 + dur)
    n = [x for x in seen if x[1] > 0.3]
    e = tr[-1]
    wx, wy = math.sin(a), -side * math.cos(a)
    along, off = e[1] * wx + e[2] * wy, e[1] * -wy + e[2] * wx
    return (along, max(abs(p[3]) for p in tr), abs(math.degrees(math.atan2(off, along))),
            sum(x[0] for x in n) / len(n), sum(x[1] for x in n) / len(n))


def strafe_test(gains):
    """python drivesim2d.py strafe: full stick sideways, the left back wheel 12 and 20 % weaker (like the drives of 22 Dec)."""
    from multiprocessing import Pool
    robots = [dict(w, cg=c, weak_lb=k) for w in ALU for c, k in ((0.3, 0.80), (0.3, 0.88))]
    scen = [(s, d, t) for s in (-1, 1) for d in (-8, 0, 8) for t in (0.6, 1.2)]
    with Pool() as pool:
        print('%-34s %16s %16s %14s %14s %10s %10s' % ('', 'inches in 0.6 s', 'inches in 1.2 s', 'heading off', 'way off', 'turn', 'sideways'))
        for label, g in gains:
            res = pool.map(_strafe_one, [(g, w, sc) for sc in scen for w in robots], chunksize=4)
            av = lambda i, dur: (lambda v: sum(v) / len(v))([x[i] for x, sc in zip(res, [sc for sc in scen for _ in robots]) if sc[2] in dur])
            print('%-34s %16.1f %16.1f %10.1f deg %10.1f deg %10.3f %10.3f' % (label, av(0, (0.6,)), av(0, (1.2,)),
                  av(1, (0.6, 1.2)), av(2, (0.6, 1.2)), av(3, (0.6, 1.2)), av(4, (0.6, 1.2))), flush=True)


# FAST = the aluminium robot at full speed (43 logs of 24-26 Dec 2026): 72 in/s forward at 11.5 V while driving, 8 / 18 / 24 in after
# 0.3 / 0.5 / 0.6 s. The ALU ones above stop at 57 in/s. The best 6 of 100 tried. Sideways the real one is slower (55), these aren't.
FAST = [dict(ALU_LOG, voc=12.7, cmd_at=0.8, seed=90 + k, mu=mu, drag=drag, stick=stick) for k, (mu, drag, stick) in enumerate((
    (.85, 3.5, .075), (.85, 2.5, .105), (.70, 2.5, .105), (.70, 3.5, .075), (.85, 5.0, .03), (.70, 5.0, .03)))]


def _nose_one(args):
    """Full stick `deg` right of the nose: {s to 24, 48, 72, 96, 144 in along the stick's way, fastest turn, how far beside the line, swing after it}"""
    g, wkw, deg = args
    a = math.radians(deg)
    w = World(**wkw)
    tr = w.run(Robot(g, True), DriveSticks(math.cos(a), math.sin(a), 0.1, 4.0), 4.0)
    along = [(p[0] - 0.1, p[1] * math.cos(a) - p[2] * math.sin(a)) for p in tr]
    side = max(abs(p[1] * math.sin(a) + p[2] * math.cos(a)) for p in tr)
    late = [p[3] for p in tr if p[0] > 2.0]
    return ([next((t for t, d in along if d >= x), 9.0) for x in (24, 48, 72, 96, 144)] + [max(abs(p[6]) for p in tr), side, max(late) - min(late)], tr[-1][3])


def nose_test(gains):
    from multiprocessing import Pool
    degs = (15, 30, 45, 60, 120, 135, 150)
    with Pool() as pool:
        print('%-34s %s %8s %8s %8s   by angle, 96 in' % ('mean of %d angles' % len(degs), ' '.join('%6d in' % x for x in (24, 48, 72, 96, 144)), 'turn', 'beside', 'swing'))
        for label, g in gains:
            res = pool.map(_nose_one, [(g, w, d) for d in degs for w in FAST], chunksize=2)
            m = [sum(r[0][i] for r in res) / len(res) for i in range(8)]
            n = len(FAST)
            print('%-34s %s %4.1f /s %5.1f in %4.1f deg   %s' % (label, ' '.join('%7.2f s' % x for x in m[:5]), max(r[0][5] for r in res), m[6], m[7],
                  ' '.join('%d:%.2f' % (d, sum(r[0][3] for r in res[k * n:k * n + n]) / n) for k, d in enumerate(degs))), flush=True)


class DriveSticks:
    """The driver holds this left stick from t0 to t1 (a class: the process pool must copy it)."""
    def __init__(s, forward, strafe, t0, t1):
        s.v = (forward, strafe, 0)
        s.t0, s.t1 = t0, t1

    def __call__(s, t):
        return s.v if s.t0 <= t < s.t1 else (0, 0, 0)


def variant(**kw):
    g = dict(BASE)
    g.update(kw)
    return g


if __name__ == '__main__':
    if sys.argv[-1] in KINDS:
        TEAM[:], OTHERS = KINDS[sys.argv.pop()], False
    if len(sys.argv) > 1 and sys.argv[1] == 'tune':
        tune()
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'backwards':
        backwards_test(dict(TUNED))
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'aim':
        aim_test(dict(TUNED))
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'strafe':
        strafe_test([('before', dict(TUNED, SNAP=0.0, YAW_FF=0.0))] + [('snap %g deg, yaw %.2f' % (a, y), dict(TUNED, SNAP=a, YAW_FF=y))
                                                                      for a, y in ((0, .07), (8, 0), (8, .07), (12, .07))])
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'nose':
        nose_test([('before', dict(TUNED, NOSE=False, IDLE_TURN=False)), ('idle wheels turn', dict(TUNED, NOSE=False))]
                  + [('nose after %g s, %g rad/s%s' % (a, w, '' if i else ', all wheels turn'), dict(TUNED, NOSE_AFTER=a, NOSE_W=w, IDLE_TURN=i))
                     for a, w, i in ((0.45, 2, True), (0.45, 2, False), (0, 2, True), (.3, 2, True), (.45, 3, True), (.6, 2, True))])
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'hold':
        hold_test(dict(TUNED))
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'still':
        still_test(dict(TUNED))
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'pins':
        pin_test(dict(TUNED))
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'real':
        old = dict(TUNED, H_KD=0.36, H_KS=0.035, H_DB=0.0047, H_KB=0.23, H_LOCK_W=0.41)
        print('standing still on the robot\'s loop, nudged: heading swing p-p (deg) 2-5 s later,'
              ' worst of no setup / setup and a 15 / 60 N nudge')
        for w in REAL:
            print('   %4.1f kg, turning inertia x%.2f, loop %2.0f ms + %.0f ms read: 20 Dec gains %5.2f, now %5.2f' % (
                w['mass'], w['inertia_k'], 1000 * w['loop'], 1000 * w['read_cost'],
                max(still_wobble(old, w, p, n) for p in (False, True) for n in (15.0, 60.0)),
                max(still_wobble(dict(TUNED), w, p, n) for p in (False, True) for n in (15.0, 60.0))))
        ROBOTS[:] = REAL
        show('20 Dec gains, robot loop', old)
        show('TUNED, robot loop', dict(TUNED))
        sys.exit(0)
    if len(sys.argv) > 1 and sys.argv[1] == 'check':
        import json
        tuned = dict(TUNED)
        for label, robots in (('tuning robots', ROBOTS), ('other robots', ROBUST)):
            print('\n%s: score now %.1f, tuned %.1f, tuned with pose-change speeds %.1f' % (
                label, score(dict(BASE), robots), score(tuned, robots),
                score(dict(tuned, VEL='diff'), robots)))
        ROBOTS[:] = ROBOTS + ROBUST
        show('NOW (installed gains)', dict(BASE))
        show('TUNED', tuned)
        guard_test(tuned)
        sys.exit(0)
    show('NOW (installed gains)', dict(BASE))
    if len(sys.argv) > 1 and sys.argv[1] == 'steps':
        show('+ Pinpoint speeds (gyro turn rate)', variant(VEL='pp'))
        show('+ brake the turn, lock where it stops', variant(VEL='pp', LOCK='brake'))
        show('+ heading first, then position hold', variant(VEL='pp', LOCK='brake', MIX='prio2'))
