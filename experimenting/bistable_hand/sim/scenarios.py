"""Catch / throw / shake scenarios for the bistable-petal hand."""
import numpy as np
import mujoco
from model import HandSim, MM
from params import Params, G

DT = 5e-5


def rocker_force_on_ball(s):
    """net contact force (N, hand frame) applied to the ball by rocker geoms only"""
    f = np.zeros(3)
    tmp = np.zeros(6)
    d, m = s.data, s.model
    for i in range(d.ncon):
        c = d.contact[i]
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        other = b1 if b2 == s.ball_id else (b2 if b1 == s.ball_id else None)
        if other is None or other == 0:
            continue
        mujoco.mj_contactForce(m, d, i, tmp)
        fw = c.frame.reshape(3, 3).T @ tmp[:3]
        f += fw if b2 == s.ball_id else -fw
    return f


def catch(s: HandSim, r0=0.0, az=0.0, v_rel=2.0, skid=(0.0, 0.0), a_brake=14.0, v_hand=1.5,
          t_end=1.2, log=None):
    """Ball arrives from above with closing speed v_rel (m/s) at lateral offset r0 (mm), azimuth az.
    The hand is descending at v_hand and brakes at a_brake once the ball is near the cup.
    Returns result in {caught, lost, unsettled} and the settle time (last instant the ball was
    not yet seated / petals not yet latched)."""
    z_start = 80.0
    s.reset((r0 * np.cos(az), r0 * np.sin(az), z_start), (skid[0], skid[1], -v_rel))
    t_b = v_hand / a_brake
    t_touch = None
    t_unsettled = 0.0
    n = int(t_end / DT)
    for i in range(n):
        t = i * DT
        if t_touch is None and (s.data.ncon > 0 or s.ball[2] < 50):
            t_touch = t
        braking = t_touch is not None and (t - t_touch) < t_b
        s.step((0, 0, a_brake if braking else 0.0))
        if log is not None and i % 20 == 0:
            log.append((t, s.ball.copy(), s.q.copy()))
        if i % 10 == 0:
            b = s.ball
            if b[2] < -70 or np.hypot(b[0], b[1]) > 110 or b[2] > 400:
                return dict(result='lost', t=t, t_settle=np.nan)
            ok = np.linalg.norm(b) < 2.5 and (s.n == 0 or getattr(s, 'fixed', False) or bool(np.all(s.q > -np.radians(1.5))))
            if not ok:
                t_unsettled = t
    settled = t_unsettled < t_end - 0.05
    return dict(result='caught' if settled else 'unsettled', t=t_end, ball=s.ball.copy(), q=s.q.copy(),
                t_settle=(t_unsettled - (t_touch or 0.0)) if settled else np.nan)


def throw_profile(v_rel=4.44, a_up=65.0, a_brake=65.0, jerk=6000.0, t_hold=0.02, t_settle=0.05):
    """Hand acceleration versus time (lab, +z up).  Returns a(t) callable, nominal release time
    (a crosses -g), hand velocity function samples."""
    t_acc = v_rel / a_up
    t_r1 = a_up / 8000.0                      # ramp from +a_up to 0
    t0 = t_settle
    t1 = t0 + t_acc
    t2 = t1 + t_r1
    t3 = t2 + t_hold
    t4 = t3 + a_brake / jerk

    def a(t):
        if t < t0:
            return 0.0
        if t < t1:
            return a_up
        if t < t2:
            return a_up * (1 - (t - t1) / t_r1)
        if t < t3:
            return 0.0
        if t < t4:
            return -jerk * (t - t3)
        return -a_brake
    t_rel = t3 + G / jerk
    return a, t_rel, t4


def throw(s: HandSim, tilt_deg=0.0, log=None, t_after=0.30, **prof):
    a_fn, t_rel, t4 = throw_profile(**prof)
    s.reset((0, 0, 0), q=0.0 if s.n else None)
    tilt = np.radians(tilt_deg)
    v_hand = 0.0
    z_hand = 0.0
    n = int((t_rel + t_after) / DT)
    imp_rocker = np.zeros(3)
    peak_rocker = 0.0
    out = None
    v_hand_rel = None
    for i in range(n):
        t = i * DT
        az = a_fn(t)
        if v_hand_rel is None and t >= t_rel:
            v_hand_rel = v_hand
        # tilt: hand axis tilted in x; gravity gets a lateral component in the hand frame
        s.step((G * np.sin(tilt), 0, az - G * (1 - np.cos(tilt))))
        v_hand += az * DT
        z_hand += v_hand * DT
        if s.n:
            fr = rocker_force_on_ball(s)
            if t > t_rel - 0.005:
                imp_rocker += fr * DT
                peak_rocker = max(peak_rocker, np.linalg.norm(fr))
        if log is not None and i % 10 == 0:
            log.append((t, s.ball.copy(), s.q.copy(), az, s.ball_v.copy(),
                        rocker_force_on_ball(s) if s.n else np.zeros(3)))
        if out is None and t > t_rel and s.data.ncon == 0 and s.ball[2] > 45:
            v_lab = s.ball_v + np.array([0, 0, v_hand])
            # equivalent velocity at the nominal release instant (ballistic back-propagation)
            v_eq = v_lab + np.array([0, 0, G * (t - t_rel)])
            out = dict(t_clear=t, v_eq=v_eq, v_hand_rel=v_hand_rel, dvz=v_eq[2] - v_hand_rel,
                       v_lat=np.hypot(v_eq[0], v_eq[1]), spin=s.data.qvel[-3:].copy())
            if log is None:
                break
    if out is None:
        out = dict(t_clear=None, dvz=np.nan, v_lat=np.nan, v_hand_rel=v_hand_rel, stuck=True,
                   ball=s.ball.copy())
    out.update(t_rel=t_rel, imp_rocker=imp_rocker, peak_rocker=peak_rocker, q_end=s.q.copy())
    return out


def shake(s: HandSim, seq, log=None):
    """empty hand: seq = list of (duration, (ax, ay, az)).  Returns max rocker excursion from open (deg)."""
    s.reset((0, 0, 3000.0))          # ball far away
    s.data.qvel[-6:] = 0
    worst = 0.0
    t = 0.0
    for dur, a in seq:
        for i in range(int(dur / DT)):
            # keep the ball parked far away
            s.data.qpos[-7:-4] = [0, 0, 3.0]
            s.data.qvel[-6:] = 0
            s.step(a)
            worst = max(worst, np.degrees(np.max(s.q + s.p.Q)))
            if log is not None and i % 20 == 0:
                log.append((t + i * DT, s.q.copy()))
        t += dur
    return worst
