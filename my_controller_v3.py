"""
ECE 470 Final Project -- Safe Slews
Student controller.  THIS IS THE ONLY FILE YOU SUBMIT.
Step 2: v2 (rest-to-rest trapezoidal slews + feedforward/PD tracking)
        + cone check of each slew (A5) + safe waypoints when a slew enters a cone.
"""
import numpy as np

from envelope.so3 import log_so3, exp_so3, rotation_between

GROUP = ["sliya2", "hmalur2", "jiarui26"]

TORQUE_FRAC = 0.80   # plan with only 80% of the torque; the rest is left for feedback
SPEED_FRAC = 0.90    # plan with at most 90% of omega_max
WN = 0.4             # natural frequency of the PD feedback (rad/s)
MARGIN = np.deg2rad(3.0)     # required clearance of a planned path from every cone
MAX_ANGLE = np.deg2rad(175)  # avoid slews close to pi, where log_so3 is ill-conditioned


def axis_angle(R, Rd):
    """Shortest rotation from R to Rd: unit body-frame axis u_hat and angle theta (Eq. 1.2)."""
    e = log_so3(R.T @ Rd)
    theta = np.linalg.norm(e)
    if theta < 1e-12:
        return np.array([0.0, 0.0, 1.0]), 0.0
    return e / theta, theta


def accel_and_speed(u_hat, I, tau_lim, omega_lim):
    """Cruise speed v and angular acceleration alpha available when turning about the fixed body axis u_hat (A3)."""
    Iu = I @ u_hat
    g = np.cross(u_hat, Iu)
    v = omega_lim
    for i in range(3):
        if abs(g[i]) > 1e-12:
            v = min(v, 0.8 * np.sqrt(tau_lim[i] / abs(g[i])))
    alpha = np.inf
    for i in range(3):
        if abs(Iu[i]) > 1e-12:
            alpha = min(alpha, (tau_lim[i] - v * v * abs(g[i])) / abs(Iu[i]))
    return v, max(alpha, 1e-6)


def plan_segment(R_start, R_end, t_start, mission):
    """Plan a trapezoidal speed profile from R_start to R_end (rest -> turn -> rest)."""
    I = np.asarray(mission["inertia"])
    tau_lim = TORQUE_FRAC * np.asarray(mission["tau_max"])
    omega_lim = SPEED_FRAC * mission["omega_max"]
    u_hat, theta = axis_angle(R_start, R_end)
    v, alpha = accel_and_speed(u_hat, I, tau_lim, omega_lim)
    if theta < v * v / alpha:  # if cannot reach cruise speed
        v = np.sqrt(theta * alpha)
        t_acc, t_cruise = v / alpha, 0.0
    else:
        t_acc = v / alpha
        t_cruise = (theta - v * v / alpha) / v
    return {"R_start": R_start, "u": u_hat, "theta": theta, "v": v, "alpha": alpha,
            "t0": t_start, "t_acc": t_acc, "t_cruise": t_cruise,
            "t_end": t_start + 2 * t_acc + t_cruise}


def reference(seg, t):
    """Planned angle turned, angular rate and angular acceleration at time t."""
    s = t - seg["t0"]
    a, v, ta, tc = seg["alpha"], seg["v"], seg["t_acc"], seg["t_cruise"]
    if s <= 0:
        return 0.0, 0.0, 0.0
    if s < ta:
        return 0.5 * a * s * s, a * s, a
    if s < ta + tc:
        return 0.5 * a * ta * ta + v * (s - ta), v, 0.0
    if s < 2 * ta + tc:
        r = 2 * ta + tc - s
        return seg["theta"] - 0.5 * a * r * r, a * r, -a
    return seg["theta"], 0.0, 0.0


def track(R, omega, R_ref, w_ref, wd_ref, I):
    """Feedforward + PD feedback.  Returns the body-frame torque tau."""
    kp, kd = WN ** 2, 2.0 * WN
    E = R.T @ R_ref
    e = log_so3(E)
    w_ref_b = E @ w_ref            # express the reference rate in the current body frame
    wd_ref_b = E @ wd_ref
    return I @ (wd_ref_b + kp * e + kd * (w_ref_b - omega)) + np.cross(omega, I @ omega)


# ---------------------------------------------------------------------------
# New in v3: cone handling
# ---------------------------------------------------------------------------

def point_clearance(d, mission):
    """Clearance (rad) of the world sensor direction d from the closest cone."""
    return min(np.arccos(np.clip(np.dot(c["axis"], d), -1, 1)) - c["half_angle"]
               for c in mission["cones"])


def path_checking(R_start, R_end, mission):
    """
    Smallest clearance (rad) from every cone along the shortest rotation R_start -> R_end (A5).
    The motion is a rotation about the fixed world axis k = R e/|e| by theta = |e|, so the
    sensor direction is d(phi) = k(k.d0) + (d0 - k(k.d0)) cos(phi) + (k x d0) sin(phi), and
    s.d(phi) = A + B cos(phi) + C sin(phi) is largest at phi* = atan2(C, B) or at an end point.
    """
    b = np.asarray(mission["sensor_axis"])
    e = log_so3(R_start.T @ R_end)
    theta = np.linalg.norm(e)
    d0 = R_start @ b
    if theta < 1e-9:
        return point_clearance(d0, mission)
    k = R_start @ e / theta                     # world-frame rotation axis (A5a)
    kd = k @ d0
    worst = np.inf
    for c in mission["cones"]:
        s = np.asarray(c["axis"])
        A = kd * (k @ s)
        B = s @ (d0 - kd * k)
        C = s @ np.cross(k, d0)
        phis = [0.0, theta]
        p = np.arctan2(C, B) % (2 * np.pi)
        if p <= theta:
            phis.append(p)
        cmax = max(A + B * np.cos(q) + C * np.sin(q) for q in phis)
        worst = min(worst, np.arccos(np.clip(cmax, -1, 1)) - c["half_angle"])
    return worst


def segment_time(R_start, R_end, mission):
    """Duration of the rest-to-rest slew R_start -> R_end planned by plan_segment."""
    seg = plan_segment(R_start, R_end, 0.0, mission)
    return seg["t_end"]


def safe(R_start, R_end, mission):
    """A slew is usable if it stays MARGIN away from every cone and is not close to pi."""
    _, theta = axis_angle(R_start, R_end)
    return theta < MAX_ANGLE and path_checking(R_start, R_end, mission) >= MARGIN


def candidate_directions(mission, n_sphere=400):
    """Sensor directions to try for waypoints: a uniform sphere grid plus rings hugging each cone."""
    dirs = []
    # Fibonacci sphere (deterministic)
    ga = np.pi * (3.0 - np.sqrt(5.0))
    for i in range(n_sphere):
        z = 1.0 - 2.0 * (i + 0.5) / n_sphere
        r = np.sqrt(1.0 - z * z)
        dirs.append(np.array([r * np.cos(ga * i), r * np.sin(ga * i), z]))
    # rings just outside each cone, where the fastest detours are
    for c in mission["cones"]:
        s = np.asarray(c["axis"])
        p = np.cross(s, [1.0, 0.0, 0.0])
        if np.linalg.norm(p) < 1e-6:
            p = np.cross(s, [0.0, 1.0, 0.0])
        p /= np.linalg.norm(p)
        q = np.cross(s, p)
        for extra in np.deg2rad([2.0, 6.0, 12.0]):
            a = c["half_angle"] + MARGIN + extra
            for phi in np.linspace(0, 2 * np.pi, 72, endpoint=False):
                dirs.append(np.cos(a) * s + np.sin(a) * (np.cos(phi) * p + np.sin(phi) * q))
    return [d for d in dirs if point_clearance(d, mission) >= MARGIN + np.deg2rad(1.0)]


def candidate_attitudes(R_start, R_end, mission):
    """Waypoint attitudes: point the sensor along each candidate direction, keeping the roll
    of either the start or the end attitude (minimal rotation of the sensor)."""
    b = np.asarray(mission["sensor_axis"])
    ds, de = R_start @ b, R_end @ b
    cands = []
    for w in candidate_directions(mission):
        cands.append(rotation_between(ds, w) @ R_start)
        cands.append(rotation_between(de, w) @ R_end)
    return cands


def find_waypoints(R_start, R_end, mission):
    """
    Intermediate attitudes [R_w1, ...] such that every slew of
    R_start -> R_w1 -> ... -> R_end is safe.  Empty if the direct slew is safe.
    Tries one waypoint first, then two; picks the plan with the shortest total time.
    """
    if safe(R_start, R_end, mission):
        return []
    cands = candidate_attitudes(R_start, R_end, mission)

    # times of the slews that are safe from the start / to the end
    from_start = {}
    to_end = {}
    for i, Rw in enumerate(cands):
        if safe(R_start, Rw, mission):
            from_start[i] = segment_time(R_start, Rw, mission)
        if safe(Rw, R_end, mission):
            to_end[i] = segment_time(Rw, R_end, mission)

    # one waypoint
    best, best_t = None, np.inf
    for i in from_start.keys() & to_end.keys():
        t = from_start[i] + to_end[i]
        if t < best_t:
            best, best_t = [cands[i]], t
    if best is not None:
        return best

    # two waypoints (needed e.g. with two cones): try the most promising pairs
    A = sorted(from_start, key=from_start.get)[:60]
    B = sorted(to_end, key=to_end.get)[:60]
    for i in A:
        for j in B:
            t = from_start[i] + to_end[j]
            if t >= best_t:
                continue
            if safe(cands[i], cands[j], mission):
                best, best_t = [cands[i], cands[j]], t + segment_time(cands[i], cands[j], mission)
    if best is not None:
        return best
    return []   # fallback: nothing found, fly the direct slew


def plan_leg(R_start, R_target, t_start, mission):
    """Plan one leg as a chain of rest-to-rest segments through safe waypoints."""
    poses = [R_start] + find_waypoints(R_start, R_target, mission) + [R_target]
    segs, t = [], t_start
    for Ra, Rb in zip(poses[:-1], poses[1:]):
        seg = plan_segment(Ra, Rb, t, mission)
        segs.append(seg)
        t = seg["t_end"]
    return segs


def compute_torque(state, mission, memory):
    t = state["t"]
    R = state["R"]
    omega = state["omega"]
    k = state["target_index"]
    I = np.asarray(mission["inertia"])

    if memory.get("leg") != k:
        memory["leg"] = k
        memory["segs"] = plan_leg(R, mission["targets"][k], t, mission)
    segs = memory["segs"]

    # current segment: the first one that has not ended yet (else hold the last one's end)
    seg = segs[-1]
    for s in segs:
        if t < s["t_end"]:
            seg = s
            break
    th, thd, thdd = reference(seg, t)
    R_ref = seg["R_start"] @ exp_so3(seg["u"] * th)
    return track(R, omega, R_ref, seg["u"] * thd, seg["u"] * thdd, I)
