"""
ECE 470 Final Project -- Safe Slews
Student controller.  THIS IS THE ONLY FILE YOU SUBMIT.
Step 1: rest-to-rest trapezoidal slews + feedforward/PD tracking (no cone handling yet).
"""
import numpy as np

from envelope.so3 import log_so3, exp_so3

GROUP = ["sliya2", "hmalur2", "jiarui26"]

TORQUE_FRAC = 0.80   # plan with only 80% of the torque; the rest is left for feedback
SPEED_FRAC = 0.90    # plan with at most 90% of omega_max
WN = 0.4             # natural frequency of the PD feedback (rad/s)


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
    if theta < v * v / alpha: # if cannot reach cruise speed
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


def compute_torque(state, mission, memory):
    t = state["t"]
    R = state["R"]
    omega = state["omega"]
    k = state["target_index"]
    I = mission["inertia"]
    
    if memory.get("leg") != k:
        memory["leg"] = k
        memory["seg"] = plan_segment(R, mission["targets"][k], t, mission)
    seg = memory["seg"]
    th, thd, thdd = reference(seg, t)
    R_ref = seg["R_start"] @ exp_so3(seg["u"] * th)
    return track(R, omega, R_ref, seg["u"] * thd, seg["u"] * thdd, I)
