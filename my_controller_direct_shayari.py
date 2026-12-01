"""
ECE 470 Final Project -- Safe Slews
Student controller.  THIS IS THE ONLY FILE YOU SUBMIT.

You may import numpy, the Python standard library, envelope.so3, and the
Modern Robotics library (modern_robotics).  Put any helper functions you
need in this file.
"""
import numpy as np

from envelope.so3 import log_so3  # also available: hat, vee, exp_so3, Rx, Ry, Rz, ...

GROUP = ["sliya2", "hmalur2", "jiarui26"]      # NetIDs of the members of your group


def compute_torque(state, mission, memory):
    """
    Return the body-frame torque to apply for the next control period.

    Inputs
    ------
    state : dict (a fresh copy every call)
        "t"            float     time (s)
        "R"            (3, 3)    attitude: maps body to world coordinates
        "omega"        (3,)      body angular velocity (rad/s)
        "target_index" int       index of the target currently being acquired
        "dwell"        float     time the acquisition tolerances have held (s)
        "n_targets"    int       number of targets in the mission
        "step"         int       control-step counter (0 on the first call)

    mission : dict (the complete mission, known from the first call)
        "inertia" (3,3), "tau_max" (3,), "omega_max", "sensor_axis" (3,),
        "cones" [{"name", "axis" (3,), "half_angle"}], "R0" (3,3),
        "targets" [ (3,3), ... ], "tol_angle", "tol_rate", "dwell_time",
        "T_max", "T_ref", "dt" (control period), "name", "family".
        See envelope/missions.py for units.

    memory : dict
        Your controller's memory between calls.  This function is called
        afresh every control period; anything you need to remember from one
        call to the next (a plan made at the first call, the time a leg
        started, an integrator state, ...) goes in this dictionary.  Modify it
        in place, e.g.  memory["plan"] = ...  ; you get the same dictionary
        back on the next call.  It is emptied at the start of every mission.
        A controller that needs no memory (like this one) ignores it.  Do not
        use global variables instead: missions run one after another in the
        same Python process.

    Returns
    -------
    tau : (3,) array      body-frame torque (N m).  Each component is clipped
                          by the simulator to [-tau_max[i], tau_max[i]].

    The baseline below is a plain PD law on the attitude error.  It ignores
    the forbidden cones and the speed limit, and it is slow.  Replace it.
    """
    R = state["R"]
    omega = state["omega"]
    k = state["target_index"]
    Rd = mission["targets"][k]
    I = mission["inertia"]

    torque_lim = 0.80
    speed_lim = 0.90


    # attitude error as a rotation vector in the body frame: R exp([e]) = Rd
    def axis_angle(R, Rd):
        e = log_so3(R.T @ Rd) #diff between R and Rd as a 3D vector. log function ensures that shortest rotation will be used (equation 1.2)
        theta = np.linalg.norm(e) 
        if theta < 1e-12:    #exits function if R = Rd so no division by zero
            return np.array([0.0, 0.0, 1.0]), 0.0
        u_hat = e/theta
        return u_hat, theta

    def accel_and_speed(u_hat, I, tau_lim, omega_lim):  #calculates speed (v) and angular acceleration (alpha) while spinning around fixed body axis (u_hat). A3 derivation.
        tau_lim = torque_lim * np.asarray(mission["tau_max"])     #80% of torque
        omega_lim = speed_lim * mission["omega_max"]    #90% of angular velocity
        Iu = I @ u_hat  #angular momentum per rad/s
        g = np.cross(u_hat, Iu)     #gyroscopic torque
        v = omega_lim
        for i in range(3):  #3 for x, y, and z axis
            if abs(g[i]) > 1e-12:
                v = min(v, 0.8 * np.sqrt(tau_lim[i] / abs(g[i]))) #caps speed at 64% so there's torque leftover to brake
        alpha = np.inf
        for i in range(3):
            if abs(Iu[i]) > 1e-12:
                alpha = min(alpha, (tau_lim[i] - v * v * abs(g[i])) / abs(Iu[i]))   #max angular acceleration
        return v, max(alpha, 1e-6)

#If angle is big enough: To speed up from 0 to v (max speed) at alpha, then travel across angle v^2/2*alpha. Same thing to slow back down, so 2*(v^2/2*alpha) is theta_min = v^2/alpha
#If angle is small: if delta_theta = theta/2 for equation (v_max)^2 = 2*alpha*delta_theta, then v_max = sqrt(theta*alpha)
    def _profile(theta, v, alpha):
        if theta >= v * v / alpha:  #checks if theta is large enough to reach full speed and stop in time
            t_acc = v/alpha     #time needed to accelerate/decelerate from 0 to v
            t_cruise = (theta - v*v/alpha)/v    #time spent cruising at full speed (no accel/deceleration); numerator is angle between acceleration and deceleration
            return t_acc, t_cruise, v
        else:
            v_max = np.sqrt(theta * alpha) #if angle is too small to reach max v, then accelerate halfway then brake for the second half of angle
            t_acc = v_max/alpha
        return t_acc, 0.0, v_max    #0.0 because no cruise time --> immediate braking post acceleration
    
    # naive PD gains (natural frequency 0.04 rad/s, critically damped)
    wn = 0.04
    kp, kd = wn ** 2, 2.0 * wn
    tau = I @ (kp * e - kd * omega)

    return tau
