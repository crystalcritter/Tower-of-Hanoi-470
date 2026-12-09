"""
ECE 470 Final Project -- Safe Slews
Student controller.  THIS IS THE ONLY FILE YOU SUBMIT.
Step 2: v2 (rest-to-rest trapezoidal slews + feedforward/PD tracking)
        + cone check of each slew (A5) + safe waypoints when a slew enters a cone.
"""
import numpy as np

from envelope.so3 import log_so3, exp_so3, rotation_between

GROUP = ["hmalur2", "jiarui26"]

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
    Iu = I @ u_hat #direction of motion is u hat,, it jus tmakes a matrix
    g = np.cross(u_hat, Iu) #gyroscopic torque: torque needed to keep w constant
    v = omega_lim #max speed of leg
    for i in range(3):
        if abs(g[i]) > 1e-12:
            v = min(v, 0.8 * np.sqrt(tau_lim[i] / abs(g[i]))) #velocity limit for breaking for all three links, we want it to be 80%  of torque
    alpha = np.inf #we just did infinity bc we need the min, any large number works
    for i in range(3):
        if abs(Iu[i]) > 1e-12:
            alpha = min(alpha, (tau_lim[i] - v * v * abs(g[i])) / abs(Iu[i])) #torque limit while breaking for all three links
    return v, max(alpha, 1e-6)


def plan_segment(R_start, R_end, t_start, mission):
    """Plan a trapezoidal speed profile from R_start to R_end (rest -> turn -> rest)."""
    I = np.asarray(mission["inertia"]) #given
    tau_lim = TORQUE_FRAC * np.asarray(mission["tau_max"]) #given
    omega_lim = SPEED_FRAC * mission["omega_max"] #given
    u_hat, theta = axis_angle(R_start, R_end) #find the axis of rotation and how much it turns
    v, alpha = accel_and_speed(u_hat, I, tau_lim, omega_lim) #find the acceleration and velocity along the axis
    if theta < v * v / alpha:  # if there is not enough time to reach the cruise speed
        v = np.sqrt(theta * alpha) #then the find the velocity
        t_acc, t_cruise = v / alpha, 0.0 #v = at so time acceleration = v/alpha, doesn't have time to cruise so t_cruise = 0
    else:
        t_acc = v / alpha
        t_cruise = (theta - v * v / alpha) / v #has time to cruise
    return {"R_start": R_start, "u": u_hat, "theta": theta, "v": v, "alpha": alpha,
            "t0": t_start, "t_acc": t_acc, "t_cruise": t_cruise,
            "t_end": t_start + 2 * t_acc + t_cruise} #returns beginning attitude, axis rotation, how much it rotates, v, alpha, start time, acceleration time, cruise time
        #end time (time it takes to start moving + 2*t_accel(acceleration and decceleration) + t_cruise


def reference(seg, t):
    """Planned angle turned, angular rate and angular acceleration at time t."""
    s = t - seg["t0"] #in plan_segment, which was earlier, you got all the info you need, stored in seg[]
        #reference turns it into actual numbers we use, offset for the actual starting time
    a, v, ta, tc = seg["alpha"], seg["v"], seg["t_acc"], seg["t_cruise"] #plan_segment
    if s <= 0:
        return 0.0, 0.0, 0.0 #hasn't started yet, theta = 0, a = 0, alpha = 0
    if s < ta:
        return 0.5 * a * s * s, a * s, a #accel
    if s < ta + tc:
        return 0.5 * a * ta * ta + v * (s - ta), v, 0.0 #cruise
    if s < 2 * ta + tc: #deccel
        r = 2 * ta + tc - s
        return seg["theta"] - 0.5 * a * r * r, a * r, -a
    return seg["theta"], 0.0, 0.0 #return theta(complete bc it's already turned), 0(stopped moving, no accel), 0


def track(R, omega, R_ref, w_ref, wd_ref, I):
    """Feedforward + PD feedback.  Returns the body-frame torque tau."""
    kp, kd = WN ** 2, 2.0 * WN #given formulas
    E = R.T @ R_ref #this is all the inverse attitude error formula in the manual
    e = log_so3(E)  #error vector in the REFERENCE BODY FRAME
    w_ref_b = E @ w_ref            # express the reference rate in the current body frame
    wd_ref_b = E @ wd_ref           
    return I @ (wd_ref_b + kp * e + kd * (w_ref_b - omega)) + np.cross(omega, I @ omega) #now omega and w_ref_b are in the same frame, so you can plug into controller
        #will return the torque bc you multiplied by I


# ---------------------------------------------------------------------------
# New in v3: cone handling
# ---------------------------------------------------------------------------

def point_clearance(d, mission):
    """Clearance (rad) of the world sensor direction d from the closest cone."""
    return min(np.arccos(np.clip(np.dot(c["axis"], d), -1, 1)) - c["half_angle"]
               for c in mission["cones"]) #clearance, given 


def path_checking(R_start, R_end, mission):
    """
    Smallest clearance (rad) from every cone along the shortest rotation R_start -> R_end (A5).
    The motion is a rotation about the fixed world axis k = R e/|e| by theta = |e|, so the
    sensor direction is d(phi) = k(k.d0) + (d0 - k(k.d0)) cos(phi) + (k x d0) sin(phi), and
    s.d(phi) = A + B cos(phi) + C sin(phi) is largest at phi* = atan2(C, B) or at an end point.
    """
    b = np.asarray(mission["sensor_axis"]) #get your sensor axis and reformat to array
    e = log_so3(R_start.T @ R_end) #find the error, beginning attitude and end attitude
    theta = np.linalg.norm(e) #find the angle it needs to turn
    d0 = R_start @ b #initial  direction the sensor is pointing
    if theta < 1e-9:
        return point_clearance(d0, mission) #if it doesn't need to turn, just return the current clearance
    k = R_start @ e / theta        # axis of rotation in the world frame (which is why you use R start times initial error)
    kd = k @ d0 #how much of the sensor is pointing along the axis of rotation
    worst = np.inf #max value
    for c in mission["cones"]: #go through every obstacle
        s = np.asarray(c["axis"])  #the direction of the cone's center
        A = kd * (k @ s) #what sensor vector part is already aligned with the direction
        B = s @ (d0 - kd * k)  #how much the cone direction line up with the sensor direction (that's why you use the error)
        C = s @ np.cross(k, d0) #how does the initial cone center line up with the direction we're going in
        phis = [0.0, theta] #our range of possible minimum clearance locations
        p = np.arctan2(C, B) % (2 * np.pi) #where the max angle is; aka where it's closes to the obstacle
        if p <= theta:
            phis.append(p) #if our calculated min clearance is within our angle range, we need to check it
        cmax = max(A + B * np.cos(q) + C * np.sin(q) for q in phis) #rodorigues formula basically gives you the clearance rotation(phi), we check it for bounds and any local maxes
        worst = min(worst, np.arccos(np.clip(cmax, -1, 1)) - c["half_angle"]) #closest clearance
    return worst


def segment_time(R_start, R_end, mission):
    """Duration of the rest-to-rest slew R_start -> R_end planned by plan_segment."""
    seg = plan_segment(R_start, R_end, 0.0, mission) #the time it takes no scaling
    return seg["t_end"]


def safe(R_start, R_end, mission):
    """A slew is usable if it stays MARGIN away from every cone and is not close to pi."""
    _, theta = axis_angle(R_start, R_end)
    return theta < MAX_ANGLE and path_checking(R_start, R_end, mission) >= MARGIN #it's safe if the angle it can possibly rotate is less than Max (given)
        #passes the margin


def candidate_directions(mission, n_sphere=400):
    """Sensor directions to try for waypoints: a uniform sphere grid plus rings hugging each cone."""
    dirs = []
    # Fibonacci sphere (deterministic)
    ga = np.pi * (3.0 - np.sqrt(5.0)) #basically you make space a giant sphere and these are just a bunch of angles along the sphere
    for i in range(n_sphere):
        z = 1.0 - 2.0 * (i + 0.5) / n_sphere #the heights going from bottom to tap of the sphere to test
        r = np.sqrt(1.0 - z * z) 
        dirs.append(np.array([r * np.cos(ga * i), r * np.sin(ga * i), z])) #direction to each sphere from sun
    # rings just outside each cone, where the fastest detours are
    for c in mission["cones"]:
        s = np.asarray(c["axis"])
        p = np.cross(s, [1.0, 0.0, 0.0]) #s,p,q are now like a regular coordinate system at each sphere
        if np.linalg.norm(p) < 1e-6:
            p = np.cross(s, [0.0, 1.0, 0.0])
        p /= np.linalg.norm(p)
        q = np.cross(s, p)
        for extra in np.deg2rad([2.0, 6.0, 12.0]):
            a = c["half_angle"] + MARGIN + extra #keeps the angles that are a little away from teh cone, nothing too close
            for phi in np.linspace(0, 2 * np.pi, 72, endpoint=False):
                dirs.append(np.cos(a) * s + np.sin(a) * (np.cos(phi) * p + np.sin(phi) * q)) #adds it to valiid points worth checking
    return [d for d in dirs if point_clearance(d, mission) >= MARGIN + np.deg2rad(1.0)] #return the direction vector if it mamkes the clearance


def candidate_attitudes(R_start, R_end, mission):
    """Waypoint attitudes: point the sensor along each candidate direction, keeping the roll
    of either the start or the end attitude (minimal rotation of the sensor)."""
    b = np.asarray(mission["sensor_axis"]) #get the sensor axes
    ds, de = R_start @ b, R_end @ b #starting direction, ending direction
    cands = []
    for w in candidate_directions(mission):
        cands.append(rotation_between(ds, w) @ R_start) #call the previous function, find possible points (spheres) between the starting aattitude and ending attitude
        cands.append(rotation_between(de, w) @ R_end)
    return cands #return potential candidate locations


def find_waypoints(R_start, R_end, mission): #now we're gonna get the fastest time
    """
    Intermediate attitudes [R_w1, ...] such that every slew of
    R_start -> R_w1 -> ... -> R_end is safe.  Empty if the direct slew is safe.
    Tries one waypoint first, then two; picks the plan with the shortest total time.
    """
    if safe(R_start, R_end, mission):
        return [] #if it's safe (enough clearance), then you dont' need a waypoint, go directlly
    cands = candidate_attitudes(R_start, R_end, mission) #find potential candidates if not

    # times of the slews that are safe from the start / to the end
    from_start = {}
    to_end = {}
    for i, Rw in enumerate(cands): #go through potential candidate intermediate locations
        if safe(R_start, Rw, mission):
            from_start[i] = segment_time(R_start, Rw, mission) #if the candidate intermediate location is safe, get the time and add it to potential time
        if safe(Rw, R_end, mission): 
            to_end[i] = segment_time(Rw, R_end, mission) #again, if it's safe get the ending time

    # one waypoint
    best, best_t = None, np.inf
    for i in from_start.keys() & to_end.keys():
        t = from_start[i] + to_end[i]
        if t < best_t:
            best, best_t = [cands[i]], t
    if best is not None:
        return best #check the starting to ending times, this will help you choose theshortest path to the next intermediate location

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
        return best #return the best time
    return []   # if you dont' find anything, just go normally the pre-planned direction


def plan_leg(R_start, R_target, t_start, mission):
    """Plan one leg as a chain of rest-to-rest segments through safe waypoints."""
    poses = [R_start] + find_waypoints(R_start, R_target, mission) + [R_target] #starting attitude + list of intermdiate waypoints (all their attitudes) + end attitude
    segs, t = [], t_start #get the times it takes
    for Ra, Rb in zip(poses[:-1], poses[1:]):
        seg = plan_segment(Ra, Rb, t, mission) #returns all the planned w,v,a,tstart, tend, etc from the earlier function
        segs.append(seg)
        t = seg["t_end"] #end time
    return segs #return the list of segments (which has all the details)


def compute_torque(state, mission, memory):
    t = state["t"] #current time
    R = state["R"] #current attitude
    omega = state["omega"] #current omega
    k = state["target_index"] #whatever target we're going to
    I = np.asarray(mission["inertia"]) #constant inertia

    if memory.get("leg") != k: #check if it's actually going to the next target
        memory["leg"] = k #the leg is just which segment of the trip, leg 1 is to target 1, leg 2 is 1 to 2, leg 3 is 2 to 3
        memory["segs"] = plan_leg(R, mission["targets"][k], t, mission) #return the list of segments the leg goes through to the next target
    segs = memory["segs"] #list of segments

    # current segment: the first one that has not ended yet (else hold the last one's end)
    seg = segs[-1]
    for s in segs:
        if t < s["t_end"]: #if this segment's time is less than the previous total time
            seg = s #new shortest path, use this
            break
    th, thd, thdd = reference(seg, t) #returns theta, womega, alpha
    R_ref = seg["R_start"] @ exp_so3(seg["u"] * th) #updated attitude
    return track(R, omega, R_ref, seg["u"] * thd, seg["u"] * thdd, I) #returns the torque based on this attitude, the attitude referenced, w, segment, inertia
