#!/usr/bin/env python3
"""Demo monitor: watches /gazebo/model_states, records the Jackal trajectory, the minimum
distance to every cylinder (moving and static) and whether the goal (9,0) is reached.
Prints a summary and "[demo] RESULT: PASS|FAIL", then shuts the launch down."""
import math
import rospy
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import Float32MultiArray

GOAL = (9.0, 0.0)
CYL_R = 0.25           # cylinder radius in world.world
JACKAL_HALF_W = 0.215  # Jackal half width (0.43 m); a center distance below CYL_R+this is a contact
JACKAL_CIRC = 0.335    # circumscribed radius of the 0.508 x 0.43 m footprint

state = {"robot": None, "cyl": {}, "min_d": {}, "path_len": 0.0, "last": None,
         "plans": 0, "obs_msgs": 0, "max_obs": 0, "obs_hist": {}, "start_t": None, "goal_t": None}


def cb(msg):
    try:
        i = msg.name.index("jackal")
    except ValueError:
        return
    p = msg.pose[i].position
    r = (p.x, p.y)
    if state["last"] is not None:
        state["path_len"] += math.hypot(r[0] - state["last"][0], r[1] - state["last"][1])
    state["last"] = r
    state["robot"] = r
    for n, pose in zip(msg.name, msg.pose):
        if n.startswith("cylinder_"):
            c = (pose.position.x, pose.position.y)
            state["cyl"][n] = c
            d = math.hypot(r[0] - c[0], r[1] - c[1])
            if d < state["min_d"].get(n, (1e9,))[0]:
                state["min_d"][n] = (d, r, c)


def plan_cb(_):
    state["plans"] += 1
    if state["start_t"] is None:
        state["start_t"] = rospy.get_time()


def obs_cb(msg):
    # /obs_predict_pub: per tracked obstacle 25 predicted ellipses x 5 values (x, y, a, b, theta)
    n = len(msg.data) // (25 * 5)
    state["obs_msgs"] += 1
    state["max_obs"] = max(state["max_obs"], n)
    state["obs_hist"][n] = state["obs_hist"].get(n, 0) + 1


def main():
    rospy.init_node("demo_monitor")
    timeout = rospy.get_param("~timeout", 150.0)
    rospy.Subscriber("/gazebo/model_states", ModelStates, cb, queue_size=1)
    rospy.Subscriber("/obs_predict_pub", Float32MultiArray, obs_cb, queue_size=10)
    rospy.Subscriber("/local_plan", Float32MultiArray, plan_cb, queue_size=10)
    while not rospy.is_shutdown() and rospy.get_time() == 0:
        rospy.sleep(0.1)
    t0 = rospy.get_time()
    last_print = t0
    reached = False
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        now = rospy.get_time()
        r = state["robot"]
        if r is not None and now - last_print >= 5.0:
            last_print = now
            md = min((v[0] for v in state["min_d"].values()), default=float("nan"))
            rospy.loginfo("[demo] t=%.1fs robot=(%.2f, %.2f) plans=%d min_center_dist=%.3f",
                          now - t0, r[0], r[1], state["plans"], md)
        if r is not None and state["plans"] > 0 and math.hypot(r[0] - GOAL[0], r[1] - GOAL[1]) < 0.3:
            reached = True
            state["goal_t"] = now
            break
        if now - t0 > timeout:
            break
        rate.sleep()

    print("[demo] ---- summary ----", flush=True)
    r = state["robot"]
    print("[demo] final robot position: (%.3f, %.3f), goal (%.1f, %.1f)" % (r[0], r[1], GOAL[0], GOAL[1])
          if r else "[demo] robot never seen", flush=True)
    print("[demo] MPC plans published: %d, path length %.2f m" % (state["plans"], state["path_len"]), flush=True)
    if reached and state["start_t"] is not None:
        print("[demo] goal reached after %.1f s of sim time (from first plan)" % (state["goal_t"] - state["start_t"]),
              flush=True)
    print("[demo] obstacle predictions received: %d msgs, max tracked obstacles %d, histogram %s"
          % (state["obs_msgs"], state["max_obs"], dict(sorted(state["obs_hist"].items()))), flush=True)
    collisions = []
    for n in sorted(state["min_d"]):
        d, rp, cp = state["min_d"][n]
        clr = d - CYL_R - JACKAL_HALF_W
        tag = "COLLISION" if d < CYL_R + JACKAL_HALF_W else ("tight" if d < CYL_R + JACKAL_CIRC else "ok")
        if tag == "COLLISION":
            collisions.append(n)
        print("[demo] %s: min center dist %.3f m (clearance to side %.3f m) robot@(%.2f,%.2f) cyl@(%.2f,%.2f) %s"
              % (n, d, clr, rp[0], rp[1], cp[0], cp[1], tag), flush=True)
    ok = reached and not collisions and state["max_obs"] > 0
    print("[demo] goal_reached=%s collisions=%d" % (reached, len(collisions)), flush=True)
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"), flush=True)
    rospy.signal_shutdown("demo finished")


if __name__ == "__main__":
    main()
