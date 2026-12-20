#!/usr/bin/env python3
"""Record robot vs operator (Polhemus) wrist/elbow positions while the bag plays.

Samples TF at a fixed rate: robot frames human/<side>_arm_frame7 (wrist) and
human/<side>_arm_frame3 (elbow) against the Polhemus stations used as targets by the
functional-anthropomorphism controllers. Also records the joint commands that the
remapper sends to the real robot (/leftarm, /rightarm position_controller/command, deg).
Stops when the file named by ~done_flag exists, then prints statistics and the result line.
"""
import csv
import math
import os
import sys

import numpy as np
import rospy
import tf2_ros
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARMS = {
    "left": {"wrist": "polhemus_station_3", "elbow": "polhemus_station_2"},
    "right": {"wrist": "polhemus_station_5", "elbow": "polhemus_station_4"},
}
WRIST_MEDIAN_MAX = 0.05   # m, pass criterion fixed before the first run
COVERAGE_MIN = 0.9        # fraction of the bag duration with valid samples


def pos(tfb, parent, child):
    t = tfb.lookup_transform(parent, child, rospy.Time(0)).transform.translation
    return np.array([t.x, t.y, t.z])


class Recorder:
    def __init__(self):
        self.out_dir = rospy.get_param("~out_dir")
        self.done_flag = rospy.get_param("~done_flag")
        self.bag_duration = rospy.get_param("~bag_duration", 48.0)
        self.rate = rospy.get_param("~rate", 50.0)
        self.tfb = tf2_ros.Buffer(cache_time=rospy.Duration(30))
        self.listener = tf2_ros.TransformListener(self.tfb)
        self.rows = []
        self.cmds = {"left": [], "right": []}
        self.js_count = {"left": 0, "right": 0}
        rospy.Subscriber("/leftarm/position_controller/command", Float64MultiArray,
                         self.cmd_cb, "left")
        rospy.Subscriber("/rightarm/position_controller/command", Float64MultiArray,
                         self.cmd_cb, "right")
        rospy.Subscriber("/moa_left/joint_states", JointState, self.js_cb, "left")
        rospy.Subscriber("/moa_right/joint_states", JointState, self.js_cb, "right")

    def cmd_cb(self, msg, side):
        self.cmds[side].append([rospy.get_time()] + list(msg.data))

    def js_cb(self, _msg, side):
        self.js_count[side] += 1

    def sample(self):
        row = {"t": rospy.get_time()}
        for side, st in ARMS.items():
            try:
                row[side + "_rw"] = pos(self.tfb, "map", "human/%s_arm_frame7" % side)
                row[side + "_re"] = pos(self.tfb, "map", "human/%s_arm_frame3" % side)
                row[side + "_hw"] = pos(self.tfb, "map", st["wrist"])
                row[side + "_he"] = pos(self.tfb, "map", st["elbow"])
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                return None
        return row

    def run(self):
        r = rospy.Rate(self.rate)
        while not rospy.is_shutdown() and not os.path.exists(self.done_flag):
            row = self.sample()
            if row is not None:
                self.rows.append(row)
            r.sleep()
        return self.report()

    def report(self):
        n = len(self.rows)
        print("[eval] samples: %d at %.0f Hz; joint_states msgs left=%d right=%d"
              % (n, self.rate, self.js_count["left"], self.js_count["right"]))
        if n < 10:
            print("[demo] RESULT: FAIL (no TF samples: pipeline did not run)")
            return 1
        t = np.array([row["t"] for row in self.rows])
        span = t[-1] - t[0]
        coverage = min(1.0, span / self.bag_duration)
        self.write_csv()
        ok = coverage >= COVERAGE_MIN
        print("[eval] sampled span %.1f s of %.1f s bag (coverage %.2f)"
              % (span, self.bag_duration, coverage))
        for side in ARMS:
            hw = np.array([row[side + "_hw"] for row in self.rows])
            rw = np.array([row[side + "_rw"] for row in self.rows])
            he = np.array([row[side + "_he"] for row in self.rows])
            re_ = np.array([row[side + "_re"] for row in self.rows])
            werr = np.linalg.norm(hw - rw, axis=1)
            eerr = np.linalg.norm(he - re_, axis=1)
            # moving parts only: skip the first 2 s (controllers converging from zero pose)
            m = t - t[0] > 2.0
            dt = np.diff(t[m])
            good = dt > 1e-3
            v_robot = np.linalg.norm(np.diff(rw[m], axis=0), axis=1)[good] / dt[good]
            v_human = np.linalg.norm(np.diff(hw[m], axis=0), axis=1)[good] / dt[good]
            k = 5  # 0.1 s smoothing window at 50 Hz
            ker = np.ones(k) / k
            v_robot_s = np.convolve(v_robot, ker, mode="valid")
            v_human_s = np.convolve(v_human, ker, mode="valid")
            print("[eval] %-5s wrist err: median %.3f m, mean %.3f m, p95 %.3f m, max %.3f m"
                  % (side, np.median(werr[m]), werr[m].mean(), np.percentile(werr[m], 95),
                     werr[m].max()))
            print("[eval] %-5s elbow err: median %.3f m, mean %.3f m, p95 %.3f m"
                  % (side, np.median(eerr[m]), eerr[m].mean(), np.percentile(eerr[m], 95)))
            print("[eval] %-5s wrist path: robot %.3f m, operator %.3f m; peak speed (0.1 s avg)"
                  " robot %.3f m/s, operator %.3f m/s"
                  % (side, np.sum(np.linalg.norm(np.diff(rw[m], axis=0), axis=1)),
                     np.sum(np.linalg.norm(np.diff(hw[m], axis=0), axis=1)),
                     v_robot_s.max(), v_human_s.max()))
            # frozen robot: over 1 s windows the operator wrist moved > 2 cm but the robot < 2 mm
            w = int(self.rate)
            dr = np.linalg.norm(rw[m][w:] - rw[m][:-w], axis=1)
            dh = np.linalg.norm(hw[m][w:] - hw[m][:-w], axis=1)
            moving = dh > 0.02
            frozen = moving & (dr < 0.002)
            print("[eval] %-5s operator-moving 1 s windows: %d, robot frozen in %d (%.0f%%)"
                  % (side, moving.sum(), frozen.sum(), 100.0 * frozen.sum() / max(1, moving.sum())))
            cmds = np.array(self.cmds[side]) if self.cmds[side] else np.zeros((0, 6))
            if len(cmds) > 2:
                ct = cmds[:, 0]
                cm = ct - ct[0] > 2.0
                cdt = np.diff(ct[cm])
                cg = cdt > 1e-3
                rates = np.abs(np.diff(cmds[cm, 1:], axis=0))[cg] / cdt[cg, None]
                rates_s = np.array([np.convolve(rates[:, j], ker, mode="valid")
                                    for j in range(rates.shape[1])]).T
                print("[eval] %-5s robot commands: %d msgs; range (deg) %s; peak rate (deg/s, 0.1 s avg) %s"
                      % (side, len(cmds),
                         " ".join("[%.0f,%.0f]" % (cmds[:, j].min(), cmds[:, j].max())
                                  for j in range(1, cmds.shape[1])),
                         " ".join("%.0f" % x for x in rates_s.max(axis=0))))
            med = float(np.median(werr[m]))
            side_ok = med <= WRIST_MEDIAN_MAX and math.isfinite(med)
            print("[eval] %-5s criterion wrist median err <= %.3f m: %s"
                  % (side, WRIST_MEDIAN_MAX, "PASS" if side_ok else "FAIL"))
            ok = ok and side_ok
        print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
        return 0 if ok else 1

    def write_csv(self):
        path = os.path.join(self.out_dir, "tracking.csv")
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            keys = [k for k in self.rows[0] if k != "t"]
            w.writerow(["t"] + ["%s_%s" % (k, a) for k in keys for a in "xyz"])
            for row in self.rows:
                w.writerow([row["t"]] + [v for k in keys for v in row[k]])
        print("[eval] samples written to %s" % path)


if __name__ == "__main__":
    rospy.init_node("osrr_tracking_eval")
    sys.exit(Recorder().run())
