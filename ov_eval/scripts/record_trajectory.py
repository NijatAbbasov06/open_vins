#!/usr/bin/python3
# Deliberately NOT /usr/bin/env python3. ROS2 Jazzy builds rclpy's C extension
# against the system interpreter only -- it ships
# _rclpy_pybind11.cpython-312-x86_64-linux-gnu.so and nothing else. If anaconda
# is on PATH, `env python3` finds its 3.11, which looks for a cpython-311 .so
# that does not exist and dies with ModuleNotFoundError.
"""Record an estimator's trajectory into ov_eval's text format.

This is a ROS2 replacement for ov_eval's `pose_to_file` node. Upstream only
builds that node under ROS1 -- in cmake/ROS2.cmake lines 64-67 both it and
live_align_trajectory are commented out, and src/utils/Recorder.h includes
<ros/ros.h> -- so on ROS2 there is nothing that writes a file `error_singlerun`
can read.

Do not try to use state_estimate.txt (save_total_state:=true) for this. That is
a calibration dump: it writes the quaternion *before* the position and appends
velocity, biases, intrinsics and extrinsics. Because it also has >20
space-separated columns it walks straight into the covariance branch of
ov_eval's Loader and gets parsed without any error at all, silently reporting
the quaternion as your position.

Output format, matching Recorder.h line 74 exactly:

    # timestamp(s) tx ty tz qx qy qz qw Pr11 Pr12 Pr13 Pr22 Pr23 Pr33 Pt11 Pt12 Pt13 Pt22 Pt23 Pt33

Note the ordering trap: the pose is position-then-quaternion, but the two
covariance blocks are rotation-then-translation. ROS lays its 6x6 out the other
way round (position first), so the blocks have to be swapped on the way out --
get it backwards and NEES silently reports orientation consistency as position
consistency.
"""

import argparse
import os
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry

HEADER = ("# timestamp(s) tx ty tz qx qy qz qw "
          "Pr11 Pr12 Pr13 Pr22 Pr23 Pr33 Pt11 Pt12 Pt13 Pt22 Pt23 Pt33")

# Flat indices into the row-major 6x6 ROS covariance, which is ordered
# (x, y, z, rot_x, rot_y, rot_z). Upper triangle of each 3x3 block.
IDX_ROT = (21, 22, 23, 28, 29, 35)   # cov[3:6, 3:6] -> (3,3) (3,4) (3,5) (4,4) (4,5) (5,5)
IDX_POS = (0, 1, 2, 7, 8, 14)        # cov[0:3, 0:3] -> (0,0) (0,1) (0,2) (1,1) (1,2) (2,2)

MSG_TYPES = {
    "PoseWithCovarianceStamped": PoseWithCovarianceStamped,
    "PoseStamped": PoseStamped,
    "TransformStamped": TransformStamped,
    "Odometry": Odometry,
}


def next_run_path(directory):
    """Pick runN.txt with the lowest free N, so repeated runs accumulate.

    error_comparison averages every *.txt it finds in a dataset folder, so
    keeping old runs is the intended behaviour -- overwriting would throw away
    samples it wants.
    """
    n = 1
    while os.path.exists(os.path.join(directory, "run%d.txt" % n)):
        n += 1
    return os.path.join(directory, "run%d.txt" % n)


class Recorder(Node):

    def __init__(self, topic, msg_type, outfile):
        super().__init__("record_trajectory")
        self.outfile = outfile
        self.count = 0
        self.file = open(outfile, "w")
        self.file.write(HEADER + "\n")
        # Depth 1000: the publisher side is only depth 2 (ROS2Visualizer.cpp:48),
        # so a subscriber that stalls will drop poses with no warning at all.
        self.sub = self.create_subscription(
            msg_type, topic, self.callback, 1000)
        self.get_logger().info("recording %s -> %s" % (topic, outfile))

    def callback(self, msg):
        stamp = msg.header.stamp
        t = stamp.sec + 1e-9 * stamp.nanosec

        cov = None
        if isinstance(msg, PoseWithCovarianceStamped):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            cov = msg.pose.covariance
        elif isinstance(msg, Odometry):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            cov = msg.pose.covariance
        elif isinstance(msg, PoseStamped):
            p, q = msg.pose.position, msg.pose.orientation
        else:  # TransformStamped
            p, q = msg.transform.translation, msg.transform.rotation

        # Precisions copied from Recorder.h lines 158-172 so the files are
        # byte-comparable with ones produced by the ROS1 node.
        row = "%.5f %.6f %.6f %.6f %.6f %.6f %.6f %.6f" % (
            t, p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if cov is not None:
            # Rotation block first, then translation -- opposite of ROS order.
            row += "".join(" %.10f" % cov[i] for i in IDX_ROT)
            row += "".join(" %.10f" % cov[i] for i in IDX_POS)
        self.file.write(row + "\n")
        self.file.flush()

        self.count += 1
        if self.count % 100 == 0:
            self.get_logger().info("%d poses (t=%.2f)" % (self.count, t))

    def close(self):
        self.file.close()
        print("\nwrote %d poses to %s" % (self.count, self.outfile))
        if self.count == 0:
            print("NOTHING RECORDED -- check the topic name with "
                  "'ros2 topic list', and note OpenVINS only publishes once "
                  "the filter has initialised.")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topic", default="/ov_msckf/poseimu")
    ap.add_argument("--type", default="PoseWithCovarianceStamped",
                    choices=sorted(MSG_TYPES))
    ap.add_argument("--algo", default="open_vins",
                    help="algorithm folder name, e.g. open_vins_caevl")
    ap.add_argument("--dataset", default="MH_01_easy",
                    help="must match the groundtruth filename stem")
    ap.add_argument("--results",
                    default=os.path.expanduser("~/workspace/catkin_ws_ov/results"),
                    help="root holding truth/ and algorithms/")
    ap.add_argument("--output", default=None,
                    help="explicit output path, bypassing the folder layout")
    args = ap.parse_args()

    if args.output:
        outfile = os.path.abspath(os.path.expanduser(args.output))
        os.makedirs(os.path.dirname(outfile), exist_ok=True)
    else:
        directory = os.path.join(args.results, "algorithms", args.algo, args.dataset)
        os.makedirs(directory, exist_ok=True)
        outfile = next_run_path(directory)

    rclpy.init()
    node = Recorder(args.topic, MSG_TYPES[args.type], outfile)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
