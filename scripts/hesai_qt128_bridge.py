#!/usr/bin/env python3
# Bridge between the p-steer rig (Hesai QT128 + Xsens) and FAST-LIO (ROS 2). Lives in
# FAST_LIO/scripts and is started by launch/mapping_hesai_qt128.launch.py.
# ROS 2 port of the ROS1 bridge on the `main` branch; the processing is unchanged.
#
# Input side (FAST-LIO has no Hesai type):
#   /hesai/points -> /hesai/points_lio
#     QT128 cloud (x/y/z/intensity f32, ring u16, timestamp f64 ABSOLUTE seconds,
#     header = scan start) re-packed as FAST-LIO velodyne points: x/y/z/intensity/
#     time f32 + ring u16, time = seconds since the header stamp. Cropped to a
#     +/-BOX m box and sorted by time.
#   /imu/data -> /imu/data_lio
#     The Xsens driver stamps samples on receive, in bursts of ~5 stamped
#     microseconds apart every ~12 ms. Re-stamped causally as
#       t_new = max(t_raw - BURST_SPAN, t_prev + 1 / IMU_RATE).
#     Gaps > GAP (e.g. rosbag-record buffer overflows) are filled with synthetic
#     samples: constant angular velocity from the Xsens orientation change across
#     the gap, acceleration interpolated. Without this FAST-LIO mis-registers the
#     next scan by ~4 deg of tilt and never recovers. Live it only fires on real gaps.
#   Both inputs are subscribed best effort, so any driver QoS (reliable or best
#   effort) connects.
#
# Output side:
#   FAST-LIO /Odometry (camera_init -> body, body = IMU frame, camera_init = IMU
#   frame at start, NOT gravity-aligned) -> /lio_odom + odom->base_link TF:
#     T_odom_base = R_align * T_init_imu * inv(T_base_imu)
#   R_align rotates the gravity measured before the first pose onto +z; T_base_imu
#   is base_link->imu from the robot's static TF.
#   FAST-LIO has no loop closure, so map == odom: an identity map->odom static TF
#   is published (same map->odom->base_link tree GLIM produced), and /lio_pose
#   carries base_link in map as a PoseStamped (stand-in for /glim_ros/pose, which
#   was the IMU pose in map).
import array
import copy
import math

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2, PointField
import tf2_ros

LIO_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name="time", offset=16, datatype=PointField.FLOAT32, count=1),
    PointField(name="ring", offset=20, datatype=PointField.UINT16, count=1),
]
LIO_DTYPE = np.dtype({"names": ["x", "y", "z", "intensity", "time", "ring"],
                      "formats": ["<f4", "<f4", "<f4", "<f4", "<f4", "<u2"],
                      "offsets": [0, 4, 8, 12, 16, 20], "itemsize": 24})
IN_TYPES = {PointField.FLOAT32: "<f4", PointField.FLOAT64: "<f8",
            PointField.UINT16: "<u2", PointField.UINT8: "u1"}


# ------------------------------------------------------------- time helpers
# Same arithmetic as rospy's Time.to_sec() / Time.from_sec().
def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(t):
    sec = int(math.floor(t))
    nsec = int((t - sec) * 1e9)
    return TimeMsg(sec=sec, nanosec=nsec)


# ------------------------------------------------------- quaternion helpers
# numpy versions of the tf.transformations functions the ROS1 bridge used
# (quaternions as [x, y, z, w]); same formulas, so results match ROS1.
_EPS = np.finfo(float).eps * 4.0


def quaternion_matrix(quaternion):
    q = np.array(quaternion[:4], dtype=np.float64, copy=True)
    nq = np.dot(q, q)
    if nq < _EPS:
        return np.identity(4)
    q *= math.sqrt(2.0 / nq)
    q = np.outer(q, q)
    return np.array((
        (1.0 - q[1, 1] - q[2, 2], q[0, 1] - q[2, 3], q[0, 2] + q[1, 3], 0.0),
        (q[0, 1] + q[2, 3], 1.0 - q[0, 0] - q[2, 2], q[1, 2] - q[0, 3], 0.0),
        (q[0, 2] - q[1, 3], q[1, 2] + q[0, 3], 1.0 - q[0, 0] - q[1, 1], 0.0),
        (0.0, 0.0, 0.0, 1.0)), dtype=np.float64)


def quaternion_from_matrix(matrix):
    q = np.empty((4,), dtype=np.float64)
    M = np.asarray(matrix, dtype=np.float64)[:4, :4]
    t = np.trace(M)
    if t > M[3, 3]:
        q[3] = t
        q[2] = M[1, 0] - M[0, 1]
        q[1] = M[0, 2] - M[2, 0]
        q[0] = M[2, 1] - M[1, 2]
    else:
        i, j, k = 0, 1, 2
        if M[1, 1] > M[0, 0]:
            i, j, k = 1, 2, 0
        if M[2, 2] > M[i, i]:
            i, j, k = 2, 0, 1
        t = M[i, i] - (M[j, j] + M[k, k]) + M[3, 3]
        q[i] = t
        q[j] = M[i, j] + M[j, i]
        q[k] = M[k, i] + M[i, k]
        q[3] = M[k, j] - M[j, k]
    q *= 0.5 / math.sqrt(t * M[3, 3])
    return q


def quaternion_multiply(quaternion1, quaternion0):
    x0, y0, z0, w0 = quaternion0
    x1, y1, z1, w1 = quaternion1
    return np.array((
        x1 * w0 + y1 * z0 - z1 * y0 + w1 * x0,
        -x1 * z0 + y1 * w0 + z1 * x0 + w1 * y0,
        x1 * y0 - y1 * x0 + z1 * w0 + w1 * z0,
        -x1 * x0 - y1 * y0 - z1 * z0 + w1 * w0), dtype=np.float64)


def quaternion_inverse(quaternion):
    q = np.array(quaternion[:4], dtype=np.float64, copy=True)
    np.negative(q[:3], q[:3])
    return q / np.dot(q, q)


def pose_to_mat(t, q):
    m = quaternion_matrix([q.x, q.y, q.z, q.w])
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def align_up(acc):
    # Smallest rotation taking the measured up direction onto +z.
    a = acc / np.linalg.norm(acc)
    z = np.array([0.0, 0.0, 1.0])
    v, c = np.cross(a, z), float(a @ z)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    m = np.eye(4)
    m[:3, :3] = np.eye(3) + vx + vx @ vx / (1.0 + c)
    return m


def to_uint8_array(buf):
    # Assigning bytes to PointCloud2.data copies byte by byte in Python; an
    # array.array('B') is taken as is (same trick as sensor_msgs_py).
    a = array.array("B")
    a.frombytes(buf)
    return a


class Bridge(Node):
    def __init__(self):
        super().__init__("hesai_qt128_bridge")
        self.box = self.declare_parameter("crop_box", 60.0).value
        self.imu_rate = self.declare_parameter("imu_rate", 400.0).value
        self.burst_span = self.declare_parameter("imu_burst_span", 0.012).value
        self.gap = self.declare_parameter("imu_gap", 0.05).value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.imu_frame = self.declare_parameter("imu_frame", "imu").value

        self.in_dtype = None
        self.last_stamp = None
        self.prev_imu = None
        self.init_acc = []
        self.R_align = None
        self.T_imu_base = None

        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.br = tf2_ros.TransformBroadcaster(self)
        self.static_br = tf2_ros.StaticTransformBroadcaster(self)
        if self.map_frame:
            ident = TransformStamped()
            ident.header.stamp = self.get_clock().now().to_msg()
            ident.header.frame_id = self.map_frame
            ident.child_frame_id = self.odom_frame
            ident.transform.rotation.w = 1.0
            self.static_br.sendTransform(ident)

        def reliable(depth):
            return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                              reliability=ReliabilityPolicy.RELIABLE)

        def best_effort(depth):
            return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                              reliability=ReliabilityPolicy.BEST_EFFORT)

        self.pose_pub = self.create_publisher(PoseStamped, "/lio_pose", reliable(50))
        self.cloud_pub = self.create_publisher(PointCloud2, "/hesai/points_lio", reliable(10))
        self.imu_pub = self.create_publisher(Imu, "/imu/data_lio", reliable(2000))
        self.odom_pub = self.create_publisher(Odometry, "/lio_odom", reliable(50))
        self.create_subscription(PointCloud2, "/hesai/points", self.cloud_cb, best_effort(10))
        self.create_subscription(Imu, "/imu/data", self.imu_cb, best_effort(2000))
        self.create_subscription(Odometry, "/Odometry", self.odom_cb, reliable(50))

    # ---------------------------------------------------------------- LiDAR in
    def cloud_cb(self, msg):
        if self.in_dtype is None:
            f = {x.name: x for x in msg.fields}
            names = ["x", "y", "z", "intensity", "ring", "timestamp"]
            self.in_dtype = np.dtype({"names": names,
                                      "formats": [IN_TYPES[f[n].datatype] for n in names],
                                      "offsets": [f[n].offset for n in names],
                                      "itemsize": msg.point_step})
        pts = np.frombuffer(msg.data, dtype=self.in_dtype, count=msg.width * msg.height)
        xyz = np.stack([pts["x"], pts["y"], pts["z"]], axis=1)
        keep = (np.isfinite(xyz).all(axis=1) & (np.abs(xyz).sum(axis=1) > 0)
                & (np.abs(xyz) <= self.box).all(axis=1))
        pts = pts[keep]
        t = (pts["timestamp"] - stamp_to_sec(msg.header.stamp)).astype(np.float32)
        order = np.argsort(t, kind="stable")

        out = np.empty(len(pts), dtype=LIO_DTYPE)
        for n in ("x", "y", "z", "intensity", "ring"):
            out[n] = pts[n][order]
        out["time"] = t[order]

        o = PointCloud2()
        o.header = msg.header
        o.height, o.width = 1, len(out)
        o.fields = LIO_FIELDS
        o.is_bigendian = False
        o.point_step = LIO_DTYPE.itemsize
        o.row_step = o.point_step * o.width
        o.is_dense = True
        o.data = to_uint8_array(out.tobytes())
        self.cloud_pub.publish(o)

    # ------------------------------------------------------------------ IMU in
    def imu_cb(self, msg):
        if self.R_align is None:
            a = msg.linear_acceleration
            self.init_acc = (self.init_acc + [(a.x, a.y, a.z)])[-400:]
        prev, self.prev_imu = self.prev_imu, copy.deepcopy(msg)
        if prev is not None:
            gap = stamp_to_sec(msg.header.stamp) - stamp_to_sec(prev.header.stamp)
            if gap > self.gap:
                self.fill_gap(prev, msg, gap)
        self.restamp_publish(msg)

    def fill_gap(self, a, b, gap):
        qa = [a.orientation.x, a.orientation.y, a.orientation.z, a.orientation.w]
        qb = [b.orientation.x, b.orientation.y, b.orientation.z, b.orientation.w]
        dq = np.array(quaternion_multiply(quaternion_inverse(qa), qb))  # body-frame a -> b
        dq *= np.sign(dq[3])
        angle = 2.0 * np.arctan2(np.linalg.norm(dq[:3]), dq[3])
        w = dq[:3] / max(np.linalg.norm(dq[:3]), 1e-12) * angle / gap
        acc_a = np.array([a.linear_acceleration.x, a.linear_acceleration.y, a.linear_acceleration.z])
        acc_b = np.array([b.linear_acceleration.x, b.linear_acceleration.y, b.linear_acceleration.z])
        n = int(gap * self.imu_rate)
        self.get_logger().warn("IMU gap of %.3f s: filling %d samples, rotation %.1f deg"
                               % (gap, n - 1, np.degrees(angle)))
        for i in range(1, n):
            f = i / float(n)
            m = copy.deepcopy(a)
            m.header.stamp = sec_to_stamp(stamp_to_sec(a.header.stamp) + f * gap)
            (m.angular_velocity.x, m.angular_velocity.y,
             m.angular_velocity.z) = (float(v) for v in w)
            (m.linear_acceleration.x, m.linear_acceleration.y,
             m.linear_acceleration.z) = (float(v) for v in (1 - f) * acc_a + f * acc_b)
            self.restamp_publish(m)

    def restamp_publish(self, msg):
        t_new = stamp_to_sec(msg.header.stamp) - self.burst_span
        if self.last_stamp is not None:
            t_new = max(t_new, self.last_stamp + 1.0 / self.imu_rate)
        self.last_stamp = t_new
        msg.header.stamp = sec_to_stamp(t_new)
        self.imu_pub.publish(msg)

    # ------------------------------------------------------------- odometry out
    def odom_cb(self, msg):
        if self.T_imu_base is None:
            try:
                tf = self.tf_buf.lookup_transform(self.base_frame, self.imu_frame, Time())
            except tf2_ros.TransformException as e:
                self.get_logger().warn("waiting for %s -> %s: %s" % (self.base_frame, self.imu_frame, e),
                                       throttle_duration_sec=5.0)
                return
            self.T_imu_base = np.linalg.inv(pose_to_mat(tf.transform.translation, tf.transform.rotation))
        if self.R_align is None:
            if not self.init_acc:
                return
            self.R_align = align_up(np.mean(self.init_acc, axis=0))
            self.get_logger().info("gravity alignment from %d IMU samples" % len(self.init_acc))

        p = msg.pose.pose
        T = self.R_align @ pose_to_mat(p.position, p.orientation) @ self.T_imu_base
        q = [float(v) for v in quaternion_from_matrix(T)]
        xyz = [float(v) for v in T[:3, 3]]

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = xyz
        (out.pose.pose.orientation.x, out.pose.pose.orientation.y,
         out.pose.pose.orientation.z, out.pose.pose.orientation.w) = q
        self.odom_pub.publish(out)
        if self.map_frame:
            ps = PoseStamped()
            ps.header.stamp = out.header.stamp
            ps.header.frame_id = self.map_frame
            ps.pose = out.pose.pose
            self.pose_pub.publish(ps)

        tf = TransformStamped()
        tf.header = out.header
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = q
        self.br.sendTransform(tf)


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
