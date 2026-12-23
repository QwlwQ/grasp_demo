#!/usr/bin/python3
"""Display Piper flange feedback and calibrated tool geometry in RViz."""
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped, TransformStamped, Vector3
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from scipy.spatial.transform import Rotation
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener, TransformBroadcaster
from sensor_msgs.msg import PointCloud2
from rclpy.time import Time


def point(v):
    return Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))


def vector3(value):
    v = np.asarray(value, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("expected three finite coordinates")
    return v


def read_hand_eye(path):
    data = yaml.safe_load(path.read_text())
    if data.get("metadata", {}).get("transform", "camera_to_gripper") != "camera_to_gripper":
        raise ValueError("expected camera_to_gripper")
    matrix = np.asarray(data["rotation"], dtype=float)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or abs(np.linalg.det(matrix) - 1) > 0.05
            or np.linalg.norm(matrix.T @ matrix - np.eye(3)) > 0.05):
        raise ValueError("invalid hand-eye rotation")
    return vector3(data["translation"]), Rotation.from_matrix(matrix)


def coords(pose):
    p = pose.position
    return np.array([p.x, p.y, p.z])

def rotation(pose):
    q = pose.orientation
    return Rotation.from_quat([q.x, q.y, q.z, q.w])

def transform(parent, child, xyz, rot):
    msg = TransformStamped()
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation = Vector3(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
    q = rot.as_quat()
    msg.transform.rotation.x, msg.transform.rotation.y = q[:2]
    msg.transform.rotation.z, msg.transform.rotation.w = q[2:]
    return msg

def click_transforms(snapshot, tip, tip_rot):
    """Snapshot frames stay fixed in space while the real wrist travels and retracts."""
    _, camera, target, contact, _ = snapshot.poses
    camera_inv = rotation(camera).inv()
    base = snapshot.header.frame_id
    return [
        transform(base, "click_camera", coords(camera), rotation(camera)),
        transform("click_camera", "click_target", camera_inv.apply(coords(target) - coords(camera)),
                  camera_inv * rotation(target)),
        transform(base, "click_flange_goal", coords(contact), rotation(contact)),
        transform("click_flange_goal", "click_pen_goal", tip, tip_rot),
    ]


def click_markers(snapshot, tip, tip_rot):
    """Draw fixed base-frame poses captured in one controller callback."""
    flange, camera, target, contact, approach = snapshot.poses
    result = MarkerArray()

    def add(kind, name, rgb, scale):
        m = Marker(ns=name, id=len(result.markers), type=kind, header=snapshot.header)
        m.pose.orientation.w = 1.0
        m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
        m.scale = Vector3(x=scale[0], y=scale[1], z=scale[2])
        result.markers.append(m)
        return m

    def line(name, poses, color):
        m = add(Marker.LINE_STRIP, name, color, (.0014, 0., 0.))
        m.points = [p.position for p in poses]

    for name, pose, color in (
            ("F0 wrist at conversion", flange, (1., .75, .1)),
            ("C0 optical at conversion", camera, (0., .85, .85)),
            ("A approach flange", approach, (1., .5, .05)),
            ("F contact flange", contact, (.65, .4, 1.)),
            ("T target TCP", target, (.2, 1., .25))):
        add(Marker.SPHERE, name, color, (.008, .008, .008)).pose.position = pose.position
        label = add(Marker.TEXT_VIEW_FACING, name, color, (0., 0., .007))
        label.text = name.split()[0]
        label.pose.position = point(coords(pose) + [0., 0., .012])
        # Use the actual frozen rotations. Longer target Z indicates the inward normal.
        for i, axis_color in enumerate(((1., .12, .12), (.1, .9, .1), (.2, .45, 1.))):
            direction = rotation(pose).as_matrix()[:, i]
            length = .034 if pose is target and i == 2 else .014
            arrow = add(Marker.ARROW, name, axis_color, (.001, .0025, .003))
            arrow.points = [pose.position, point(coords(pose) + length * direction)]

    line("hand eye", [flange, camera], (0., .8, .8))
    line("camera to target", [camera, target], (.25, .8, .35))
    line("approach to contact", [approach, contact], (1., .5, .05))
    line("contact to TCP", [contact, target], (.9, .3, .7))
    # A ring preserves the green target at its centre when both predictions agree.
    pen = coords(contact) + rotation(contact).apply(tip)
    pen_rot = rotation(contact) * tip_rot
    ring = add(Marker.LINE_STRIP, "Planned pen TCP", (1., .12, .62), (.0015, 0., 0.))
    for a in np.linspace(0., 2. * np.pi, 33):
        ring.points.append(point(pen + pen_rot.apply([.008 * np.cos(a), .008 * np.sin(a), 0.])))
    def mm(v):
        return " ".join(f"{value:.1f}" for value in 1000 * v)

    c_to_t = rotation(camera).inv().apply(coords(target) - coords(camera))
    f_to_t = rotation(flange).inv().apply(coords(target) - coords(flange))
    angle = np.degrees((rotation(flange).inv() * rotation(contact)).magnitude())
    note = add(Marker.TEXT_VIEW_FACING, "Click coordinates", (1., 1., 1.), (0., 0., .008))
    note.pose.position = point(coords(target) + [0., 0., .085])
    stamp = snapshot.header.stamp
    note.text = (f"Computed click {stamp.sec}.{stamp.nanosec // 1000000:03d}   [mm]\n"
                 f"T in C0   {mm(c_to_t)}\nT in F0   {mm(f_to_t)}\n"
                 f"Target in base   {mm(coords(target))}\nFlange goal in base   {mm(coords(contact))}\n"
                 f"Flange q(xyzw)   {' '.join(f'{v:.3f}' for v in rotation(contact).as_quat())}\n"
                 f"Pen goal in base   {mm(pen)}\nF0 to F angle   {angle:.1f} deg")
    return result


class HandEyeView(Node):
    def __init__(self):
        super().__init__("hand_eye_view")
        config = Path(get_package_share_directory("grasp")) / "config/camera_target_transform.yaml"
        config = Path(self.declare_parameter("control_config", str(config)).value)
        params = yaml.safe_load(config.read_text())["camera_target_transform_node"]["ros__parameters"]
        self.frame = params["base_frame"]
        self.path = Path(params["hand_eye_file"])
        self.reload = params["reload_hand_eye_for_each_target"]
        self.file_version = None
        self.camera = None
        self.tip = vector3(params["touch_tool_offset_xyz"])
        self.tip_rotation = Rotation.from_euler("xyz", vector3(params["touch_tool_offset_rpy"]))
        self.max_age = params["max_end_pose_age_s"]
        self.pose = None
        self.received = 0.0
        self.output = self.create_publisher(MarkerArray, "/grasp/hand_eye_markers", 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.trace_output = self.create_publisher(MarkerArray, "/grasp/click_markers", latched)
        self.click_tf = TransformBroadcaster(self)
        self.cloud_tf = Buffer()
        self.cloud_listener = TransformListener(self.cloud_tf, self)
        self.cloud_output = self.create_publisher(PointCloud2, "/grasp/click_scene_points", latched)
        self.pending_cloud = None
        self.create_subscription(PointCloud2, "/vision_srv/camera/click_points", self.receive_cloud, latched)
        self.snapshot_frames = []
        self.snapshot_markers = MarkerArray()
        self.create_subscription(PoseArray, "/grasp/click_transform_snapshot", self.click, latched)
        if params["end_pose_topic"]:
            self.create_subscription(Pose, params["end_pose_topic"], self.feedback, 1)
        if params["end_pose_stamped_topic"]:
            self.create_subscription(PoseStamped, params["end_pose_stamped_topic"],
                                     lambda msg: self.feedback(msg.pose), 1)
        self.create_timer(0.1, self.display)
        self.get_logger().info(f"等待法兰反馈 | 笔尖偏移 mm={self.tip * 1000} | 手眼文件={self.path}")

    def click(self, snapshot):
        if snapshot.header.frame_id == self.frame and len(snapshot.poses) == 5:
            self.snapshot_frames = click_transforms(snapshot, self.tip, self.tip_rotation)
            self.snapshot_markers = click_markers(snapshot, self.tip, self.tip_rotation)
            self.trace_output.publish(self.snapshot_markers)

    def receive_cloud(self, cloud):
        self.pending_cloud = cloud
        self.cloud_received = time.monotonic()

    def freeze_cloud(self):
        cloud = self.pending_cloud
        if cloud is None:
            return
        try:
            tf = self.cloud_tf.lookup_transform(self.frame, cloud.header.frame_id, Time.from_msg(cloud.header.stamp))
        except TransformException as exc:
            if time.monotonic() - self.cloud_received > 2.0:
                self.get_logger().warn(f"点击点云缺少采集时刻的 TF，跳过该快照: {exc}")
                self.pending_cloud = None
            return
        # The vision publisher packs little-endian x,y,z,rgb into each 16-byte point.
        xyz = np.frombuffer(cloud.data, dtype="<f4").reshape(-1, 4)[:, :3]
        if len(xyz):
            t, q = tf.transform.translation, tf.transform.rotation
            xyz[:] = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(xyz) + [t.x, t.y, t.z]
        cloud.header.frame_id = self.frame
        self.cloud_output.publish(cloud)
        self.pending_cloud = None

    def feedback(self, pose):
        self.feedback_stamp = self.get_clock().now().to_msg()
        self.pose = pose
        self.received = time.monotonic()

    def display(self):
        self.freeze_cloud()
        if self.snapshot_frames:
            stamp = self.get_clock().now().to_msg()
            for frame in self.snapshot_frames:
                frame.header.stamp = stamp
            self.click_tf.sendTransform(self.snapshot_frames)
        if self.pose is None or time.monotonic() - self.received > self.max_age:
            if self.snapshot_markers.markers:
                self.output.publish(self.snapshot_markers)
            return
        try:
            if self.camera is None or self.reload:
                version = self.path.stat().st_mtime_ns
                if self.file_version != version:
                    self.camera = read_hand_eye(self.path)
                    self.file_version = version
            pose = self.pose
            flange = vector3([pose.position.x, pose.position.y, pose.position.z])
            q = pose.orientation
            flange_rot = Rotation.from_quat([q.x, q.y, q.z, q.w])
        except (OSError, ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError) as exc:
            self.get_logger().warn(f"无效的标定或反馈: {exc}", throttle_duration_sec=5.0)
            return

        offset, cam_rot = self.camera
        camera = flange + flange_rot.apply(offset)
        live = transform(self.frame, "d435i_rgb_optical", camera, flange_rot * cam_rot)
        live.header.stamp = self.feedback_stamp
        self.click_tf.sendTransform(live)
        tip = flange + flange_rot.apply(self.tip)
        stamp = self.get_clock().now().to_msg()
        markers = []

        def marker(kind, name, rgb, scale):
            m = Marker(ns=name, id=len(markers), type=kind)
            m.header.frame_id = self.frame
            m.header.stamp = stamp
            m.pose.orientation.w = 1.0
            m.scale = Vector3(x=scale[0], y=scale[1], z=scale[2])
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
            m.lifetime.nanosec = 500000000
            markers.append(m)
            return m

        for name, pos, rot, rgb, dz in (
                ("Flange", flange, flange_rot, (1., .75, .1), -.019),
                ("D435i optical", camera, flange_rot * cam_rot, (0., .9, .9), .018),
                ("Pen TCP", tip, flange_rot * self.tip_rotation, (1., .12, .62), .009)):
            marker(Marker.SPHERE, name, rgb, (.006, .006, .006)).pose.position = point(pos)
            label = marker(Marker.TEXT_VIEW_FACING, name, rgb, (0., 0., .008))
            label.pose.position = point(pos + [0., 0., dz])
            label.text = name
            if name != "Flange":
                line = marker(Marker.LINE_STRIP, name, rgb, (.0015, 0., 0.))
                line.points = [point(flange), point(pos)]
            for axis, color in zip(np.eye(3), [(1., .15, .15), (.1, .9, .1), (.2, .45, 1.)]):
                arrow = marker(Marker.ARROW, name, color, (.0012, .003, .004))
                arrow.points = [point(pos), point(pos + rot.apply(.018 * axis))]
        # The STL stores millimetres. Its vertices keep their CAD origin and axes.
        mesh = marker(Marker.MESH_RESOURCE, "End effector CAD", (.78, .82, .86), (.001,) * 3)
        mesh.mesh_resource = "package://grasp/meshes/end_effort.stl"
        mesh.pose = pose
        mesh.color.a = .45
        self.output.publish(MarkerArray(markers=markers + self.snapshot_markers.markers))


def main():
    rclpy.init()
    node = HandEyeView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
