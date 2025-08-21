import math
import yaml
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Pose, PoseArray
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Int32MultiArray

from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster


def rodrigues_to_quat(rvec):
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))
    return rotm_to_quat(R)


def rotm_to_quat(R):
    # Convert rotation matrix to quaternion (x,y,z,w)
    q = np.empty(4, dtype=np.float64)
    tr = np.trace(R)
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q[3] = 0.25 * s
        q[0] = (R[2,1] - R[1,2]) / s
        q[1] = (R[0,2] - R[2,0]) / s
        q[2] = (R[1,0] - R[0,1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        a = [0,1,2]
        a.remove(i)
        j, k = a
        s = math.sqrt(1.0 + R[i,i] - R[j,j] - R[k,k]) * 2.0
        q[i] = 0.25 * s
        q[3] = (R[k,j] - R[j,k]) / s
        q[j] = (R[j,i] + R[i,j]) / s
        q[k] = (R[k,i] + R[i,k]) / s
    return q  # x,y,z,w


def quat_normalize(q):
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q)
    if n <= 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return q / n


def quat_average(quats):
    # Simple normalized sum; good enough for nearby orientations
    M = np.zeros((4, 4))
    for q in quats:
        qn = quat_normalize(q)
        M += np.outer(qn, qn)
    eigvals, eigvecs = np.linalg.eigh(M)
    q = eigvecs[:, np.argmax(eigvals)]
    return quat_normalize(q)


def rvec_tvec_to_T(rvec, tvec):
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))
    T = np.eye(4)
    T[:3,:3] = R
    T[:3, 3] = np.asarray(tvec, dtype=np.float64).reshape(3)
    return T


def T_inv(T):
    R = T[:3,:3]
    Rt = R.T
    t = T[:3,3]
    Ti = np.eye(4)
    Ti[:3,:3] = Rt
    Ti[:3, 3] = -Rt @ t
    return Ti


def T_to_pose(T):
    p = Pose()
    p.position.x, p.position.y, p.position.z = [float(v) for v in T[:3,3]]
    q = rotm_to_quat(T[:3,:3])
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = [float(v) for v in q]
    return p


class ArucoBoxGraphNode(Node):
    def __init__(self):
        super().__init__('aruco_box_graph_node')
        # Parameters
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('detection_resize_width', 0)
        self.declare_parameter('min_marker_size_px', 12.0)
        self.declare_parameter('marker_length_m', 0.06)
        self.declare_parameter('boxes_yaml_path', '')
        self.declare_parameter('fusion_mode', 'group_by_ids')  # or known_faces
        self.declare_parameter('graph_mode', 'nearest_k')
        self.declare_parameter('k', 2)
        self.declare_parameter('distance_thresh_m', 1.0)
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('debug_view', True)
        self.declare_parameter('rate_hz', 20)

        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)
        self.cam_info = None
        self.K = None
        self.D = None
        self.frame_id = 'camera_link'

        # Load YAML (boxes, faces, dictionary)
        self.box_def = {}
        self.id_to_box = {}
        self.face_T_box_marker = {}  # id -> (T_box_marker)
        self._load_boxes_yaml()

        # Build OpenCV ArUco detector
        dict_name = self.get_parameter('dictionary').get_parameter_value().string_value
        try:
            ar_dict = getattr(cv2.aruco, dict_name)
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(ar_dict)
        except Exception as e:
            self.get_logger().warn(f"Unknown dictionary {dict_name}, fallback DICT_4X4_50")
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

        try:
            self.detector_params = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.detector_params)
        except Exception:
            # Older OpenCV fallback
            self.detector_params = cv2.aruco.DetectorParameters_create()
            self.detector = None

        qos = QoSProfile(depth=10)
        qos.reliability = QoSReliabilityPolicy.BEST_EFFORT
        qos.history = QoSHistoryPolicy.KEEP_LAST

        self.sub_img = self.create_subscription(Image, '/camera/image_raw', self.img_cb, qos)
        self.sub_info = self.create_subscription(CameraInfo, '/camera/camera_info', self.info_cb, qos)

        self.pub_poses = self.create_publisher(PoseArray, '/aruco/box_poses', 10)
        self.pub_ids = self.create_publisher(Int32MultiArray, '/aruco/box_ids', 10)
        self.pub_graph = self.create_publisher(MarkerArray, '/aruco/graph', 10)
        self.pub_dbg = self.create_publisher(Image, '/aruco/debug_image', 1)

        self.timer = self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), lambda: None)

    def _load_boxes_yaml(self):
        path = self.get_parameter('boxes_yaml_path').get_parameter_value().string_value
        if not path:
            return
        try:
            with open(path, 'r') as f:
                data = yaml.safe_load(f)
        except Exception as e:
            self.get_logger().error(f"Failed to read boxes YAML: {e}")
            return

        if 'dictionary' in data:
            self.set_parameters([rclpy.parameter.Parameter('dictionary', rclpy.parameter.Parameter.Type.STRING, data['dictionary'])])

        boxes = data.get('boxes', {})
        for box_id_str, spec in boxes.items():
            try:
                box_id = int(box_id_str)
            except Exception:
                box_id = int(box_id_str)  # will raise if not int-like
            self.box_def[box_id] = spec
            # group_by_ids
            for mid in spec.get('ids', []) :
                self.id_to_box[int(mid)] = box_id
            # known_faces
            for face in spec.get('faces', []) :
                mid = int(face['id'])
                self.id_to_box[mid] = box_id
                t = np.array(face.get('t_xyz', [0,0,0]), dtype=np.float64)
                r = np.array(face.get('r_rodrigues', [0,0,0]), dtype=np.float64)
                T = rvec_tvec_to_T(r, t)
                self.face_T_box_marker[mid] = T  # marker pose in box frame

    def info_cb(self, msg: CameraInfo):
        self.cam_info = msg
        self.K = np.array(msg.k, dtype=np.float64).reshape(3,3)
        self.D = np.array(msg.d, dtype=np.float64)
        if msg.header.frame_id:
            self.frame_id = msg.header.frame_id

    def _detect(self, gray, K):
        # Detect markers (new or legacy API)
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.detector_params)
        if ids is None:
            return [], []
        # filter tiny markers
        min_perim = float(self.get_parameter('min_marker_size_px').value)
        keep = []
        for i, cs in enumerate(corners):
            peri = cv2.arcLength(cs[0].astype(np.float32), True)
            if peri >= min_perim:
                keep.append(i)
        corners = [corners[i] for i in keep]
        ids = ids[keep].flatten().tolist()
        return corners, ids

    def img_cb(self, msg: Image):
        if self.K is None:
            return
        # Convert to OpenCV
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        K_use = self.K.copy()
        resize_w = int(self.get_parameter('detection_resize_width').value)
        if resize_w > 0 and gray.shape[1] != resize_w:
            scale = float(resize_w) / float(gray.shape[1])
            gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            K_use[0,0] *= scale; K_use[1,1] *= scale
            K_use[0,2] *= scale; K_use[1,2] *= scale

        # Detect
        corners, ids = self._detect(gray, K_use)
        if len(ids) == 0:
            self._publish_empty(msg)
            return

        # Estimate per-marker pose
        marker_len_default = float(self.get_parameter('marker_length_m').value)
        # For pose estimation, OpenCV expects float32
        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
            corners,
            marker_len_default,
            K_use.astype(np.float64),
            self.D.astype(np.float64)
        )

        # Map marker id -> (rvec, tvec)
        dets = {}
        for i, mid in enumerate(ids):
            dets[int(mid)] = (rvecs[i][0], tvecs[i][0], corners[i])

        # Fuse to boxes
        fusion_mode = self.get_parameter('fusion_mode').get_parameter_value().string_value
        box_poses = []  # list of (box_id, Pose)

        if fusion_mode == 'known_faces' and len(self.face_T_box_marker) > 0:
            # For each seen box, compute T_cam_box from faces
            seen_boxes = {}
            for mid, (rvec, tvec, _) in dets.items():
                if mid not in self.id_to_box or mid not in self.face_T_box_marker:
                    continue
                box_id = self.id_to_box[mid]
                T_cam_marker = rvec_tvec_to_T(rvec, tvec)
                T_box_marker = self.face_T_box_marker[mid]
                T_cam_box = T_cam_marker @ T_inv(T_box_marker)
                seen_boxes.setdefault(box_id, []).append(T_cam_box)

            for box_id, Ts in seen_boxes.items():
                if len(Ts) == 0:
                    continue
                T_avg = self._average_Ts(Ts)
                box_poses.append((box_id, T_to_pose(T_avg)))
        else:
            # group_by_ids fallback using averages of member marker poses
            seen_by_box = {}
            for mid, (rvec, tvec, _) in dets.items():
                if mid in self.id_to_box:
                    seen_by_box.setdefault(self.id_to_box[mid], []).append((rvec, tvec))
            # Also: if no YAML at all, treat each marker as its own box id = marker id
            if not seen_by_box and not self.id_to_box:
                for mid, (rvec, tvec, _) in dets.items():
                    T = rvec_tvec_to_T(rvec, tvec)
                    box_poses.append((int(mid), T_to_pose(T)))
            else:
                for box_id, lst in seen_by_box.items():
                    if len(lst) == 0:
                        continue
                    Ts = [rvec_tvec_to_T(r, t) for (r, t) in lst]
                    T_avg = self._average_Ts(Ts)
                    box_poses.append((int(box_id), T_to_pose(T_avg)))

        # Sort by box_id for stability
        box_poses.sort(key=lambda x: x[0])

        # Publish PoseArray + IDs
        pa = PoseArray()
        pa.header = msg.header
        pa.header.frame_id = self.frame_id
        ids_msg = Int32MultiArray()
        for bid, pose in box_poses:
            pa.poses.append(pose)
            ids_msg.data.append(int(bid))
        self.pub_poses.publish(pa)
        self.pub_ids.publish(ids_msg)

        # Publish graph markers
        self._publish_graph(pa, ids_msg, msg.header.stamp)

        # Debug overlay
        if bool(self.get_parameter('debug_view').value):
            dbg = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            # scale back for visualization if resized
            if resize_w > 0 and img.shape[1] != gray.shape[1]:
                dbg = cv2.resize(dbg, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)
            cv2.aruco.drawDetectedMarkers(dbg, [np.asarray(c, dtype=np.float32) for c in corners], np.asarray(ids))
            # draw axes with original K (approx ok when not resized)
            for i, mid in enumerate(ids):
                cv2.aruco.drawAxis(dbg, self.K, self.D, rvecs[i], tvecs[i], marker_len_default * 0.5)
            self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8'))

    def _average_Ts(self, Ts):
        # Average translations and quaternions
        trans = np.stack([T[:3,3] for T in Ts], axis=0)
        t_avg = np.median(trans, axis=0)
        qs = [rotm_to_quat(T[:3,:3]) for T in Ts]
        q_avg = quat_average(qs)
        T = np.eye(4)
        T[:3,3] = t_avg
        # build rotation from quaternion
        qx, qy, qz, qw = q_avg
        # Convert quaternion to rotation matrix
        xx, yy, zz = qx*qx, qy*qy, qz*qz
        xy, xz, yz = qx*qy, qx*qz, qy*qz
        wx, wy, wz = qw*qx, qw*qy, qw*qz
        R = np.array([
            [1 - 2*(yy + zz),     2*(xy - wz),       2*(xz + wy)],
            [2*(xy + wz),         1 - 2*(xx + zz),   2*(yz - wx)],
            [2*(xz - wy),         2*(yz + wx),       1 - 2*(xx + yy)]
        ], dtype=np.float64)
        T[:3,:3] = R
        return T

    def _publish_empty(self, msg):
        pa = PoseArray()
        pa.header = msg.header
        pa.header.frame_id = self.frame_id
        self.pub_poses.publish(pa)
        ids_msg = Int32MultiArray()
        self.pub_ids.publish(ids_msg)
        self.pub_graph.publish(MarkerArray())

    def _publish_graph(self, pose_array: PoseArray, ids_msg: Int32MultiArray, stamp):
        # Build points from PoseArray
        pts = []
        for p in pose_array.poses:
            pts.append(np.array([p.position.x, p.position.y, p.position.z], dtype=np.float64))
        marray = MarkerArray()
        lifetime = rclpy.duration.Duration(seconds=0.2).to_msg()

        # Node spheres
        m_nodes = Marker()
        m_nodes.header.stamp = stamp
        m_nodes.header.frame_id = self.frame_id
        m_nodes.ns = 'aruco_nodes'
        m_nodes.id = 0
        m_nodes.type = Marker.SPHERE_LIST
        m_nodes.action = Marker.ADD
        m_nodes.scale.x = m_nodes.scale.y = m_nodes.scale.z = 0.05
        m_nodes.lifetime = lifetime
        for pt in pts:
            pt_geo = m_nodes.points.add()
            pt_geo.x, pt_geo.y, pt_geo.z = float(pt[0]), float(pt[1]), float(pt[2])
            col = m_nodes.colors.add(); col.r, col.g, col.b, col.a = 0.1, 0.8, 0.1, 0.9
        marray.markers.append(m_nodes)

        # Build edges
        edges = []
        if len(pts) >= 2:
            mode = self.get_parameter('graph_mode').get_parameter_value().string_value
            if mode == 'nearest_k':
                k = int(self.get_parameter('k').value)
                P = np.stack(pts, axis=0)
                for i in range(len(pts)):
                    d = np.linalg.norm(P - P[i], axis=1)
                    nn = np.argsort(d)[1:min(len(pts), k+1)]
                    for j in nn:
                        i2, j2 = min(i,j), max(i,j)
                        if (i2, j2) not in edges:
                            edges.append((i2, j2))
            else:  # distance_thresh
                thr = float(self.get_parameter('distance_thresh_m').value)
                for i in range(len(pts)):
                    for j in range(i+1, len(pts)):
                        if np.linalg.norm(pts[i] - pts[j]) <= thr:
                            edges.append((i, j))

        # Edge lines
        m_edges = Marker()
        m_edges.header.stamp = stamp
        m_edges.header.frame_id = self.frame_id
        m_edges.ns = 'aruco_edges'
        m_edges.id = 1
        m_edges.type = Marker.LINE_LIST
        m_edges.action = Marker.ADD
        m_edges.scale.x = 0.01
        m_edges.lifetime = lifetime
        for (i, j) in edges:
            for idx in (i, j):
                pt_geo = m_edges.points.add()
                p = pts[idx]
                pt_geo.x, pt_geo.y, pt_geo.z = float(p[0]), float(p[1]), float(p[2])
                col = m_edges.colors.add(); col.r, col.g, col.b, col.a = 0.2, 0.2, 1.0, 0.9
        marray.markers.append(m_edges)

        self.pub_graph.publish(marray)


def main():
    rclpy.init()
    node = ArucoBoxGraphNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()