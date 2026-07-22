from typing import List, Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def rotation_matrix_to_quaternion(r_mat: np.ndarray):
    """Convert a 3x3 rotation matrix to an (x, y, z, w) quaternion."""
    trace = r_mat[0, 0] + r_mat[1, 1] + r_mat[2, 2]
    if trace > 0.0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (r_mat[2, 1] - r_mat[1, 2]) * s
        y = (r_mat[0, 2] - r_mat[2, 0]) * s
        z = (r_mat[1, 0] - r_mat[0, 1]) * s
    elif r_mat[0, 0] > r_mat[1, 1] and r_mat[0, 0] > r_mat[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r_mat[0, 0] - r_mat[1, 1] - r_mat[2, 2])
        w = (r_mat[2, 1] - r_mat[1, 2]) / s
        x = 0.25 * s
        y = (r_mat[0, 1] + r_mat[1, 0]) / s
        z = (r_mat[0, 2] + r_mat[2, 0]) / s
    elif r_mat[1, 1] > r_mat[2, 2]:
        s = 2.0 * np.sqrt(1.0 + r_mat[1, 1] - r_mat[0, 0] - r_mat[2, 2])
        w = (r_mat[0, 2] - r_mat[2, 0]) / s
        x = (r_mat[0, 1] + r_mat[1, 0]) / s
        y = 0.25 * s
        z = (r_mat[1, 2] + r_mat[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + r_mat[2, 2] - r_mat[0, 0] - r_mat[1, 1])
        w = (r_mat[1, 0] - r_mat[0, 1]) / s
        x = (r_mat[0, 2] + r_mat[2, 0]) / s
        y = (r_mat[1, 2] + r_mat[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)


class VONode(Node):
    """ORB-based monocular visual odometry for ROS2 Humble."""

    def __init__(self):
        super().__init__("vo_node")

        self.max_features = self.declare_parameter("max_features", 1000).value
        self.match_ratio = self.declare_parameter("match_ratio", 0.7).value
        self.min_matches = self.declare_parameter("min_matches", 20).value
        self.ransac_threshold = self.declare_parameter("ransac_threshold", 1.0).value
        self.fx = self.declare_parameter("fx", 525.0).value
        self.fy = self.declare_parameter("fy", 525.0).value
        self.cx = self.declare_parameter("cx", 319.5).value
        self.cy = self.declare_parameter("cy", 239.5).value
        self.min_depth = self.declare_parameter("min_depth", 0.1).value
        self.max_depth = self.declare_parameter("max_depth", 50.0).value

        self.bridge = CvBridge()
        self.orb = cv2.ORB_create(nfeatures=int(self.max_features))
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
        self.k = np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )

        self.prev_gray: Optional[np.ndarray] = None
        self.prev_bgr: Optional[np.ndarray] = None
        self.prev_kp: Optional[List[cv2.KeyPoint]] = None
        self.prev_des: Optional[np.ndarray] = None

        self.current_pose = np.eye(4, dtype=np.float64)
        self.path = Path()
        self.path.header.frame_id = "map"

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=30,
        )

        self.image_sub = self.create_subscription(
            Image, "/camera/image_raw", self.image_callback, sensor_qos
        )
        self.path_pub = self.create_publisher(Path, "/vo/path", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "/vo/pointcloud", 10)
        self.debug_pub = self.create_publisher(Image, "/vo/debug_image", 10)

        self.get_logger().info("monocular VO node started; waiting for /camera/image_raw")

    def image_callback(self, msg: Image) -> None:
        try:
            frame_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().warning(f"cv_bridge conversion failed: {exc}")
            return

        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        keypoints, descriptors = self.orb.detectAndCompute(gray, None)

        if self.prev_gray is None:
            self._store_previous(gray, frame_bgr, keypoints, descriptors)
            self._publish_debug_keypoints(frame_bgr, keypoints, msg.header)
            return

        if descriptors is None or self.prev_des is None:
            self.get_logger().debug("Skipping frame with missing ORB descriptors")
            self._store_previous(gray, frame_bgr, keypoints, descriptors)
            return

        good_matches = self._match_features(self.prev_des, descriptors)
        if len(good_matches) < self.min_matches:
            self.get_logger().debug(
                f"Skipping frame: {len(good_matches)} matches < {self.min_matches}"
            )
            self._store_previous(gray, frame_bgr, keypoints, descriptors)
            return

        pts_prev, pts_curr = self._matched_points(self.prev_kp, keypoints, good_matches)
        result = self._estimate_pose(pts_prev, pts_curr)
        if result is None:
            self._store_previous(gray, frame_bgr, keypoints, descriptors)
            return

        r_mat, t_vec, inlier_mask = result
        inlier_matches = [m for m, keep in zip(good_matches, inlier_mask) if keep]
        inlier_pts_prev = pts_prev[inlier_mask]
        inlier_pts_curr = pts_curr[inlier_mask]

        pose_before_update = self.current_pose.copy()
        self._accumulate_pose(r_mat, t_vec)
        self._publish_path(msg.header.stamp)
        self._publish_pointcloud(
            inlier_pts_prev, inlier_pts_curr, r_mat, t_vec, pose_before_update, msg.header.stamp
        )
        self._publish_debug_matches(frame_bgr, keypoints, inlier_matches, msg.header)
        self._store_previous(gray, frame_bgr, keypoints, descriptors)

    def _store_previous(self, gray, bgr, keypoints, descriptors) -> None:
        self.prev_gray = gray
        self.prev_bgr = bgr
        self.prev_kp = keypoints
        self.prev_des = descriptors

    def _match_features(self, prev_des: np.ndarray, curr_des: np.ndarray) -> List[cv2.DMatch]:
        knn_matches = self.matcher.knnMatch(prev_des, curr_des, k=2)
        good_matches = []
        for pair in knn_matches:
            if len(pair) < 2:
                continue
            m, n = pair
            if m.distance < float(self.match_ratio) * n.distance:
                good_matches.append(m)
        return good_matches

    @staticmethod
    def _matched_points(prev_kp, curr_kp, matches):
        pts_prev = np.float32([prev_kp[m.queryIdx].pt for m in matches])
        pts_curr = np.float32([curr_kp[m.trainIdx].pt for m in matches])
        return pts_prev, pts_curr

    def _estimate_pose(self, pts_prev, pts_curr):
        essential, e_mask = cv2.findEssentialMat(
            pts_prev,
            pts_curr,
            self.k,
            method=cv2.RANSAC,
            prob=0.999,
            threshold=float(self.ransac_threshold),
        )
        if essential is None or e_mask is None:
            self.get_logger().debug("Essential Matrix estimation failed")
            return None
        if essential.shape[0] > 3:
            essential = essential[:3, :]

        _, r_mat, t_vec, pose_mask = cv2.recoverPose(essential, pts_prev, pts_curr, self.k)
        if pose_mask is None:
            self.get_logger().debug("recoverPose returned no inlier mask")
            return None

        inlier_mask = pose_mask.ravel().astype(bool)
        inlier_count = int(np.count_nonzero(inlier_mask))
        if inlier_count < self.min_matches:
            self.get_logger().debug(
                f"Skipping frame: {inlier_count} pose inliers < {self.min_matches}"
            )
            return None

        return r_mat, t_vec.reshape(3, 1), inlier_mask

    def _accumulate_pose(self, r_mat: np.ndarray, t_vec: np.ndarray) -> None:
        # recoverPose returns R, t mapping points from the previous camera frame
        # into the current camera frame (X_curr = R @ X_prev + t). To accumulate
        # a world/map-frame trajectory we need the inverse: the current camera's
        # pose expressed in the previous camera's frame.
        r_inv = r_mat.T
        t_inv = -r_inv @ t_vec
        transform = np.eye(4, dtype=np.float64)
        transform[:3, :3] = r_inv
        transform[:3, 3] = t_inv.ravel()
        self.current_pose = self.current_pose @ transform

    def _publish_path(self, stamp) -> None:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "map"
        pose.pose.position.x = float(self.current_pose[0, 3])
        pose.pose.position.y = float(self.current_pose[1, 3])
        pose.pose.position.z = float(self.current_pose[2, 3])
        qx, qy, qz, qw = rotation_matrix_to_quaternion(self.current_pose[:3, :3])
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        self.path.header.stamp = stamp
        self.path.header.frame_id = "map"
        self.path.poses.append(pose)
        self.path_pub.publish(self.path)

    def _publish_pointcloud(self, pts_prev, pts_curr, r_mat, t_vec, pose_before_update, stamp) -> None:
        if len(pts_prev) < 2:
            return

        proj_prev = self.k @ np.hstack((np.eye(3), np.zeros((3, 1))))
        proj_curr = self.k @ np.hstack((r_mat, t_vec.reshape(3, 1)))
        points_h = cv2.triangulatePoints(proj_prev, proj_curr, pts_prev.T, pts_curr.T)
        valid_w = np.abs(points_h[3]) > 1e-9
        if not np.any(valid_w):
            return

        points_3d = (points_h[:3, valid_w] / points_h[3, valid_w]).T
        depth_mask = (points_3d[:, 2] > float(self.min_depth)) & (
            points_3d[:, 2] < float(self.max_depth)
        )
        points_3d = points_3d[depth_mask]
        if points_3d.size == 0:
            return

        # Triangulated points are in the *previous* camera frame, so transform
        # to world using the pose from before this frame's update, not the
        # already-advanced current pose.
        ones = np.ones((points_3d.shape[0], 1), dtype=np.float64)
        points_h_world = (pose_before_update @ np.hstack((points_3d, ones)).T).T
        points_world = points_h_world[:, :3].astype(np.float32)

        header = Header()
        header.stamp = stamp
        header.frame_id = "map"
        cloud = point_cloud2.create_cloud_xyz32(header, points_world.tolist())
        self.cloud_pub.publish(cloud)

    def _publish_debug_keypoints(self, frame_bgr, keypoints, header) -> None:
        if self.debug_pub.get_subscription_count() == 0:
            return
        debug = cv2.drawKeypoints(
            frame_bgr,
            keypoints,
            None,
            color=(0, 255, 0),
            flags=cv2.DrawMatchesFlags_DRAW_RICH_KEYPOINTS,
        )
        self._publish_debug_image(debug, header)

    def _publish_debug_matches(self, frame_bgr, keypoints, matches, header) -> None:
        if self.debug_pub.get_subscription_count() == 0:
            return
        if self.prev_bgr is None or self.prev_kp is None or not matches:
            self._publish_debug_keypoints(frame_bgr, keypoints, header)
            return

        max_draw = min(len(matches), 80)
        debug = cv2.drawMatches(
            self.prev_bgr,
            self.prev_kp,
            frame_bgr,
            keypoints,
            matches[:max_draw],
            None,
            flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS,
        )
        self._publish_debug_image(debug, header)

    def _publish_debug_image(self, debug_bgr, header) -> None:
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_bgr, encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().warning(f"debug image conversion failed: {exc}")
            return
        debug_msg.header = header
        self.debug_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = VONode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
