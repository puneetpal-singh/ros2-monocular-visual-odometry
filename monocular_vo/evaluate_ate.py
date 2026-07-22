import argparse
import math
from pathlib import Path
from typing import List, Tuple

import numpy as np
import rclpy
from nav_msgs.msg import Path as PathMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def read_tum_groundtruth(path: Path) -> Tuple[np.ndarray, np.ndarray]:
    stamps = []
    positions = []
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            stamps.append(float(parts[0]))
            positions.append([float(parts[1]), float(parts[2]), float(parts[3])])
    if not stamps:
        raise ValueError(f"No TUM ground-truth poses found in {path}")
    return np.asarray(stamps), np.asarray(positions)


def associate_by_nearest(
    gt_t: np.ndarray, gt_xyz: np.ndarray, est_t: np.ndarray, est_xyz: np.ndarray, max_dt: float
):
    gt_matches = []
    est_matches = []
    j = 0
    for i, t_est in enumerate(est_t):
        while j + 1 < len(gt_t) and abs(gt_t[j + 1] - t_est) < abs(gt_t[j] - t_est):
            j += 1
        if abs(gt_t[j] - t_est) <= max_dt:
            gt_matches.append(gt_xyz[j])
            est_matches.append(est_xyz[i])
    return np.asarray(gt_matches), np.asarray(est_matches)


def align_sim3_horn(source: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Return source aligned to target with least-squares Sim(3) Umeyama/Horn alignment."""
    src_mean = source.mean(axis=0)
    tgt_mean = target.mean(axis=0)
    src_centered = source - src_mean
    tgt_centered = target - tgt_mean

    covariance = (tgt_centered.T @ src_centered) / source.shape[0]
    u_mat, singular_values, vt_mat = np.linalg.svd(covariance)
    correction = np.eye(3)
    if np.linalg.det(u_mat @ vt_mat) < 0:
        correction[-1, -1] = -1.0

    rotation = u_mat @ correction @ vt_mat
    variance = np.mean(np.sum(src_centered * src_centered, axis=1))
    scale = float(np.sum(singular_values * np.diag(correction)) / variance)
    translation = tgt_mean - scale * rotation @ src_mean
    return (scale * (rotation @ source.T)).T + translation


def compute_ate_rmse(aligned_est: np.ndarray, gt_xyz: np.ndarray) -> float:
    errors = aligned_est - gt_xyz
    return math.sqrt(float(np.mean(np.sum(errors * errors, axis=1))))


class ATEEvaluator(Node):
    def __init__(self, groundtruth_path: Path, max_association_dt: float, plot_path: Path):
        super().__init__("evaluate_ate")
        self.gt_t, self.gt_xyz = read_tum_groundtruth(groundtruth_path)
        self.max_association_dt = max_association_dt
        self.plot_path = plot_path
        self.est_t: List[float] = []
        self.est_xyz: List[List[float]] = []
        self.subscription = self.create_subscription(PathMsg, "/vo/path", self.path_callback, 10)
        self.get_logger().info("Recording /vo/path. Press Ctrl-C after bag playback ends.")

    def path_callback(self, msg: PathMsg) -> None:
        self.est_t = []
        self.est_xyz = []
        for pose in msg.poses:
            self.est_t.append(stamp_to_sec(pose.header.stamp))
            self.est_xyz.append(
                [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z]
            )

    def finish(self) -> None:
        if len(self.est_t) < 3:
            self.get_logger().error("Need at least 3 estimated poses to compute ATE")
            return

        est_t = np.asarray(self.est_t)
        est_xyz = np.asarray(self.est_xyz)
        gt_xyz, matched_est = associate_by_nearest(
            self.gt_t, self.gt_xyz, est_t, est_xyz, self.max_association_dt
        )
        if len(matched_est) < 3:
            self.get_logger().error("Too few timestamp associations to compute ATE")
            return

        aligned_est = align_sim3_horn(matched_est, gt_xyz)
        rmse = compute_ate_rmse(aligned_est, gt_xyz)
        self.get_logger().info(f"ATE RMSE: {rmse:.4f} m over {len(matched_est)} poses")
        self._save_plot(gt_xyz, aligned_est)

    def _save_plot(self, gt_xyz: np.ndarray, aligned_est: np.ndarray) -> None:
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            self.get_logger().warning("matplotlib is not installed; skipping trajectory plot")
            return

        fig = plt.figure(figsize=(8, 6))
        axis = fig.add_subplot(111)
        axis.plot(gt_xyz[:, 0], gt_xyz[:, 2], label="Ground truth")
        axis.plot(aligned_est[:, 0], aligned_est[:, 2], label="Estimated aligned")
        axis.set_xlabel("x [m]")
        axis.set_ylabel("z [m]")
        axis.set_title("TUM ATE trajectory alignment")
        axis.axis("equal")
        axis.grid(True)
        axis.legend()
        fig.tight_layout()
        fig.savefig(self.plot_path)
        self.get_logger().info(f"Saved trajectory plot to {self.plot_path}")


def main(args=None):
    parser = argparse.ArgumentParser(description="Evaluate monocular VO ATE against TUM RGB-D GT.")
    parser.add_argument("groundtruth", type=Path, help="Path to TUM groundtruth.txt")
    parser.add_argument("--max-dt", type=float, default=0.05, help="Max timestamp delta in seconds")
    parser.add_argument("--plot", type=Path, default=Path("ate_trajectory.png"))
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = ATEEvaluator(parsed.groundtruth, parsed.max_dt, parsed.plot)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
