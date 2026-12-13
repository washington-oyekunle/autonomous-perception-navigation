"""Command-line demonstrations for Autonomous Perception & Navigation."""
from __future__ import annotations

import argparse
import json

from apn.localization.odometry import OdometryConfig
from apn.navigation.dynamic_simulation import run_dynamic_navigation
from apn.mapping.occupancy_grid import OccupancyGrid
from apn.models import Pose2D
from apn.navigation.autonomy import run_navigation
from apn.perception.camera import Landmark, SyntheticCamera
from apn.perception.detector import ColourBlobDetector
from apn.perception.fusion import associate_tracks_with_scan
from apn.perception.tracking import MultiObjectTracker
from apn.simulation.lidar import Lidar2D, LidarConfig
from apn.simulation.robot import DifferentialDriveRobot
from apn.simulation.scenarios import corridor_world
from apn.simulation.world import DynamicObstacle, Rectangle, World2D
from apn.slam.evaluation import evaluate_slam


def build_demo_world() -> World2D:
    world = World2D(12.0, 8.0)
    world.add_obstacle(Rectangle(3.0, 1.0, 3.7, 5.5))
    world.add_obstacle(Rectangle(6.0, 3.0, 9.0, 3.6))
    world.add_obstacle(Rectangle(8.5, 5.0, 9.2, 7.0))
    return world


def run_demo(show_plot: bool = False) -> None:
    world = build_demo_world()
    robot = DifferentialDriveRobot(Pose2D(1.5, 1.5, 0.0))
    lidar = Lidar2D(LidarConfig(num_rays=181, range_max=8.0))
    grid = OccupancyGrid(width=120, height=80, resolution=0.1)
    scan = lidar.scan(world, robot.pose)
    grid.integrate_scan(robot.pose, scan)

    print("Autonomous Perception & Navigation: sensor smoke test")
    print(f"Robot pose: x={robot.pose.x:.2f} m, y={robot.pose.y:.2f} m, yaw={robot.pose.yaw:.2f} rad")
    print(f"LiDAR rays: {len(scan.ranges)}")
    print(f"Nearest return: {min(scan.ranges):.2f} m")
    quality = grid.quality_metrics()
    print(f"Mapped occupied cells: {quality['occupied_cells']}")
    print(f"Map coverage: {quality['coverage_ratio']:.3f}")

    if show_plot:
        try:
            import matplotlib.pyplot as plt
        except ImportError as exc:
            raise SystemExit("Install visualization extras: pip install -e '.[visualization]'") from exc
        image = [[grid.probability(r, c) for c in range(grid.width)] for r in range(grid.height)]
        plt.imshow(image, origin="lower", cmap="gray_r", extent=(0, 12, 0, 8), vmin=0, vmax=1)
        plt.scatter([robot.pose.x], [robot.pose.y], marker="o", label="robot")
        plt.title("Occupancy grid after one LiDAR scan")
        plt.xlabel("x (m)")
        plt.ylabel("y (m)")
        plt.legend()
        plt.tight_layout()
        plt.show()


def run_navigation_demo(planning_mode: str = "ground_truth") -> None:
    world, start, goal = corridor_world()
    odom_cfg = OdometryConfig(linear_std=0.02, angular_std=0.01, seed=7)
    metrics = run_navigation(
        world,
        start,
        goal,
        planning_mode=planning_mode,
        odometry_config=odom_cfg,
    )
    print(json.dumps(metrics.to_dict(), indent=2))


def run_perception_demo() -> None:
    camera = SyntheticCamera()
    detector = ColourBlobDetector()
    tracker = MultiObjectTracker()
    landmarks = [Landmark(1, 3.0, 0.0), Landmark(2, 4.0, 1.0)]
    for frame_index in range(3):
        pose = Pose2D(0.2 * frame_index, 0.0, 0.0)
        frame = camera.render(pose, landmarks, timestamp=frame_index / 10)
        detections = detector.detect(frame)
        tracks = tracker.update(detections)
        print(json.dumps({
            "frame": frame_index,
            "detections": len(detections),
            "tracks": [
                {"id": t.track_id, "x": round(t.x, 1), "y": round(t.y, 1),
                 "vx": round(t.velocity_x, 1), "vy": round(t.velocity_y, 1)}
                for t in tracks
            ],
        }))


def run_fusion_demo() -> None:
    """Demonstrate camera tracks associated with a LiDAR scan."""
    world = build_demo_world()
    pose = Pose2D(0.0, 0.0, 0.0)
    lidar = Lidar2D(LidarConfig(num_rays=91, range_max=8.0))
    scan = lidar.scan(world, pose)

    camera = SyntheticCamera()
    detector = ColourBlobDetector()
    tracker = MultiObjectTracker()
    landmarks = [Landmark(1, 4.0, 0.5), Landmark(2, 3.5, -0.8)]
    frame = camera.render(pose, landmarks, timestamp=0.0)
    detections = detector.detect(frame)
    tracks = list(tracker.update(detections))
    fused = associate_tracks_with_scan(tracks, scan, pose)

    print(json.dumps({
        "tracks": len(tracks),
        "fused": [
            {
                "id": f.track_id,
                "range_m": None if f.range_m is None else round(f.range_m, 2),
                "bearing_rad": None if f.bearing_rad is None else round(f.bearing_rad, 3),
                "confidence": round(f.confidence, 2),
            }
            for f in fused
        ],
    }, indent=2))


def run_slam_evaluation_demo() -> None:
    world, _, _ = corridor_world()
    lidar = Lidar2D(LidarConfig(num_rays=121, range_max=7.0))
    truth_poses = [Pose2D(1.0 + i * 0.15, 1.0 + i * 0.08, 0.35) for i in range(40)]
    estimated_poses = [
        Pose2D(p.x + 0.015 * i, p.y - 0.006 * i, p.yaw + 0.002 * i)
        for i, p in enumerate(truth_poses)
    ]
    scans = [lidar.scan(world, pose) for pose in truth_poses]
    _, metrics = evaluate_slam(
        world, estimated_poses, truth_poses, scans, resolution=0.1
    )
    print(json.dumps(metrics.to_dict(), indent=2))


def run_dynamic_demo() -> None:
    world, start, goal = corridor_world()
    world.add_dynamic_obstacle(
        DynamicObstacle(Rectangle(5.0, 1.0, 5.4, 1.8), 0.0, 0.25)
    )
    metrics = run_dynamic_navigation(world, start, goal)
    print(json.dumps(metrics.to_dict(), indent=2))


def slam_main() -> None:
    run_slam_evaluation_demo()


def dynamic_main() -> None:
    run_dynamic_demo()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plot", action="store_true", help="display the occupancy grid")
    args = parser.parse_args()
    run_demo(show_plot=args.plot)


def navigation_main() -> None:
    parser = argparse.ArgumentParser(description="Run the navigation benchmark")
    parser.add_argument(
        "--mode",
        choices=("ground_truth", "online"),
        default="ground_truth",
        help="planning mode",
    )
    args = parser.parse_args()
    run_navigation_demo(planning_mode=args.mode)


def perception_main() -> None:
    run_perception_demo()


def fusion_main() -> None:
    run_fusion_demo()


if __name__ == "__main__":
    main()
