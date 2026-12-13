"""KITTI odometry benchmark runner for APN's 2-D LiDAR SLAM front end."""
from __future__ import annotations
import argparse, json
from math import hypot, sqrt
from pathlib import Path
from apn.datasets.kitti import load_kitti_sequence
from apn.models import Pose2D
from apn.slam.pipeline import LidarSlam2D

def trajectory_metrics(estimated: list[Pose2D], truth: list[Pose2D]) -> dict[str, float]:
    count = min(len(estimated), len(truth))
    if not count: raise ValueError("No aligned trajectory poses")
    errors = [hypot(estimated[i].x-truth[i].x, estimated[i].y-truth[i].y) for i in range(count)]
    return {"ate_rmse_m": sqrt(sum(e*e for e in errors)/count), "ate_mean_m": sum(errors)/count, "ate_max_m": max(errors), "frames": count}

def run_kitti_benchmark(sequence_dir: str, poses_path: str | None = None, max_frames: int | None = None) -> dict:
    records = load_kitti_sequence(sequence_dir, poses_path)
    if max_frames: records = records[:max_frames]
    slam = LidarSlam2D()
    estimates, truth = [], []
    for scan, gt in records:
        frame = slam.add_scan(scan, gt)
        estimates.append(frame.pose); truth.append(gt)
    result = trajectory_metrics(estimates, truth)
    result.update({"loop_closures": sum(f.loop_closure_added for f in slam.frames), "matched_frames": sum(f.matched for f in slam.frames), "pose_graph_constraints": len(slam.graph.constraints), "pose_graph_error": slam.graph.total_error(), "sequence": Path(sequence_dir).name, "odometry_source": "KITTI ground-truth poses (oracle baseline)"})
    return result

def main() -> None:
    parser=argparse.ArgumentParser(description=__doc__); parser.add_argument("sequence_dir"); parser.add_argument("--poses"); parser.add_argument("--max-frames",type=int); parser.add_argument("--output"); args=parser.parse_args()
    result=run_kitti_benchmark(args.sequence_dir,args.poses,args.max_frames); payload=json.dumps(result,indent=2)
    if args.output: Path(args.output).write_text(payload+"\n")
    print(payload)
if __name__ == "__main__": main()
