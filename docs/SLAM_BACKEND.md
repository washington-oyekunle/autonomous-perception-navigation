# 2-D LiDAR SLAM backend

APN includes a scan-matching and pose-graph baseline: nearest-neighbour point-to-point ICP, sequential relative-pose constraints, spatial revisit proposals, ICP-verified loop constraints, and anchor-fixed weighted pose-graph relaxation. LidarSlam2D uses odometry as its initial guess and registers scans against prior keyframes.

This is a genuine 2-D SLAM front end, not a production optimizer. ICP is point-to-point rather than point-to-line; graph optimization is iterative relaxation rather than sparse Levenberg-Marquardt. Dynamic-object rejection, robust switchable constraints, submaps, covariance propagation, and multi-session mapping remain future work.

## KITTI odometry

Download a sequence from the official KITTI odometry benchmark. Extract it with velodyne/*.bin and supply the matching poses file:

    python -m pip install -e ".[dev]"
    python -m apn.datasets.benchmark /data/kitti/sequences/00 --poses /data/kitti/poses/00.txt --max-frames 500 --output results/kitti-00.json

Velodyne XY returns are projected into a 720-bin planar scan. This discards vertical structure and is a 2-D benchmark, not the full 3-D KITTI task. The current runner uses KITTI ground-truth poses as its motion prior, so it is an oracle-assisted registration diagnostic, not a fair autonomous odometry score. For publishable evaluation, feed synchronized wheel/IMU odometry, report ATE/RPE, compare raw odometry against optimized trajectory, and run multiple sequences. Dataset files are not bundled.
