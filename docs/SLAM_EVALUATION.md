# SLAM evaluation protocol

The current evaluation harness is a mapping/localization benchmark scaffold,
not a complete graph-SLAM implementation. It builds an occupancy map by
integrating LiDAR scans at estimated poses and compares that map and trajectory
against simulator ground truth.

## Metrics

- Trajectory RMSE and maximum position error (metres).
- Occupancy-map precision, recall, F1, and intersection-over-union.
- Known-cell coverage ratio.
- TP, FP, and FN cell counts.

## Evaluation discipline

1. Generate a fixed world and deterministic sensor sequence.
2. Save simulator ground-truth poses separately from estimated poses.
3. Integrate scans using estimated poses only.
4. Compare the resulting map to a rasterized ground-truth obstacle map.
5. Repeat across noise seeds and report mean and standard deviation.

The present baseline does not perform loop closure, pose-graph optimization,
or global map correction. Those are explicit future SLAM milestones and must
not be implied by the map-scoring utilities.
