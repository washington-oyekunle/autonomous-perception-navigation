from apn.models import Pose2D
from apn.perception.camera import CameraConfig, Landmark, SyntheticCamera
from apn.perception.detector import ColourBlobDetector
from apn.perception.tracking import MultiObjectTracker


def test_camera_and_detector_find_visible_landmark():
    camera = SyntheticCamera(CameraConfig(width=120, height=80))
    frame = camera.render(Pose2D(0, 0, 0), [Landmark(1, 3, 0)])
    detections = ColourBlobDetector().detect(frame)
    assert len(detections) == 1
    assert abs(detections[0].centroid_x - 60) <= 1


def test_camera_hides_landmark_behind_robot():
    camera = SyntheticCamera(CameraConfig(width=120, height=80))
    frame = camera.render(Pose2D(0, 0, 0), [Landmark(1, -2, 0)])
    assert ColourBlobDetector().detect(frame) == []


def test_tracker_preserves_identity_and_expires_lost_tracks():
    tracker = MultiObjectTracker(max_missed=1)
    first = tracker.update([ColourBlobDetector().detect(
        SyntheticCamera().render(Pose2D(0, 0, 0), [Landmark(1, 3, 0)])
    )[0]])
    track_id = first[0].track_id
    second = tracker.update([type("D", (), {
        "centroid_x": first[0].x + 4, "centroid_y": first[0].y,
        "bbox": (0, 0, 1, 1), "confidence": 0.9, "class_name": "red_landmark"
    })()])
    assert second[0].track_id == track_id
    assert second[0].velocity_x == 4
    tracker.update([])
    assert tracker.update([]) == ()
