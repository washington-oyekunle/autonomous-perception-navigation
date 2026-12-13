from apn.models import Pose2D
from apn.navigation.controller import WaypointController


def test_controller_drives_toward_target():
    command = WaypointController().command(Pose2D(0, 0, 0), (2, 0))
    assert command.linear > 0
    assert command.angular == 0


def test_controller_stops_at_waypoint():
    command = WaypointController().command(Pose2D(1, 1, 0), (1.05, 1.05))
    assert command.linear == 0
    assert command.angular == 0
