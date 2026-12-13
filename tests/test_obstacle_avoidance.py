from apn.models import LaserScan
from apn.navigation.controller import VelocityCommand
from apn.navigation.obstacle_avoidance import LidarObstacleAvoider


def test_avoider_stops_and_turns_when_front_is_blocked():
    scan = LaserScan((0.3, 0.3, 3.0, 3.0, 3.0), -1.0, 0.5, 0.05, 8.0)
    result = LidarObstacleAvoider().filter(VelocityCommand(0.4, 0.0), scan)
    assert result.linear == 0
    assert abs(result.angular) > 0
