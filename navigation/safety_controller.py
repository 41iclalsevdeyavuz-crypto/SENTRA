import math

from navigation.navigation_fsm import NavigationEvent


class SafetyController:

    def __init__(self, obstacle_threshold_cm=30.0):

        if (
            not math.isfinite(obstacle_threshold_cm)
            or obstacle_threshold_cm <= 0
        ):
            raise ValueError("Invalid safety threshold")

        self.obstacle_threshold_cm = obstacle_threshold_cm

    def evaluate_distance(self, distance_cm):

        if distance_cm is None:
            return NavigationEvent.SENSOR_ERROR

        if isinstance(distance_cm, bool):
            return NavigationEvent.SENSOR_ERROR

        if not isinstance(distance_cm, (int, float)):
            return NavigationEvent.SENSOR_ERROR

        if not math.isfinite(distance_cm):
            return NavigationEvent.SENSOR_ERROR

        if distance_cm <= 0:
            return NavigationEvent.SENSOR_ERROR

        if distance_cm <= self.obstacle_threshold_cm:
            return NavigationEvent.OBSTACLE_DETECTED

        return None