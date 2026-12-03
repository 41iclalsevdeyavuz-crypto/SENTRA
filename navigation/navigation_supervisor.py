from navigation.navigation_fsm import (
    NavigationFSM,
    NavigationState,
    NavigationEvent
)

from navigation.safety_controller import SafetyController


class NavigationSupervisor:

    def __init__(self, obstacle_threshold_cm=30.0, sensor=None):

        self.fsm = NavigationFSM()

        self.safety = SafetyController(
            obstacle_threshold_cm
        )

        self.sensor = sensor

    def get_state(self):
        return self.fsm.get_state()

    def process_distance(self, distance_cm):

        event = self.safety.evaluate_distance(
            distance_cm
        )

        if event is None:
            return None

        if event == NavigationEvent.OBSTACLE_DETECTED:
            if self.get_state() != NavigationState.FOLLOW_PATH:
                return event

        self.fsm.handle_event(event)

        return event

    def poll_sensor(self):

        if self.sensor is None:
            return self.process_distance(None)

        distance = self.sensor.read_distance()

        return self.process_distance(distance)