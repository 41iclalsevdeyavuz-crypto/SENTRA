from navigation.navigation_fsm import (
    NavigationFSM,
    NavigationState,
    NavigationEvent
)

from navigation.safety_controller import SafetyController


class NavigationSupervisor:

    def __init__(self, obstacle_threshold_cm=30.0, sensor=None, robot=None):

        self.fsm = NavigationFSM()

        self.safety = SafetyController(
            obstacle_threshold_cm
        )

        self.sensor = sensor
        self.robot = robot

    def get_state(self):
        return self.fsm.get_state()

    # sends a stop command to the robot
    def _stop_robot(self):

        if self.robot is None:
            return True

        try:
            return self.robot.stop()

        except Exception:
            return False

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

            # stops the robot when an obstacle is detected
            if not self._stop_robot():

                self.fsm.handle_event(
                    NavigationEvent.CONNECTION_LOST
                )

                return NavigationEvent.CONNECTION_LOST

            return event

        if event == NavigationEvent.SENSOR_ERROR:

            # attempts to stop the robot if the sensor fails
            self._stop_robot()

        self.fsm.handle_event(event)

        return event

    # checks the connection between the supervisor and the robot
    def check_connection(self):

        if self.robot is None:
            return True

        try:
            connected = self.robot.is_connected()

        except Exception:
            connected = False

        if not connected:

            self._stop_robot()

            self.fsm.handle_event(
                NavigationEvent.CONNECTION_LOST
            )

            return False

        return True

    def poll_sensor(self):

        if not self.check_connection():
            return NavigationEvent.CONNECTION_LOST

        if self.sensor is None:
            return self.process_distance(None)

        distance = self.sensor.read_distance()

        return self.process_distance(distance)
