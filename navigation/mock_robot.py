import math

from navigation.robot_interface import RobotInterface


# simulates the robot without using physical hardware
class MockRobot(RobotInterface):

    def __init__(self):

        self.connected = True
        self.status = "idle"
        self.heading = 0.0
        self.command_history = []

    # checks if the given value is valid
    def _is_valid_number(self, value):

        return (
            not isinstance(value, bool)
            and isinstance(value, (int, float))
            and math.isfinite(value)
        )

    # simulates forward movement
    def move_forward(self, distance_cm):

        if not self.connected or self.status != "idle":
            return False

        if not self._is_valid_number(distance_cm):
            return False

        if distance_cm <= 0:
            return False

        self.status = "busy"

        self.command_history.append(
            ("move_forward", distance_cm)
        )

        return True

    # simulates rotation
    def turn(self, angle_deg):

        if not self.connected or self.status != "idle":
            return False

        if not self._is_valid_number(angle_deg):
            return False

        self.status = "busy"

        self.command_history.append(
            ("turn", angle_deg)
        )

        self.heading = (self.heading + angle_deg) % 360

        return True

    # stops the robot
    def stop(self):

        if not self.connected:
            return False

        self.status = "idle"
        self.command_history.append(("stop",))

        return True

    def get_status(self):

        return self.status

    def get_heading(self):

        return self.heading

    def is_connected(self):

        return self.connected

    # simulates connection loss
    def disconnect(self):

        self.connected = False
        self.status = "idle"

    def reconnect(self):

        self.connected = True

    # simulates the end of a movement
    def complete_movement(self):

        self.status = "idle"
