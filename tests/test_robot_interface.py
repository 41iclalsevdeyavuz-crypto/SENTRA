import unittest

from navigation.robot_interface import RobotInterface
from navigation.mock_robot import MockRobot


class TestRobotInterface(unittest.TestCase):

    def setUp(self):

        self.robot = MockRobot()

    # checks the interface implementation
    def test_interface_contract(self):

        self.assertIsInstance(self.robot, RobotInterface)

    def test_abstract_interface(self):

        with self.assertRaises(TypeError):
            RobotInterface()

    # checks the initial state of the robot
    def test_initial_state(self):

        self.assertTrue(self.robot.is_connected())
        self.assertEqual(self.robot.get_status(), "idle")
        self.assertEqual(self.robot.get_heading(), 0.0)
        self.assertEqual(self.robot.command_history, [])

    def test_forward_movement(self):

        result = self.robot.move_forward(50)

        self.assertTrue(result)
        self.assertEqual(self.robot.get_status(), "busy")
        self.assertEqual(
            self.robot.command_history,
            [("move_forward", 50)]
        )

    def test_invalid_distance(self):

        invalid_distances = [
            0, -10, None, "50", True,
            float("nan"), float("inf")
        ]

        for distance in invalid_distances:

            with self.subTest(distance=distance):

                self.assertFalse(
                    self.robot.move_forward(distance)
                )

                self.assertEqual(
                    self.robot.get_status(), "idle"
                )

                self.assertEqual(
                    self.robot.command_history, []
                )

    def test_turn(self):

        result = self.robot.turn(90)

        self.assertTrue(result)
        self.assertEqual(self.robot.get_heading(), 90.0)
        self.assertEqual(self.robot.get_status(), "busy")

    def test_negative_turn(self):

        self.assertTrue(self.robot.turn(-90))
        self.assertEqual(self.robot.get_heading(), 270.0)

    def test_heading_wraparound(self):

        self.robot.turn(270)
        self.robot.complete_movement()

        self.robot.turn(180)

        self.assertEqual(self.robot.get_heading(), 90.0)

    def test_invalid_angle(self):

        invalid_angles = [
            None, "90", True,
            float("nan"), float("inf")
        ]

        for angle in invalid_angles:

            with self.subTest(angle=angle):

                self.assertFalse(self.robot.turn(angle))
                self.assertEqual(self.robot.get_heading(), 0.0)
                self.assertEqual(self.robot.get_status(), "idle")
                self.assertEqual(self.robot.command_history, [])

    # checks if new commands are rejected while moving
    def test_busy_robot(self):

        self.robot.move_forward(50)

        self.assertFalse(self.robot.move_forward(20))
        self.assertFalse(self.robot.turn(90))

        self.assertEqual(
            self.robot.command_history,
            [("move_forward", 50)]
        )

    def test_movement_completion(self):

        self.robot.move_forward(50)
        self.robot.complete_movement()

        self.assertEqual(self.robot.get_status(), "idle")
        self.assertTrue(self.robot.turn(90))

    # checks if the robot can stop while moving
    def test_stop(self):

        self.robot.move_forward(50)

        self.assertTrue(self.robot.stop())
        self.assertEqual(self.robot.get_status(), "idle")

        self.assertEqual(
            self.robot.command_history[-1],
            ("stop",)
        )

    def test_connection_loss(self):

        self.robot.move_forward(50)
        self.robot.disconnect()

        self.assertFalse(self.robot.is_connected())
        self.assertEqual(self.robot.get_status(), "idle")

    def test_commands_without_connection(self):

        self.robot.disconnect()

        self.assertFalse(self.robot.move_forward(50))
        self.assertFalse(self.robot.turn(90))
        self.assertFalse(self.robot.stop())
        self.assertEqual(self.robot.command_history, [])

    def test_reconnection(self):

        self.robot.disconnect()
        self.robot.reconnect()

        self.assertTrue(self.robot.is_connected())
        self.assertTrue(self.robot.move_forward(30))

    def test_independent_robot_instances(self):

        second_robot = MockRobot()

        self.robot.turn(90)

        self.assertEqual(second_robot.get_heading(), 0.0)
        self.assertEqual(second_robot.get_status(), "idle")
        self.assertEqual(second_robot.command_history, [])


if __name__ == "__main__":
    unittest.main()
