import unittest

from navigation.safety_controller import SafetyController
from navigation.navigation_fsm import NavigationEvent


class TestSafetyController(unittest.TestCase):

    def setUp(self):
        self.safety = SafetyController()

    def test_safe_distance(self):
        self.assertIsNone(
            self.safety.evaluate_distance(80)
        )

    def test_above_threshold(self):
        self.assertIsNone(
            self.safety.evaluate_distance(30.1)
        )

    def test_at_threshold(self):
        self.assertEqual(
            self.safety.evaluate_distance(30),
            NavigationEvent.OBSTACLE_DETECTED
        )

    def test_below_threshold(self):
        self.assertEqual(
            self.safety.evaluate_distance(29.9),
            NavigationEvent.OBSTACLE_DETECTED
        )

    def test_close_obstacle(self):
        self.assertEqual(
            self.safety.evaluate_distance(15),
            NavigationEvent.OBSTACLE_DETECTED
        )

    def test_missing_distance(self):
        self.assertEqual(
            self.safety.evaluate_distance(None),
            NavigationEvent.SENSOR_ERROR
        )

    def test_zero_distance(self):
        self.assertEqual(
            self.safety.evaluate_distance(0),
            NavigationEvent.SENSOR_ERROR
        )

    def test_negative_distance(self):
        self.assertEqual(
            self.safety.evaluate_distance(-10),
            NavigationEvent.SENSOR_ERROR
        )

    def test_invalid_string(self):
        self.assertEqual(
            self.safety.evaluate_distance("error"),
            NavigationEvent.SENSOR_ERROR
        )

    def test_boolean_distance(self):
        self.assertEqual(
            self.safety.evaluate_distance(True),
            NavigationEvent.SENSOR_ERROR
        )

    def test_nan_distance(self):
        self.assertEqual(
            self.safety.evaluate_distance(float("nan")),
            NavigationEvent.SENSOR_ERROR
        )

    def test_infinite_distance(self):
        self.assertEqual(
            self.safety.evaluate_distance(float("inf")),
            NavigationEvent.SENSOR_ERROR
        )

    def test_custom_threshold(self):
        safety = SafetyController(50)

        self.assertEqual(
            safety.evaluate_distance(40),
            NavigationEvent.OBSTACLE_DETECTED
        )

    def test_invalid_threshold(self):
        with self.assertRaises(ValueError):
            SafetyController(-30)


if __name__ == "__main__":
    unittest.main()