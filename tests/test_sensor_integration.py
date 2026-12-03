import unittest

from navigation.sensor_interface import MockDistanceSensor

from navigation.navigation_supervisor import NavigationSupervisor

from navigation.navigation_fsm import (
    NavigationState,
    NavigationEvent
)


class TestSensorIntegration(unittest.TestCase):

    def create_supervisor(self, distances):

        sensor = MockDistanceSensor(distances)

        supervisor = NavigationSupervisor(sensor=sensor)

        supervisor.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        supervisor.fsm.handle_event(
            NavigationEvent.PATH_FOUND
        )

        return supervisor

    def test_safe_sensor_reading(self):

        supervisor = self.create_supervisor([80])

        self.assertIsNone(supervisor.poll_sensor())

        self.assertEqual(
            supervisor.get_state(),
            NavigationState.FOLLOW_PATH
        )

    def test_obstacle_sensor_reading(self):

        supervisor = self.create_supervisor([15])

        self.assertEqual(
            supervisor.poll_sensor(),
            NavigationEvent.OBSTACLE_DETECTED
        )

        self.assertEqual(
            supervisor.get_state(),
            NavigationState.OBSTACLE_STOP
        )

    def test_missing_sensor_reading(self):

        supervisor = self.create_supervisor([None])

        self.assertEqual(
            supervisor.poll_sensor(),
            NavigationEvent.SENSOR_ERROR
        )

        self.assertEqual(
            supervisor.get_state(),
            NavigationState.ERROR
        )

    def test_no_sensor_connected(self):

        supervisor = NavigationSupervisor()

        self.assertEqual(
            supervisor.poll_sensor(),
            NavigationEvent.SENSOR_ERROR
        )

        self.assertEqual(
            supervisor.get_state(),
            NavigationState.ERROR
        )

    def test_sensor_exhaustion(self):

        supervisor = self.create_supervisor([80])

        self.assertIsNone(supervisor.poll_sensor())

        self.assertEqual(
            supervisor.poll_sensor(),
            NavigationEvent.SENSOR_ERROR
        )

        self.assertEqual(
            supervisor.get_state(),
            NavigationState.ERROR
        )

    def test_approaching_obstacle(self):

        supervisor = self.create_supervisor(
            [80, 60, 45, 30, 15, None]
        )

        expected_results = [
            (None, NavigationState.FOLLOW_PATH),
            (None, NavigationState.FOLLOW_PATH),
            (None, NavigationState.FOLLOW_PATH),
            (
                NavigationEvent.OBSTACLE_DETECTED,
                NavigationState.OBSTACLE_STOP
            ),
            (
                NavigationEvent.OBSTACLE_DETECTED,
                NavigationState.OBSTACLE_STOP
            ),
            (
                NavigationEvent.SENSOR_ERROR,
                NavigationState.ERROR
            )
        ]

        for expected_event, expected_state in expected_results:

            event = supervisor.poll_sensor()

            self.assertEqual(event, expected_event)

            self.assertEqual(
                supervisor.get_state(),
                expected_state
            )

    def test_obstacle_disappears(self):

        supervisor = self.create_supervisor([15, 80])

        supervisor.poll_sensor()

        self.assertIsNone(supervisor.poll_sensor())

        self.assertEqual(
            supervisor.get_state(),
            NavigationState.OBSTACLE_STOP
        )


if __name__ == "__main__":
    unittest.main()