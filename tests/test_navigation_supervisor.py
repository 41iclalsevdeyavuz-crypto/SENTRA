import unittest

from navigation.navigation_supervisor import NavigationSupervisor

from navigation.navigation_fsm import (
    NavigationState,
    NavigationEvent
)


class TestNavigationSupervisor(unittest.TestCase):

    def setUp(self):
        self.supervisor = NavigationSupervisor()

    def start_navigation(self):

        self.supervisor.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        self.supervisor.fsm.handle_event(
            NavigationEvent.PATH_FOUND
        )

    def test_initial_state(self):

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.IDLE
        )

    def test_safe_distance(self):

        self.start_navigation()

        event = self.supervisor.process_distance(80)

        self.assertIsNone(event)

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.FOLLOW_PATH
        )

    def test_obstacle_detection(self):

        self.start_navigation()

        event = self.supervisor.process_distance(15)

        self.assertEqual(
            event,
            NavigationEvent.OBSTACLE_DETECTED
        )

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.OBSTACLE_STOP
        )

    def test_sensor_error(self):

        self.start_navigation()

        event = self.supervisor.process_distance(None)

        self.assertEqual(
            event,
            NavigationEvent.SENSOR_ERROR
        )

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.ERROR
        )

    def test_obstacle_while_idle(self):

        event = self.supervisor.process_distance(15)

        self.assertEqual(
            event,
            NavigationEvent.OBSTACLE_DETECTED
        )

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.IDLE
        )

    def test_repeated_obstacle_detection(self):

        self.start_navigation()

        self.supervisor.process_distance(15)

        event = self.supervisor.process_distance(10)

        self.assertEqual(
            event,
            NavigationEvent.OBSTACLE_DETECTED
        )

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.OBSTACLE_STOP
        )

    def test_sensor_error_after_obstacle(self):

        self.start_navigation()

        self.supervisor.process_distance(15)

        self.supervisor.process_distance(None)

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.ERROR
        )

    def test_safe_distance_after_obstacle(self):

        self.start_navigation()

        self.supervisor.process_distance(15)

        event = self.supervisor.process_distance(80)

        self.assertIsNone(event)

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.OBSTACLE_STOP
        )

    def test_custom_threshold(self):

        self.supervisor = NavigationSupervisor(50)

        self.start_navigation()

        event = self.supervisor.process_distance(40)

        self.assertEqual(
            event,
            NavigationEvent.OBSTACLE_DETECTED
        )

        self.assertEqual(
            self.supervisor.get_state(),
            NavigationState.OBSTACLE_STOP
        )


if __name__ == "__main__":
    unittest.main()