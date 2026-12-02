import unittest

from navigation.navigation_fsm import (
    NavigationFSM,
    NavigationState,
    NavigationEvent
)


class TestNavigationFSM(unittest.TestCase):

    def setUp(self):
        self.fsm = NavigationFSM()

    def test_initial_state(self):
        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.IDLE
        )

    def test_start_mission(self):
        self.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.PLAN_PATH
        )

    def test_path_found(self):
        self.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        self.fsm.handle_event(
            NavigationEvent.PATH_FOUND
        )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.FOLLOW_PATH
        )

    def test_invalid_event(self):
        result = self.fsm.handle_event(
            NavigationEvent.GOAL_REACHED
        )

        self.assertFalse(result)

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.IDLE
        )

    def test_mission_completed(self):
        self.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        self.fsm.handle_event(
            NavigationEvent.PATH_FOUND
        )

        self.fsm.handle_event(
            NavigationEvent.GOAL_REACHED
        )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.COMPLETED
        )

    def test_obstacle_detection(self):
        self.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        self.fsm.handle_event(
            NavigationEvent.PATH_FOUND
        )

        self.fsm.handle_event(
            NavigationEvent.OBSTACLE_DETECTED
        )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.OBSTACLE_STOP
        )

    def test_dynamic_replanning(self):
        events = [
            NavigationEvent.START_MISSION,
            NavigationEvent.PATH_FOUND,
            NavigationEvent.OBSTACLE_DETECTED,
            NavigationEvent.ROBOT_STOPPED,
            NavigationEvent.MAP_UPDATED,
            NavigationEvent.PATH_FOUND
        ]

        for event in events:
            self.assertTrue(
                self.fsm.handle_event(event)
            )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.FOLLOW_PATH
        )

    def test_path_not_found(self):
        self.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        self.fsm.handle_event(
            NavigationEvent.PATH_NOT_FOUND
        )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.ERROR
        )

    def test_sensor_error(self):
        self.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        self.fsm.handle_event(
            NavigationEvent.PATH_FOUND
        )

        self.fsm.handle_event(
            NavigationEvent.SENSOR_ERROR
        )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.ERROR
        )

    def test_connection_lost(self):
        self.fsm.handle_event(
            NavigationEvent.START_MISSION
        )

        self.fsm.handle_event(
            NavigationEvent.PATH_FOUND
        )

        self.fsm.handle_event(
            NavigationEvent.CONNECTION_LOST
        )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.ERROR
        )

    def test_reset_after_error(self):
        self.fsm.handle_event(
            NavigationEvent.SENSOR_ERROR
        )

        self.fsm.handle_event(
            NavigationEvent.RESET
        )

        self.assertEqual(
            self.fsm.get_state(),
            NavigationState.IDLE
        )


if __name__ == "__main__":
    unittest.main()