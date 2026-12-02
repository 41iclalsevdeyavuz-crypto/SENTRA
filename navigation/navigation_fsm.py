from enum import Enum, auto

class NavigationState(Enum):
    IDLE = auto()
    PLAN_PATH = auto()
    FOLLOW_PATH = auto()
    OBSTACLE_STOP = auto()
    UPDATE_MAP = auto()
    REPLAN_PATH = auto()
    COMPLETED = auto()
    ERROR = auto()


class NavigationEvent(Enum):
    START_MISSION = auto()
    PATH_FOUND = auto()
    PATH_NOT_FOUND = auto()
    OBSTACLE_DETECTED = auto()
    ROBOT_STOPPED = auto()
    MAP_UPDATED = auto()
    GOAL_REACHED = auto()
    SENSOR_ERROR = auto()
    CONNECTION_LOST = auto()
    RESET = auto()

class NavigationFSM:

    def __init__(self):
        self.state = NavigationState.IDLE

        self.transitions = {
            (
                NavigationState.IDLE,
                NavigationEvent.START_MISSION
            ): NavigationState.PLAN_PATH,

            (
                NavigationState.PLAN_PATH,
                NavigationEvent.PATH_FOUND
            ): NavigationState.FOLLOW_PATH,

            (
                NavigationState.PLAN_PATH,
                NavigationEvent.PATH_NOT_FOUND
            ): NavigationState.ERROR,

            (
                NavigationState.FOLLOW_PATH,
                NavigationEvent.OBSTACLE_DETECTED
            ): NavigationState.OBSTACLE_STOP,

            (
                NavigationState.FOLLOW_PATH,
                NavigationEvent.GOAL_REACHED
            ): NavigationState.COMPLETED,

            (
                NavigationState.OBSTACLE_STOP,
                NavigationEvent.ROBOT_STOPPED
            ): NavigationState.UPDATE_MAP,

            (
                NavigationState.UPDATE_MAP,
                NavigationEvent.MAP_UPDATED
            ): NavigationState.REPLAN_PATH,

            (
                NavigationState.REPLAN_PATH,
                NavigationEvent.PATH_FOUND
            ): NavigationState.FOLLOW_PATH,

            (
                NavigationState.REPLAN_PATH,
                NavigationEvent.PATH_NOT_FOUND
            ): NavigationState.ERROR,

            (
                NavigationState.COMPLETED,
                NavigationEvent.RESET
            ): NavigationState.IDLE,

            (
                NavigationState.ERROR,
                NavigationEvent.RESET
            ): NavigationState.IDLE,
        }

    def get_state(self):
        return self.state

    def handle_event(self, event):

        previous_state = self.state

        if event in (
            NavigationEvent.SENSOR_ERROR,
            NavigationEvent.CONNECTION_LOST
        ):
            self.state = NavigationState.ERROR

        else:
            key = (self.state, event)

            if key not in self.transitions:
                print(
                    f"[FSM] Invalid event: "
                    f"{event.name} in {self.state.name}"
                )
                return False

            self.state = self.transitions[key]

        print(
            f"[FSM] {previous_state.name} "
            f"--{event.name}--> "
            f"{self.state.name}"
        )

        return True