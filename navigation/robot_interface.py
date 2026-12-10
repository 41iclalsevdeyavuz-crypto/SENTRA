from abc import ABC, abstractmethod


# defines the basic operations of the robot
class RobotInterface(ABC):

    @abstractmethod
    def move_forward(self, distance_cm):
        pass

    @abstractmethod
    def turn(self, angle_deg):
        pass

    @abstractmethod
    def stop(self):
        pass

    @abstractmethod
    def get_status(self):
        pass

    @abstractmethod
    def get_heading(self):
        pass

    @abstractmethod
    def is_connected(self):
        pass
