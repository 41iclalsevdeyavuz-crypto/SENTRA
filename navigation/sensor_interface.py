from abc import ABC, abstractmethod


class SensorInterface(ABC):

    @abstractmethod
    def read_distance(self):
        pass


class MockDistanceSensor(SensorInterface):

    def __init__(self, distances):

        self.distances = list(distances)
        self.index = 0

    def read_distance(self):

        if self.index >= len(self.distances):
            return None

        distance = self.distances[self.index]

        self.index += 1

        return distance

    def reset(self):

        self.index = 0