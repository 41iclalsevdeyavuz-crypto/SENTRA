import unittest

from navigation.sensor_interface import (
    SensorInterface,
    MockDistanceSensor
)


class TestSensorInterface(unittest.TestCase):

    def test_sequential_reading(self):

        sensor = MockDistanceSensor([80, 60, 15])

        self.assertEqual(sensor.read_distance(), 80)
        self.assertEqual(sensor.read_distance(), 60)
        self.assertEqual(sensor.read_distance(), 15)

    def test_exhausted_sensor(self):

        sensor = MockDistanceSensor([80])

        self.assertEqual(sensor.read_distance(), 80)
        self.assertIsNone(sensor.read_distance())

    def test_empty_sensor(self):

        sensor = MockDistanceSensor([])

        self.assertIsNone(sensor.read_distance())

    def test_reset(self):

        sensor = MockDistanceSensor([80, 15])

        sensor.read_distance()
        sensor.read_distance()

        sensor.reset()

        self.assertEqual(sensor.read_distance(), 80)

    def test_missing_measurement(self):

        sensor = MockDistanceSensor([80, None, 15])

        self.assertEqual(sensor.read_distance(), 80)
        self.assertIsNone(sensor.read_distance())
        self.assertEqual(sensor.read_distance(), 15)

    def test_repeated_exhaustion(self):

        sensor = MockDistanceSensor([80])

        sensor.read_distance()

        self.assertIsNone(sensor.read_distance())
        self.assertIsNone(sensor.read_distance())

    def test_interface_contract(self):

        with self.assertRaises(TypeError):
            SensorInterface()

    def test_independent_sensor_instances(self):

        sensor1 = MockDistanceSensor([80, 15])
        sensor2 = MockDistanceSensor([60, 20])

        self.assertEqual(sensor1.read_distance(), 80)
        self.assertEqual(sensor1.read_distance(), 15)
        self.assertEqual(sensor2.read_distance(), 60)


if __name__ == "__main__":
    unittest.main()