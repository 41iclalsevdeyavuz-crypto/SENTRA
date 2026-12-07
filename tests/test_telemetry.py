import json
import unittest

from communication.telemetry import (create_mock_snapshot,serialize_snapshot)


class TestTelemetry(unittest.TestCase):

    def setUp(self):
        self.snapshot = create_mock_snapshot()

    def test_message_type(self):
        self.assertEqual(
            self.snapshot["type"], "map_snapshot"
        )

    def test_interface_version(self):
        self.assertEqual(self.snapshot["version"], 1)

    def test_default_sequence(self):
        self.assertEqual(self.snapshot["sequence"], 1)

    def test_custom_sequence(self):
        snapshot = create_mock_snapshot(25)
        self.assertEqual(snapshot["sequence"], 25)

    def test_required_top_level_fields(self):
        expected_fields = {
            "type", "version", "sequence",
            "map", "robot", "sensors", "path"
        }

        self.assertEqual(set(self.snapshot.keys()), expected_fields)

    def test_map_fields(self):
        expected_fields = {
            "cellSizeCm", "originXcm", "originYcm",
            "rows", "cols", "grid"
        }

        self.assertEqual( set(self.snapshot["map"].keys()), expected_fields )

    def test_cell_size(self):
        self.assertEqual( self.snapshot["map"]["cellSizeCm"], 5)

    def test_grid_dimensions(self):
        map_data = self.snapshot["map"]

        self.assertEqual( len(map_data["grid"]), map_data["rows"] )

        for row in map_data["grid"]:
            self.assertEqual( len(row), map_data["cols"])

    def test_valid_grid_symbols(self):
        for row in self.snapshot["map"]["grid"]:
            for cell in row:
                self.assertIn(cell, {"?", ".", "X"})

    def test_robot_fields(self):
        expected_fields = {
            "gridX", "gridY", "xCm", "yCm",
            "headingDeg", "state"
        }

        self.assertEqual( set(self.snapshot["robot"].keys()), expected_fields)

    def test_robot_position_bounds(self):
        robot = self.snapshot["robot"]
        map_data = self.snapshot["map"]

        self.assertTrue( 0 <= robot["gridX"] < map_data["cols"] )

        self.assertTrue( 0 <= robot["gridY"] < map_data["rows"] )

    def test_sensor_fields(self):
        expected_fields = {
            "forwardCm", "leftCm", "rightCm",
            "servoAngleDeg",
            "encoderLeft", "encoderRight"
        }

        self.assertEqual( set(self.snapshot["sensors"].keys()), expected_fields)

    def test_unavailable_sensor_values(self):
        for value in self.snapshot["sensors"].values():
            self.assertIsNone(value)

    def test_path_structure(self):
        for point in self.snapshot["path"]:
            self.assertEqual( set(point.keys()), {"gridX", "gridY"} )

    def test_path_bounds(self):
        map_data = self.snapshot["map"]

        for point in self.snapshot["path"]:
            self.assertTrue( 0 <= point["gridX"] < map_data["cols"] )

            self.assertTrue( 0 <= point["gridY"] < map_data["rows"] )

    def test_json_serialization(self):
        message = serialize_snapshot(self.snapshot)
        self.assertIsInstance(message, str)

    def test_json_round_trip(self):
        message = serialize_snapshot(self.snapshot)
        decoded = json.loads(message)

        self.assertEqual(decoded, self.snapshot)

    def test_independent_snapshots(self):
        first = create_mock_snapshot()
        second = create_mock_snapshot()

        first["robot"]["gridX"] = 0

        self.assertEqual( second["robot"]["gridX"], 2 )


if __name__ == "__main__":
    unittest.main()