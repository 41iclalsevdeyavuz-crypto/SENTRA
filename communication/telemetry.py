import json


def create_mock_snapshot(sequence=1):

    snapshot = {
        "type": "map_snapshot",
        "version": 1,
        "sequence": sequence,

        "map": {
            "cellSizeCm": 5,
            "originXcm": 0,
            "originYcm": 0,
            "rows": 5,
            "cols": 5,
            "grid": [
                "?????",
                "?...?",
                "?...?",
                "?..X?",
                "?????"
            ]
        },

        "robot": {
            "gridX": 2,
            "gridY": 2,
            "xCm": 10,
            "yCm": 10,
            "headingDeg": 0,
            "state": "EXPLORING"
        },

        "sensors": {
            "forwardCm": None,
            "leftCm": None,
            "rightCm": None,
            "servoAngleDeg": None,
            "encoderLeft": None,
            "encoderRight": None
        },

        "path": [
            {
                "gridX": 2,
                "gridY": 2
            },
            {
                "gridX": 3,
                "gridY": 2
            }
        ]
    }

    return snapshot


def serialize_snapshot(snapshot):

    return json.dumps(snapshot)