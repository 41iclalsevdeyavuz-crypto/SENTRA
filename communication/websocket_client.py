import json
import time

from websockets.sync.client import connect


SERVER_URL = "ws://127.0.0.1:8081"
MESSAGE_COUNT = 5


def main():

    with connect(SERVER_URL) as websocket:

        print("[CLIENT] Connected to server")

        previous_sequence = None
        previous_time = None

        for i in range(MESSAGE_COUNT):

            raw_message = websocket.recv(timeout=5)

            current_time = time.monotonic()

            snapshot = json.loads(raw_message)

            sequence = snapshot["sequence"]

            print(f"\n[CLIENT] Message {i + 1}")
            print(f"Sequence: {sequence}")
            print(f"Type: {snapshot['type']}")
            print(f"Version: {snapshot['version']}")
            print(f"Robot state: {snapshot['robot']['state']}")

            if previous_sequence is not None:
                if sequence != previous_sequence + 1:
                    raise ValueError("Invalid sequence")

            if previous_time is not None:
                interval = current_time - previous_time
                print(f"Interval: {interval:.3f} seconds")

            previous_sequence = sequence
            previous_time = current_time

            if i == 0:
                print(json.dumps(snapshot, indent=4))

        print("\n[CLIENT] All messages received successfully")

    print("[CLIENT] Connection closed")


if __name__ == "__main__":
    main()