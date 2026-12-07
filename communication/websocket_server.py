import asyncio

from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

from communication.telemetry import (
    create_mock_snapshot,
    serialize_snapshot
)


HOST = "0.0.0.0"
PORT = 8081
UPDATE_INTERVAL = 0.5


async def handle_client(websocket):

    print("[WS] Client connected")

    sequence = 1

    try:

        while True:

            snapshot = create_mock_snapshot(sequence)

            message = serialize_snapshot(snapshot)

            await websocket.send(message)

            print(f"[WS] Snapshot {sequence} sent")

            sequence += 1

            await asyncio.sleep(UPDATE_INTERVAL)

    except ConnectionClosed:

        print("[WS] Client disconnected")


async def main():

    async with serve(handle_client, HOST, PORT):

        print(f"[WS] Server running on {HOST}:{PORT}")

        await asyncio.Future()


if __name__ == "__main__":

    asyncio.run(main())