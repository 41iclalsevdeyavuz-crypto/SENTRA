import asyncio
import json
import unittest

from websockets.asyncio.server import serve
from websockets.asyncio.client import connect
from communication.websocket_server import handle_client
from communication.telemetry import create_mock_snapshot


class TestWebSocketIntegration( unittest.IsolatedAsyncioTestCase):

    async def asyncSetUp(self):
        self.server = await serve( handle_client, "127.0.0.1", 0 )
        self.port = ( self.server.sockets[0].getsockname()[1] )
        self.url = f"ws://127.0.0.1:{self.port}"

    async def asyncTearDown(self):
        self.server.close()
        await self.server.wait_closed()

    async def receive_snapshot(self, websocket):
        message = await asyncio.wait_for( websocket.recv(),timeout=5) 
        return json.loads(message)

    async def test_client_connection(self):
        async with connect(self.url) as websocket:
            self.assertIsNotNone(websocket)

    async def test_receive_json_snapshot(self):
        async with connect(self.url) as websocket:
            snapshot = await self.receive_snapshot(websocket )
            self.assertIsInstance(snapshot, dict)

    async def test_message_type_and_version(self):
        async with connect(self.url) as websocket:
            snapshot = await self.receive_snapshot(websocket)
            self.assertEqual( snapshot["type"], "map_snapshot")
            self.assertEqual(snapshot["version"], 1)

    async def test_initial_sequence(self):
        async with connect(self.url) as websocket:
            snapshot = await self.receive_snapshot( websocket)
            self.assertEqual(snapshot["sequence"], 1)

    async def test_sequential_messages(self):
        async with connect(self.url) as websocket:
            sequences = []
            for _ in range(3):
                snapshot = await self.receive_snapshot( websocket)
                sequences.append( snapshot["sequence"])
            self.assertEqual( sequences, [1, 2, 3])

    async def test_snapshot_matches_telemetry(self):
        async with connect(self.url) as websocket:
            snapshot = await self.receive_snapshot( websocket)
            expected = create_mock_snapshot(1)
            self.assertEqual(snapshot, expected)

    async def test_multiple_clients(self):
        async with connect(self.url) as client1:
            async with connect(self.url) as client2:
                snapshot1, snapshot2 = (await asyncio.gather( self.receive_snapshot(client1), self.receive_snapshot(client2) ))
                self.assertEqual( snapshot1["sequence"], 1)
                self.assertEqual( snapshot2["sequence"], 1)

    async def test_client_reconnection(self):
        async with connect(self.url) as websocket:
            first = await self.receive_snapshot(websocket)
            self.assertEqual(first["sequence"], 1)

        async with connect(self.url) as websocket:
            second = await self.receive_snapshot(websocket)
            self.assertEqual(second["sequence"], 1)


if __name__ == "__main__":
    unittest.main()