import json
import sys
import threading
import unittest
import urllib.request
from http.server import ThreadingHTTPServer

sys.path.insert(0, __import__('pathlib').Path(__file__).parent.as_posix())
import server  # noqa: E402


class ProtocolTests(unittest.TestCase):
    def test_packet_and_signed_values(self):
        packet = server.make_packet(1, 1)
        self.assertEqual(packet.hex(), 'ffff010201fb')
        self.assertEqual(server.signed_word(0x12, 0), 0x12)
        self.assertEqual(server.signed_word(0x0A, 0x80), -10)
        self.assertEqual(server.encode_signed(-10), (10, 128))

    def test_demo_motion_and_registers(self):
        protocol = server.ServoProtocol()
        protocol.connect('', 115200, 50, demo=True)
        self.assertTrue(protocol.ping(1))
        protocol.set_position(1, 3000, 1200, 50)
        first = protocol.feedback(1)
        self.assertEqual(first.target, 3000)
        protocol.write_register(1, 40, [0])
        self.assertEqual(protocol.read_register(1, 40), [0])
        protocol.close()
        self.assertFalse(protocol.connected)


class HttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.httpd = ThreadingHTTPServer(('127.0.0.1', 0), server.Handler)
        cls.thread = threading.Thread(target=cls.httpd.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f'http://127.0.0.1:{cls.httpd.server_port}'

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.thread.join(timeout=2)

    def request(self, path, payload=None):
        body = None if payload is None else json.dumps(payload).encode()
        request = urllib.request.Request(self.base + path, data=body, headers={'Content-Type': 'application/json'} if body else {})
        with urllib.request.urlopen(request, timeout=2) as response:
            return response.status, json.loads(response.read())

    def test_state_and_action_endpoints(self):
        status, state = self.request('/api/state')
        self.assertEqual(status, 200)
        self.assertTrue(state['ok'])
        self.assertTrue(state['demo'])
        status, result = self.request('/api/action', {'action': 'move', 'id': 1, 'position': 2500, 'speed': 900, 'acceleration': 40})
        self.assertEqual(status, 200)
        self.assertTrue(result['ok'])
        status, register = self.request('/api/register', {'operation': 'write', 'id': 1, 'address': 40, 'values': [1]})
        self.assertEqual(status, 200)
        self.assertEqual(register['values'], [1])
        status, firmware = self.request('/api/firmware/preflight', {
            'id': 1,
            'name': 'sts3215.bin',
            'size': 128,
            'sha256': 'a' * 64,
        })
        self.assertEqual(status, 200)
        self.assertTrue(firmware['ready'])


if __name__ == '__main__':
    unittest.main()
