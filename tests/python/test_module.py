"""Direct byte input and callback output, with no transport or external process."""
import os
import struct
import subprocess
import unittest

from common import ROOT, count, item, estimated, crc_x25

BRIDGE = os.environ.get('TRAJECTORY_MODULE_BRIDGE', str(ROOT / 'build/module_bridge'))
RUNNER = os.environ.get('TRAJECTORY_RUNNER', str(ROOT / 'build/runner'))


def feed(data, measured=1000000, now=1000000):
    return f'feed {measured} {now} {data.hex()}'


def run(*commands, no_output=False):
    process = subprocess.run([BRIDGE] + (['no-output'] if no_output else []),
        input='\n'.join(commands) + '\n', text=True, capture_output=True, check=True)
    outputs, statuses = [], []
    for line in process.stdout.splitlines():
        key, value = line.split(' ', 1)
        if key == 'out':
            outputs.append(bytes.fromhex(value))
        else:
            statuses.append(int(value))
    return statuses, outputs


def decode(frame):
    assert frame[0] == 253
    length = frame[1]
    msgid = int.from_bytes(frame[7:10], 'little')
    extra = {47: 153, 51: 196, 84: 143}[msgid]
    assert crc_x25(frame[1:10 + length] + bytes([extra])) == int.from_bytes(frame[10 + length:12 + length], 'little')
    return msgid, frame[10:10 + length].ljust(255, b'\0')


def mission():
    return [feed(count(2)), feed(item(0, lat=500000000, lon=300000000)),
            feed(item(1, lat=500000000, lon=300013950))]


class ModuleTests(unittest.TestCase):
    def test_mission_and_output_from_callback(self):
        position = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        statuses, outputs = run(*mission(), 'start', feed(position, 1050000, 1050000))
        self.assertEqual(statuses[-2:], [2, 10])
        decoded = [decode(frame) for frame in outputs]
        self.assertEqual([kind for kind, _ in decoded], [51, 51, 47, 84])
        self.assertEqual(decoded[2][1][2], 0)  # MAV_MISSION_ACCEPTED
        payload = decoded[-1][1]
        vx, vy, vz = struct.unpack_from('<fff', payload, 16)
        self.assertAlmostEqual(vx, 0, places=4)
        self.assertGreater(vy, 0)
        self.assertEqual(vz, 0)
        self.assertEqual(struct.unpack_from('<HBBB', payload, 48), (3527, 9, 2, 1))

    def test_fragmentation_and_crc_error(self):
        frame = count(2)
        corrupted = bytearray(frame)
        corrupted[-1] ^= 1
        statuses, outputs = run(feed(bytes(corrupted)), feed(frame[:4]), feed(frame[4:]))
        self.assertIn(4, statuses)
        self.assertEqual(len(outputs), 1)
        self.assertEqual(decode(outputs[0])[0], 51)

    def test_stale_state_emits_no_target_and_can_recover(self):
        p = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        statuses, outputs = run(*mission(), 'start', feed(p, 0, 1000000),
                                feed(p, 1050000, 1050000))
        self.assertEqual(statuses[-2:], [6, 10])
        self.assertEqual([decode(packet)[0] for packet in outputs].count(84), 1)

    def test_start_and_callback_are_required(self):
        self.assertEqual(run('start')[0], [8])
        statuses, outputs = run(feed(count(2)), 'start', no_output=True)
        self.assertEqual(statuses, [7, 7])
        self.assertFalse(outputs)

    def test_completion_and_invalid_mission(self):
        initial = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        final = estimated(lat=500000000, lon=300013950, north=0, east=0, down=0)
        statuses, outputs = run(*mission(), 'start', feed(initial),
                                feed(final, 1050000, 1050000),
                                feed(final, 1100000, 1100000))
        self.assertEqual(statuses[-2:], [3, 3])
        self.assertEqual([decode(packet)[0] for packet in outputs].count(84), 1)
        statuses, outputs = run(feed(count(1)), feed(item(0, command=22)), 'start')
        self.assertEqual(statuses[-2:], [5, 8])
        self.assertNotEqual(decode(outputs[-1])[1][2], 0)

    def test_runner_from_a_to_b(self):
        result = subprocess.run([RUNNER], text=True, capture_output=True, check=True)
        self.assertIn('completed=1', result.stdout)
        self.assertIn('mavlink_targets=', result.stdout)


if __name__ == '__main__':
    unittest.main()
