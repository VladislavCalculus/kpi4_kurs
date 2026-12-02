"""Direct byte input and callback output, with no transport or external process."""
import os
import struct
import subprocess
import unittest

from common import ROOT, count, item, estimated, gps, frame, crc_x25

BRIDGE = os.environ.get('TRAJECTORY_MODULE_BRIDGE', str(ROOT / 'build/module_bridge'))
RUNNER = os.environ.get('TRAJECTORY_RUNNER', str(ROOT / 'build/runner'))


def feed(data, measured=1000000, now=1000000):
    return f'feed {measured} {now} {data.hex()}'


def run(*commands, no_output=False, bad_config=False):
    mode = ['no-output'] if no_output else ['bad-config'] if bad_config else []
    process = subprocess.run([BRIDGE] + mode,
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
    extra = {22: 220, 47: 153, 51: 196, 84: 143, 253: 83}[msgid]
    assert crc_x25(frame[1:10 + length] + bytes([extra])) == int.from_bytes(frame[10 + length:12 + length], 'little')
    return msgid, frame[10:10 + length].ljust(255, b'\0')


def mission():
    return [feed(count(2)), feed(item(0, lat=500000000, lon=300000000)),
            feed(item(1, lat=500000000, lon=300013950))]


def param_set(name, value, ptype=9, target=7):
    payload = struct.pack('<fBB16sB', value, target, 1, name.encode('ascii'), ptype)
    return frame(23, payload)


def param_read(name='', index=-1):
    return frame(20, struct.pack('<hBB16s', index, 7, 1, name.encode('ascii')))


def param_value(packet):
    kind, payload = decode(packet)
    assert kind == 22
    value, count, index, raw_name, ptype = struct.unpack_from('<fHH16sB', payload)
    return raw_name.split(b'\0', 1)[0].decode('ascii'), value, count, index, ptype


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
        statuses, outputs = run(feed(frame[:4]), feed(frame[4:]))
        self.assertEqual(statuses, [11, 0])  # incomplete, then accepted
        self.assertEqual([decode(packet)[0] for packet in outputs], [51])
        corrupted = bytearray(frame)
        corrupted[-1] ^= 1
        statuses, outputs = run(feed(bytes(corrupted)), feed(frame[:4]), feed(frame[4:]))
        self.assertIn(4, statuses)
        self.assertEqual(len(outputs), 1)
        self.assertEqual(decode(outputs[0])[0], 51)

    def test_corrupt_frame_error_not_hidden_by_next_valid_frame(self):
        p = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        corrupt = bytearray(p)
        corrupt[-1] ^= 1
        statuses, outputs = run(*mission(), 'start', feed(bytes(corrupt) + p, 1050000, 1050000))
        self.assertEqual(statuses[-1], 4)
        self.assertEqual([decode(packet)[0] for packet in outputs].count(84), 1)

    def test_stale_state_emits_no_target_and_can_recover(self):
        p = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        statuses, outputs = run(*mission(), 'start', feed(p, 0, 1000000),
                                feed(p, 1050000, 1050000))
        self.assertEqual(statuses[-2:], [6, 10])
        self.assertEqual([decode(packet)[0] for packet in outputs].count(84), 1)

    def test_poll_reports_missing_and_expired_state(self):
        p = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        statuses, outputs = run(*mission(), 'start', 'poll 1000000',
                                feed(p, 1050000, 1050000), 'poll 1200000',
                                'poll 1250001', feed(p, 1300000, 1300000))
        self.assertEqual(statuses[-5:], [6, 10, 10, 6, 10])
        self.assertEqual([decode(packet)[0] for packet in outputs].count(84), 2)

    def test_correction_status_and_speed_affect_output(self):
        # Same position ~10 m north of the route; only measured speed changes.
        results = []
        for east_speed in (200, 2000):
            p = estimated(lat=500000900, lon=300005580, north=0,
                          east=east_speed, down=0)
            statuses, outputs = run(*mission(), 'start', feed(p))
            self.assertEqual(statuses[-1], 9)  # corrected
            kind, payload = decode(outputs[-1])
            self.assertEqual(kind, 84)
            north, east, _ = struct.unpack_from('<fff', payload, 16)
            self.assertLess(north, 0)
            self.assertGreater(east, 0)
            results.append(north)
        self.assertGreater(abs(results[0]), abs(results[1]))

    def test_callback_observes_status_for_each_output(self):
        on_route = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        off_route = estimated(lat=500000900, lon=300005580, north=0, east=800, down=0)
        commands = [*mission(), 'start', feed(on_route, 1050000, 1050000),
                    feed(off_route, 1100000, 1100000)]
        result = subprocess.run([BRIDGE, 'output-status'], input='\n'.join(commands) + '\n',
                                text=True, capture_output=True, check=True)
        events = [int(line.split()[1]) for line in result.stdout.splitlines()
                  if line.startswith('event ')]
        self.assertEqual(events[-2:], [10, 9])  # on course, then corrected

    def test_start_and_callback_are_required(self):
        self.assertEqual(run('start')[0], [8])
        statuses, outputs = run(feed(count(2)), 'start', no_output=True)
        self.assertEqual(statuses, [7, 7])
        self.assertFalse(outputs)

    def test_invalid_initial_configuration_can_be_repaired(self):
        statuses, outputs = run('status', 'start', feed(param_set('CRUISE_MPS', 6)),
                                'status', bad_config=True)
        self.assertEqual(statuses, [12, 12, 13, 13])
        self.assertEqual(param_value(outputs[0])[1], 6)

    def test_parameter_list_read_and_validation(self):
        request_list = frame(21, struct.pack('<BB', 7, 1))
        statuses, outputs = run(feed(request_list), feed(param_read('CRUISE_MPS')),
                                feed(param_read(index=5)),
                                feed(param_set('CRUISE_MPS', 6)),
                                feed(param_set('CRUISE_MPS', -1)),
                                feed(param_set('CRUISE_MPS', float('nan'))),
                                feed(param_set('CRUISE_MPS', 4, ptype=6)),
                                feed(param_set('UNKNOWN', 1)),
                                feed(param_set('CRUISE_MPS', 4, target=99)))
        self.assertEqual(len(outputs), 19)  # 12 list + 2 read + 4 set + warning
        values = [param_value(packet) for packet in outputs if decode(packet)[0] == 22]
        self.assertEqual(len(values), 18)
        self.assertEqual([v[3] for v in values[:12]], list(range(12)))
        self.assertTrue(all(v[2] == 12 and v[4] == 9 for v in values))
        self.assertEqual([v[1] for v in values[12:]], [8, 8, 6, 6, 6, 6])
        self.assertEqual(statuses[3:8], [13, 12, 12, 12, 12])
        self.assertEqual(decode(outputs[-1])[0], 253)

    def test_parameter_v2_zero_tail_and_short_v1(self):
        # MAVLink 2 may omit zero component ID even within the base payload.
        header2 = bytes((1, 0, 0, 0, 42, 190, 21, 0, 0))
        payload2 = bytes((7,))
        packet2 = b'\xfd' + header2 + payload2 + struct.pack(
            '<H', crc_x25(header2 + payload2 + bytes((159,))))
        # MAVLink 1 cannot shorten the base payload of PARAM_REQUEST_LIST.
        header1 = bytes((1, 0, 42, 190, 21))
        packet1 = b'\xfe' + header1 + payload2 + struct.pack(
            '<H', crc_x25(header1 + payload2 + bytes((159,))))
        statuses, outputs = run(feed(packet2), feed(packet1))
        self.assertEqual(statuses[-1], 4)
        self.assertEqual(len(outputs), 12)
        self.assertTrue(all(decode(packet)[0] == 22 for packet in outputs))

    def test_configuration_changes_live_output_without_losing_progress(self):
        p = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        statuses, outputs = run(*mission(), 'start', feed(p, 1050000, 1050000),
                                feed(param_set('CRUISE_MPS', 4), 1075000, 1075000),
                                feed(p, 1100000, 1100000))
        targets = [payload for packet in outputs for kind, payload in [decode(packet)] if kind == 84]
        self.assertEqual(statuses[-2:], [13, 10])
        self.assertAlmostEqual(struct.unpack_from('<f', targets[0], 20)[0], 8)
        self.assertAlmostEqual(struct.unpack_from('<f', targets[1], 20)[0], 4)

    def test_reconfiguration_preserves_timestamp_order(self):
        p = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        statuses, outputs = run(*mission(), 'start', feed(p, 1050000, 1050000),
                                feed(param_set('MAX_AGE_MS', 300), 1075000, 1075000),
                                feed(p, 1050000, 1100000), feed(p, 1150000, 1150000))
        self.assertEqual(statuses[-3:], [13, 6, 10])
        self.assertEqual([decode(packet)[0] for packet in outputs].count(84), 2)

    def test_sensor_mode_change_requires_new_sample(self):
        p = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        raw = gps(fix=3, lat=500000000, lon=300000000, speed=800, course=9000)
        statuses, outputs = run(*mission(), 'start', feed(p, 1050000, 1050000),
                                feed(param_set('STATE_MODE', 1), 1075000, 1075000),
                                'poll 1100000', feed(raw, 1150000, 1150000))
        self.assertEqual(statuses[-3:], [13, 6, 10])
        self.assertEqual([decode(packet)[0] for packet in outputs].count(84), 2)

    def test_live_reconfiguration_rejects_invalid_route(self):
        p = estimated(lat=500000000, lon=300000000, north=0, east=0, down=0)
        statuses, outputs = run(*mission(), 'start', feed(param_set('MIN_SEG_M', 200)),
                                feed(p, 1050000, 1050000))
        self.assertEqual(statuses[-2:], [12, 10])
        self.assertEqual([param_value(x)[1] for x in outputs if decode(x)[0] == 22], [1])
        self.assertEqual(decode(outputs[-1])[0], 84)

    def test_incompatible_sensor_time_limits_leave_values_unchanged(self):
        statuses, outputs = run(feed(param_set('MAX_DELAY_MS', 300)),
                                feed(param_read('MAX_DELAY_MS')),
                                feed(param_set('MAX_AGE_MS', 500)),
                                feed(param_set('MAX_DELAY_MS', 300)))
        self.assertEqual(statuses, [12, 12, 13, 13])
        self.assertEqual([param_value(packet)[1] for packet in outputs], [200, 200, 500, 300])

    def test_raw_gps_quality_and_reading_type(self):
        config = [feed(param_set('STATE_MODE', 1)), feed(param_set('MIN_GPS_FIX', 3)),
                  feed(param_set('MAX_HACC_M', 0.5))]
        def sample(fix, hacc):
            return gps(fix=fix, lat=500000000, lon=300000000, speed=800,
                       course=9000, hacc=hacc)
        statuses, outputs = run(*config, *mission(), 'start',
                                feed(sample(2, 250), 1050000, 1050000),
                                feed(sample(3, 1000), 1100000, 1100000),
                                feed(sample(3, 250), 1150000, 1150000))
        self.assertEqual(statuses[-3:], [6, 6, 10])
        self.assertEqual([decode(packet)[0] for packet in outputs].count(84), 1)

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

    def test_repeatable_module_output_for_same_input(self):
        p = estimated(lat=500000900, lon=300005580, north=0, east=800, down=0)
        commands = [feed(param_set('CRUISE_MPS', 6)), *mission(), 'start', feed(p)]
        self.assertEqual(run(*commands), run(*commands))


if __name__ == '__main__':
    unittest.main()
