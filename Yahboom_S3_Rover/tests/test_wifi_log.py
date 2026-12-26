"""Parse wheel_fault / wheel_status UDP lines from old and extended firmware."""
import io
import sys
from contextlib import redirect_stdout
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import wheel_wifi_log as wl


class Decode(unittest.TestCase):
    OLD = ("wheel_fault trip_ms=681183 first=M2 cause=LOW_OR_REVERSE dt_us=9770 low_ms=410 "
           "ref_mm_s=-80 raw_mm_s=0 filtered_mm_s=0 prior_pwm=635,-637,-636,636 step_dH=0,0,0,0")
    NEW = (OLD +
           " stall_ms=20,410,12,8 filt_mm_s=82,0,-80,78 dH_400ms=-160,0,160,-160 nz_400ms=40,0,40,40")

    def test_old_fault(self):
        item = wl.decode(self.OLD.encode())
        self.assertIsNotNone(item)
        self.assertEqual(item['event'], 'wheel_fault')
        self.assertEqual(item['first'], 'M2')
        self.assertEqual(item['position'], '左后')
        self.assertEqual(item['cause'], 'LOW_OR_REVERSE')
        self.assertEqual(item['prior_pwm'], [635, -637, -636, 636])
        self.assertEqual(item['step_dH'], [0, 0, 0, 0])
        self.assertNotIn('stall_ms', item)

    def test_new_fault(self):
        item = wl.decode(self.NEW.encode())
        self.assertEqual(item['stall_ms'], [20, 410, 12, 8])
        self.assertEqual(item['filt_mm_s'], [82, 0, -80, 78])
        self.assertEqual(item['dH_400ms'], [-160, 0, 160, -160])
        self.assertEqual(item['nz_400ms'], [40, 0, 40, 40])

    def test_beacon(self):
        item = wl.decode(b'wheel_status uptime_ms=12345 reason=FEEDBACK')
        self.assertEqual(item['reason'], 'FEEDBACK')
        self.assertNotIn('dH', item)
        item = wl.decode(b'wheel_status uptime_ms=12345 reason=READY dH=3,-2,4,0')
        self.assertEqual(item['dH'], [3, -2, 4, 0])

    def test_single_and_multiple_quiet_channels(self):
        item = wl.decode(self.NEW.encode())
        self.assertIn('优先检查 M2', wl.fault_hint(item))
        item.update(stall_ms=[395, 410, 0, 0], dH_400ms=[0, 0, 5, -6], nz_400ms=[0, 0, 3, 4])
        hint = wl.fault_hint(item)
        self.assertIn('M1、M2', hint)
        self.assertNotIn('四路均无', hint)
        item.update(dH_400ms=[0]*4, nz_400ms=[0]*4)
        self.assertIn('四路均无', wl.fault_hint(item))

    def test_activity_with_zero_or_nonzero_net(self):
        item = wl.decode(self.NEW.encode())
        item['nz_400ms'][1] = 10
        self.assertIn('正负抵消', wl.fault_hint(item))
        item['dH_400ms'][1] = 13
        hint = wl.fault_hint(item)
        self.assertIn('M2 有非零增量', hint)
        self.assertNotIn('无非零增量', hint)
        item['nz_400ms'][1] = 0
        self.assertIn('不一致', wl.fault_hint(item))

    def test_spike_and_legacy_do_not_infer_stall(self):
        self.assertIn('只覆盖触发周期', wl.fault_hint(wl.decode(self.OLD.encode())))
        item = wl.decode(self.NEW.replace('LOW_OR_REVERSE', 'SPEED_SPIKE').encode())
        self.assertIn('尖峰', wl.fault_hint(item))
        self.assertNotIn('低反馈', wl.fault_hint(item))

    def test_live_beacon_and_repeated_snapshot(self):
        log, terminal = io.StringIO(), io.StringIO()
        rec = wl.Recorder(log)
        with redirect_stdout(terminal):
            for packet in (self.NEW, self.NEW, 'wheel_status uptime_ms=800000 reason=FEEDBACK dH=0,17,0,0'):
                rec.packet(packet.encode(), '127.0.0.1')
        self.assertEqual(terminal.getvalue().count('优先检查 M2'), 1)
        self.assertIn('[0, 17, 0, 0]', terminal.getvalue())
        self.assertEqual(len(log.getvalue().splitlines()), 3)

    def test_garbage(self):
        self.assertIsNone(wl.decode(b'not a diagnostic line'))
        self.assertIsNone(wl.decode(b'wheel_status uptime_ms=1 reason=NOPE'))
        self.assertIsNone(wl.decode(b'wheel_fault trip_ms=1 first=M5 cause=NOPE'))


if __name__ == '__main__':
    unittest.main()
