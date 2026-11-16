"""Firmware line protocol + POSIX serial transport (PTY, no hardware)."""
import os
import pty
import select
import time
import unittest

from finger_sim.host.protocol import FirmwareReader, SerialTransport, parse_line

SWEEP = ("IMUALL t=123456;c0=41,123450,1,0.125,-0.250,-9.800,0.010,-0.020,0.030;"
         "c1=42,123451,1,0.000,0.000,-9.810,-0.110,0.120,-0.130;"
         "c2=none;"
         "c3=44,123453,1,-0.500,0.600,-9.700,1.000,-1.100,1.200")


class ProtocolParse(unittest.TestCase):
    def test_imuall_fields(self):
        ev = parse_line(SWEEP, receipt_time=5.0)
        self.assertEqual(ev.kind, "imu_all")
        self.assertEqual(sorted(ev.fields["imu"]), [0, 1, 2, 3])
        s = ev.fields["imu"][0]
        self.assertEqual((s["seq"], s["device_t_us"], s["valid"]), (41, 123450, True))
        self.assertAlmostEqual(s["gz"], 0.03)
        self.assertIsNone(ev.fields["imu"][2])

    def test_reader_keeps_latest_and_skips_invalid(self):
        r = FirmwareReader()
        now = time.monotonic()
        data = SWEEP.encode() + b"\r\nEVT DONE m=2 ms=40\r\n"
        events = r.feed(data, receipt_time=now)
        self.assertEqual(len(events), 2)
        self.assertEqual(events[1].fields["name"], "DONE")
        packets = r.packets(max_age_s=1000.0)
        self.assertEqual(sorted(packets), ["imu_ch0", "imu_ch1", "imu_ch3"])
        self.assertNotIn("imu_ch2", packets)
        self.assertEqual(packets["imu_ch3"]["gyro_sensor_rad_s"], [1.0, -1.1, 1.2])
        self.assertAlmostEqual(packets["imu_ch3"]["timestamp_s"], now)

    def test_partial_lines_are_buffered(self):
        r = FirmwareReader()
        now = time.monotonic()
        r.feed(b"IMUALL t=1;c0=1,1,1,0,0,-9.8,0,0,", receipt_time=now)
        self.assertEqual(r.packets(1000.0), {})
        r.feed(b"0\r\n", receipt_time=now)
        self.assertIn("imu_ch0", r.packets(1000.0))

    def test_invalid_channel_removes_previously_valid_measurement(self):
        reader = FirmwareReader()
        now = time.monotonic()
        reader.feed(SWEEP.encode() + b"\n", receipt_time=now)
        self.assertIn("imu_ch0", reader.packets(1.0))
        reader.feed(b"IMUALL t=123500;c0=none;c1=none;c2=none;c3=none\n",
                    receipt_time=now + 0.01)
        self.assertEqual(reader.packets(1.0), {})

    def test_retransmitting_same_device_sample_does_not_refresh_its_age(self):
        reader = FirmwareReader()
        now = time.monotonic()
        reader.feed(SWEEP.encode() + b"\n", receipt_time=now)
        reader.feed(SWEEP.encode() + b"\n", receipt_time=now + 0.20)
        self.assertEqual(reader.latest["imu_ch0"]["timestamp_s"], now)


class PtyTransport(unittest.TestCase):
    def test_read_only_open_never_enables_motors(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        transport = SerialTransport(os.ttyname(slave), stream_hz=20, auto_arm=False)
        self.addCleanup(transport.close)
        ready, _, _ = select.select([master], [], [], 1.0)
        self.assertEqual(ready, [master])
        commands = os.read(master, 4096).decode().splitlines()
        self.assertEqual(commands, ["STREAM 20"])

    def test_reads_firmware_sweep_from_a_pty(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        tr = SerialTransport(os.ttyname(slave), stream_hz=0, auto_arm=False)
        self.addCleanup(tr.close)
        os.write(master, SWEEP.encode("ascii") + b"\r\n")
        deadline = time.monotonic() + 2.0
        packets = {}
        while time.monotonic() < deadline:
            packets = tr.imu_packets(max_age_s=1000.0)
            if len(packets) == 3:
                break
            time.sleep(0.01)
        self.assertEqual(sorted(packets), ["imu_ch0", "imu_ch1", "imu_ch3"])
        self.assertAlmostEqual(packets["imu_ch1"]["accel_sensor_m_s2"][2], -9.81)


if __name__ == "__main__":
    unittest.main()
