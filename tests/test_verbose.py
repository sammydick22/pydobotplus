import io
import struct
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

import serial

from pydobotplus import PTPMode
from pydobotplus.dobotplus import MODE_PTP, Dobot, DobotException
from pydobotplus.message import Message


def frame(msg_id=0, ctrl=0, params=None):
    if params is None:
        params = bytes(32)
    msg = Message()
    msg.id = msg_id
    msg.ctrl = ctrl
    msg.params = bytearray(params)
    return bytes(msg.bytes())


class FakeSerial:
    instances = []

    def __init__(self, port, *args, **kwargs):
        self.name = str(port)
        self.is_open = True
        self.written = []
        self._rx = bytearray()
        self._queued = []
        FakeSerial.instances.append(self)

    def queue(self, payload):
        self._queued.append(payload)

    def reset_input_buffer(self):
        self._rx.clear()

    def write(self, data):
        blob = bytes(data)
        self.written.append(blob)
        if self._queued:
            payload = self._queued.pop(0)
        elif len(blob) > 3 and blob[3] == 246:
            payload = frame(246)
        else:
            payload = frame()
        self._rx.extend(payload)
        return len(blob)

    def read(self, n=1):
        if not self._rx:
            return b""
        take = min(n, len(self._rx))
        out = bytes(self._rx[:take])
        del self._rx[:take]
        return out

    def close(self):
        self.is_open = False

    def isOpen(self):
        return self.is_open


class EmptySerial(FakeSerial):
    def write(self, data):
        blob = bytes(data)
        self.written.append(blob)
        return len(blob)

    def read(self, n=1):
        return b""


class BoomSerial(FakeSerial):
    def __init__(self, port, *args, **kwargs):
        raise serial.SerialException("nope")


class VerboseMergeTests(unittest.TestCase):
    def setUp(self):
        FakeSerial.instances.clear()

    def _open(self, verbose=False, stdout=None):
        with patch("pydobotplus.dobotplus.serial.Serial", FakeSerial):
            bot = Dobot("COM9", verbose)
        return bot, FakeSerial.instances[-1]

    def test_verbose_prints_modified2_trail(self):
        buf = io.StringIO()
        with patch("pydobotplus.dobotplus.serial.Serial", FakeSerial), redirect_stdout(buf):
            bot = Dobot("COM9", True)
            link = FakeSerial.instances[-1]
            link.queue(frame(10, 0, struct.pack("8f", 1, 2, 3, 4, 5, 6, 7, 8)))
            pose = bot.pose()
            bot.wait(250)
            bot.set_eio(4, 1)
            bot.get_eio(4)
            bot.close()

        text = buf.getvalue().splitlines()
        self.assertEqual(pose, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0))
        self.assertEqual(text[0], "pydobot: COM9 open")
        self.assertTrue(any(line.startswith("pydobot: >> ") for line in text))
        self.assertTrue(any(line.startswith("pydobot: << ") for line in text))
        self.assertIn(
            "pydobot: x:1.0 y:2.0 z:3.0 r:4.0 j1:5.0 j2:6.0 j3:7.0 j4:8.0",
            text,
        )
        self.assertEqual(text[-1], "pydobot: COM9 closed")

        waits = [packet for packet in link.written if packet[3] == 110]
        self.assertEqual(len(waits), 1)
        self.assertEqual(waits[0][4], 0x03)
        self.assertEqual(waits[0][5:-1], struct.pack("I", 250))

        eio_set = [packet for packet in link.written if packet[3] == 131 and packet[4] == 0x01]
        eio_get = [packet for packet in link.written if packet[3] == 131 and packet[4] == 0x00]
        self.assertEqual(eio_set[-1][5:7], bytes([4, 1]))
        self.assertEqual(eio_get[-1][5], 4)

    def test_quiet_by_default_and_plus_move_defaults(self):
        buf = io.StringIO()
        with patch("pydobotplus.dobotplus.serial.Serial", FakeSerial), redirect_stdout(buf):
            bot = Dobot("COM9")
            link = FakeSerial.instances[-1]
            before = len(link.written)
            bot.move_to(10, 20, 30, 40)
            bot.close()

        self.assertFalse(bot.verbose)
        self.assertNotIn("pydobot:", buf.getvalue())
        self.assertNotIn("Position", buf.getvalue())
        ptp = [packet for packet in link.written[before:] if packet[3] == 84]
        self.assertEqual(ptp[-1][5], int(MODE_PTP.MOVJ_XYZ))
        self.assertNotIn("waiting for command", buf.getvalue())

    def test_move_to_wait_prints_progress_when_verbose(self):
        buf = io.StringIO()
        with patch("pydobotplus.dobotplus.serial.Serial", FakeSerial), redirect_stdout(buf):
            bot = Dobot("COM9", verbose=True)
            bot.move_to(10, 20, 30, 40)
        text = buf.getvalue()
        self.assertIn("pydobot: waiting for command", text)
        self.assertIn("pydobot: command 0 executed", text)

    def test_failed_open_prints_and_raises(self):
        buf = io.StringIO()
        with patch("pydobotplus.dobotplus.serial.Serial", BoomSerial), redirect_stdout(buf):
            with self.assertRaises(DobotException):
                Dobot("COM9", verbose=True)
        self.assertIn("pydobot: failed to open serial port", buf.getvalue())

    def test_empty_read_raises_dobot_exception(self):
        with patch("pydobotplus.dobotplus.serial.Serial", EmptySerial):
            with self.assertRaises(DobotException):
                Dobot("COM9")

    def test_conveyor_speed_guard_uses_dobot_exception(self):
        with patch("pydobotplus.dobotplus.serial.Serial", FakeSerial):
            bot = Dobot("COM9")
        with self.assertRaises(DobotException):
            bot.conveyor_belt_distance(101, 10)

    def test_ptp_mode_alias_and_checksum_width(self):
        self.assertIs(PTPMode, MODE_PTP)
        msg = Message()
        msg.id = 1
        msg.ctrl = 2
        msg.params = bytearray([3, 4])
        raw = msg.bytes()
        total = (1 + 2 + 3 + 4) % 256
        expected = (256 - total) % 256
        self.assertEqual(raw[-1], expected)


if __name__ == "__main__":
    unittest.main()
