"""Exercise the Linux host tool without opening any real HID devices."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch, call

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import sw3_sync as sw


class Control(unittest.TestCase):
    radios = [(1, 11), (3, 13), (4, 14)]

    @patch.object(sw, 'command')
    def test_preflight(self, command):
        for group in [self.radios[:2], [(1, 11), (1, 12), (4, 14)], [(1, 11), (2, 12), (3, 13)]]:
            with self.assertRaises(ValueError):
                sw.configure(group, 'track')
        command.assert_not_called()

    @patch.object(sw, 'command')
    def test_order(self, command):
        sw.configure(self.radios, 'monitor')
        self.assertEqual(command.call_args_list, [call(13, 1, 3), call(14, 1, 4), call(11, 2, 1)])

    @patch.object(sw, 'command')
    def test_failure(self, command):
        command.side_effect = [None, TimeoutError(), None, None, None]
        with self.assertRaises(OSError):
            sw.configure(self.radios, 'track')
        self.assertEqual(command.call_args_list, [call(13, 3, 3), call(14, 3, 4),
                                                 call(11, 0, 1), call(13, 0, 3), call(14, 0, 4)])

    @patch.object(sw, 'command')
    @patch.object(sw, 'extended')
    def test_root(self, extended, command):
        extended.side_effect = lambda fd: (fd, 11, 0, 0, 0)
        sw.configure(self.radios, 'full')
        self.assertEqual(command.call_args_list, [call(13, 4, 3, 11), call(14, 4, 4, 11), call(11, 4, 1, 11)])
        command.reset_mock()
        extended.side_effect = lambda fd: (11, 11, 0, 0, 0)
        with self.assertRaises(ValueError):
            sw.configure(self.radios, 'rf1')
        command.assert_not_called()

    @patch.object(sw, '_exchange')
    def test_extension(self, exchange):
        prefix = sw.STATUS.pack(83, 1, 3, 0, 0, 2, 0, 0, 0, 0, 0, 0)
        for data in (prefix, prefix.ljust(61, bytes(1))):
            exchange.return_value = data
            with self.assertRaises(OSError):
                sw.configure(self.radios, 'rf1')
        values = (1, 7, 12, 34, 56)
        exchange.return_value = prefix + sw.struct.pack('<5IB', *values, 2)
        self.assertEqual(sw.extended(13), values)

    @patch.object(sw, 'command')
    @patch.object(sw, 'extended')
    def test_root_mismatch(self, extended, command):
        extended.side_effect = [(11,), (13,), (14,), (13, 99)]
        with self.assertRaises(OSError):
            sw.configure(self.radios, 'rf1')
        self.assertEqual(command.call_args_list, [call(13, 5, 3, 11), call(11, 0, 1),
                                                 call(13, 0, 3), call(14, 0, 4)])

    @patch.object(sw.time, 'sleep')
    @patch.object(sw, '_exchange')
    def test_save_hybrid(self, exchange, sleep):
        saved = set()
        def simulate(fd, mode=255, expected=0, root=0, backup=0, save=False):
            if mode != 255:
                self.assertEqual(expected, fd - 10)
                self.assertTrue(save)
                if mode == 6:
                    self.assertEqual((root, backup), (11, 13))
                    saved.add(fd)
                else:
                    self.assertEqual((mode, root, backup), (0, 0, 0))
                    saved.discard(fd)
            data = bytearray(61)
            sw.struct.pack_into('<II', data, 30, fd, root)
            data[50:53] = bytes([2, 3, fd in saved])
            return data
        exchange.side_effect = simulate
        sw.configure(self.radios, 'hybrid', True)
        self.assertEqual(saved, {11, 13, 14})
        sw.configure(self.radios, 'off', True)
        self.assertFalse(saved)
        with self.assertRaises(ValueError):
            sw.configure(self.radios, 'rf1', True)
        with self.assertRaises(ValueError):
            sw.configure(self.radios[:2], 'hybrid', True)

    @patch.object(sw, '_exchange', return_value=bytes(61))
    def test_legacy_firmware(self, exchange):
        with self.assertRaises(OSError):
            sw.configure(self.radios, 'hybrid')
        exchange.assert_called_once_with(11)

    @patch.object(sw.secrets, 'randbelow', return_value=0)
    @patch.object(sw.select, 'select', return_value=([11], [], []))
    @patch.object(sw.os, 'read')
    @patch.object(sw.os, 'write', return_value=65)
    def test_protocol(self, write, read, select, rand):
        report = (83, 1, 3, 3, 3, 2, 101, 4, 2000, 2000, -4, 23)
        read.return_value = bytes([0x45, 128, 0]) + sw.STATUS.pack(*report)
        self.assertEqual(sw.command(11, 3, 3), report)
        write.assert_called_once_with(11, bytes([0, 0x45, 128, 3, 83, 3]).ljust(65, b'\0'))
        report = (83, 1, 3, 4, *report[4:])
        read.return_value = bytes([0x45, 128, 0]) + sw.STATUS.pack(*report)
        self.assertEqual(sw.command(13, 4, 3, 0x12345678), report)
        write.assert_called_with(13, bytes([0, 0x45, 128, 4, 83, 3, 120, 86, 52, 18]).ljust(65, bytes(1)))
        counters = (2, 200, 202, 4, 300, 2)
        read.return_value = bytes([0x45, 128, 0, 83, 4, 3]) + sw.struct.pack('<B5I', *counters)
        self.assertEqual(sw.timing_status(13, 3), counters)
        write.assert_called_with(13, bytes([0, 0x45, 128, 254, 83, 3, 255]).ljust(65, bytes(1)))
        with self.assertRaises(OSError):
            sw.timing_status(14, 4)
        with self.assertRaises(ValueError):
            sw.timing_status(11, 1)
        read.return_value = bytes([0x45, 128, 0]) + bytes(61)
        with self.assertRaises(OSError):
            sw.command(11)


if __name__ == '__main__':
    unittest.main()
