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

    @patch.object(sw.secrets, 'randbelow', return_value=0)
    @patch.object(sw.select, 'select', return_value=([11], [], []))
    @patch.object(sw.os, 'read')
    @patch.object(sw.os, 'write', return_value=65)
    def test_protocol(self, write, read, select, rand):
        report = (83, 1, 3, 3, 3, 2, 101, 4, 2000, 2000, -4, 23)
        read.return_value = bytes([0x45, 128, 0]) + sw.STATUS.pack(*report)
        self.assertEqual(sw.command(11, 3, 3), report)
        write.assert_called_once_with(11, bytes([0, 0x45, 128, 3, 83, 3]).ljust(65, b'\0'))
        read.return_value = bytes([0x45, 128, 0]) + bytes(61)
        with self.assertRaises(OSError):
            sw.command(11)


if __name__ == '__main__':
    unittest.main()
