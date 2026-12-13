from __future__ import annotations

import unittest
from types import SimpleNamespace
from unittest.mock import patch

from robot_station.adapters.fafu_arm import NO_DEBUG_BOARD, resolve_live_serial_port


class ResolveLiveSerialPortTests(unittest.TestCase):
    def test_auto_refuses_ambiguous_boards(self) -> None:
        with self.assertRaisesRegex(RuntimeError,"多个"):
            resolve_live_serial_port("auto", ["COM3", "COM7"])
        self.assertEqual(
            resolve_live_serial_port("", [SimpleNamespace(port="COM7")]),
            "COM7",
        )

    def test_exact_com_match(self) -> None:
        self.assertEqual(resolve_live_serial_port("COM7", ["COM3", "COM7"]), "COM7")

    def test_no_board_raises(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "no USB debug board"):
            resolve_live_serial_port("auto", [])
        self.assertIn("debug board", NO_DEBUG_BOARD)

    def test_udev_symlink_is_passed_to_driver_verbatim(self) -> None:
        self.assertEqual(resolve_live_serial_port("/dev/fafu_debug_board", ["/dev/ttyUSB0"]),
                         "/dev/fafu_debug_board")

    def test_port_selection_never_opens_or_resolves_paths(self) -> None:
        with patch("os.path.realpath", side_effect=AssertionError("不应解析实际设备")), \
             patch("os.path.exists", side_effect=AssertionError("不应探测实际设备")):
            self.assertEqual(resolve_live_serial_port("/dev/serial/by-id/FAFU", []), "/dev/serial/by-id/FAFU")

    def test_preferred_not_enumerated_is_never_substituted(self) -> None:
        for preferred, other in (("/dev/fafu_debug_board", "/dev/ttyUSB1"), ("COM9", "COM3")):
            self.assertEqual(resolve_live_serial_port(preferred, [other]), preferred)

    def test_invalid_preferred_and_invalid_automatic_candidates_are_rejected(self) -> None:
        for path in ("/dev/../config", "/dev/", "/dev//foo", "COM0", "invalid"):
            with self.assertRaises(ValueError):
                resolve_live_serial_port(path, ["COM3"])
            with self.assertRaises(ValueError):
                resolve_live_serial_port("auto", [path])

    def test_duplicate_com_enumerations(self) -> None:
        self.assertEqual(resolve_live_serial_port("auto", ["COM9","com9"]), "COM9")


if __name__ == "__main__":
    unittest.main()
