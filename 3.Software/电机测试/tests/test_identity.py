"""CANable identity checks. Both USB enumeration and opening are mocked."""
import unittest
from unittest.mock import patch

from app.can_driver import transport
from app.can_driver.transport import _Usb


class CanableIdentityTests(unittest.TestCase):
    def setUp(self):
        self.detect = self.enterContext(patch.object(transport.Canable, "detect"))
        self.usb = self.enterContext(patch.object(transport, "_Usb"))

    def available(self, *serials):
        self.detect.return_value = [
            {"serial_number": serial, "path": f"usb-{index}"}
            for index, serial in enumerate(serials)
        ]

    def test_recovery_clears_only_selected_bulk_endpoints(self):
        from unittest.mock import Mock, call
        handle = Mock()
        handle.usb, handle.output, handle.input = 7, 2, 129
        _Usb.recover_pipes(handle)
        self.assertEqual(handle.w.mock_calls, [
            call.WinUsb_ResetPipe(7, 2), call.WinUsb_ResetPipe(7, 129),
            call.WinUsb_FlushPipe(7, 129)])

    def test_requested_adapter_replaced_before_open(self):
        # The UI saw A, but only B is present when the CAN worker enumerates.
        self.available("B")
        bus = transport.Canable(serial_number="A")
        with self.assertRaises(OSError):
            bus._connect()
        self.usb.assert_not_called()
        self.assertEqual(bus.serial_number, "A")
        self.available("A")
        bus._connect()
        self.usb.assert_called_once_with("usb-0", low_latency=True)

    def test_select_requested_serial_among_peers(self):
        self.available("B", "A")
        bus = transport.Canable(serial_number="A")
        bus._connect()
        self.usb.assert_called_once_with("usb-1", low_latency=True)
        self.assertEqual(bus.serial_number, "A")

    def test_auto_select_only_adapter(self):
        self.available("B")
        bus = transport.Canable()
        bus._connect()
        self.usb.assert_called_once_with("usb-0", low_latency=True)
        self.assertEqual(bus.serial_number, "B")

    def test_missing_or_ambiguous_match_never_opens(self):
        for preferred, serials in (
            (None, ()), (None, ("A", "B")), ("A", ()), ("A", ("A", "A")),
            ("A", ("B", "C")), ("A", (None,)),
        ):
            with self.subTest(preferred=preferred, serials=serials):
                self.available(*serials)
                with self.assertRaises(OSError):
                    transport.Canable(preferred)._connect()
                self.usb.assert_not_called()

    def test_reconnect_stays_bound_to_initial_adapter(self):
        self.available("A")
        bus = transport.Canable()
        bus._connect()
        self.usb.reset_mock()
        self.available("B")
        bus._last_open_options = {}
        with patch.object(bus, "open", side_effect=bus._connect):
            with self.assertRaises(OSError):
                bus.reconnect()
        self.usb.assert_not_called()


if __name__ == "__main__":
    unittest.main()
