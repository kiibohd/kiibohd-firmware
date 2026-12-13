import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import qualify_usb as suite


class DescriptorTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.device = Path(self.temp.name) / "3-1"
        self.device.mkdir()
        for name, value in {"speed": "12", "bmAttributes": "a0"}.items():
            (self.device / name).write_text(value)
        descriptors = (
            (suite.usb.KEYBOARD, 29, "81029102"),
            (suite.usb.AUX, 16, "85028102"),
            (suite.usb.VIAL, 32, "810295209102"),
            (suite.usb.HID_IO, 64, "810295409102"),
        )
        self.interfaces = {}
        self.descriptors = {}
        next_out = 1
        for index, (key, size, reports) in enumerate(descriptors):
            iface = self.device / f"3-1:1.{index}"
            hid = iface / "test-hid"
            hid.mkdir(parents=True)
            self.descriptors[key] = hid / "report_descriptor"
            self.descriptors[key].write_bytes(bytes.fromhex("05010906a10175089501" + reports + "c0"))
            (iface / "bInterfaceNumber").write_text(f"{index:02x}")
            endpoints = [0x81 + index]
            if key != suite.usb.AUX:
                endpoints.append(next_out)
                next_out += 1
            for address in endpoints:
                ep = iface / f"ep_{address:02x}"
                ep.mkdir()
                for name, value in {
                    "bEndpointAddress": f"{address:02x}",
                    "type": "Interrupt",
                    "wMaxPacketSize": f"{size:04x}",
                    "bInterval": "01",
                }.items():
                    (ep / name).write_text(value)
            self.interfaces[key] = suite.usb.Interface(index, tuple(endpoints))

    def test_extracts_output_without_changing_input_only_api(self):
        parser = suite.usb.hid_descriptor
        data = self.descriptors[suite.usb.KEYBOARD].read_bytes()
        self.assertEqual(parser(data), ([(1, 6)], {0: 8}))
        self.assertEqual(parser(data, include_output=True), ([(1, 6)], {0: 8}, {0: 8}))

    def test_accepts_expected_endpoint_contract(self):
        with patch.object(suite.usb, "interfaces", return_value=self.interfaces):
            self.assertEqual(suite.check_endpoints(self.device), self.interfaces)

    def test_rejects_wrong_output_report_size(self):
        path = self.descriptors[suite.usb.VIAL]
        path.write_bytes(path.read_bytes().replace(b"\x95\x20", b"\x95\x01"))
        with patch.object(suite.usb, "interfaces", return_value=self.interfaces):
            with self.assertRaisesRegex(ValueError, "unexpected output report size"):
                suite.check_endpoints(self.device)


class PowerTests(unittest.TestCase):
    def test_restores_power_policy_on_failed_suspend(self):
        with tempfile.TemporaryDirectory() as directory:
            device = Path(directory)
            power = device / "power"
            power.mkdir()
            original = {"control": "on", "wakeup": "disabled", "autosuspend_delay_ms": "2000"}
            for name, value in original.items():
                (power / name).write_text(value)
            with patch.object(suite.usb, "wait_for", side_effect=ValueError("suspend timed out")):
                with self.assertRaisesRegex(ValueError, "suspend timed out"):
                    suite.check_runtime_power(suite.BOARDS["kira"], device)
            self.assertEqual({name: suite.read_attr(power, name) for name in original}, original)


if __name__ == "__main__":
    unittest.main()
