"""Offline tests for the Windows OTA connection and retry boundary."""
import struct
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, MagicMock, patch

import ota_flash as ota


class OtaConnectionTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.address = "00:00:00:00:00:01"
        self.scanner = MagicMock()
        self.scanner.find_device_by_address = AsyncMock(return_value=self.address)
        self.client_type = MagicMock()
        self.client = self.client_type.return_value.__aenter__.return_value
        self.client.services = MagicMock()
        self.client.mtu_size = 247
        self.status = struct.pack("<BBBBIIII", 1, 0, 0, 16, 0, 0, 4, 123)
        self.client.read_gatt_char = AsyncMock(return_value=self.status)

    def connect(self, **kwargs):
        return ota.open_board(self.scanner, self.client_type, self.address, **kwargs)

    async def test_timeout_reconnects_only_to_selected_address(self):
        self.client_type.return_value.__aenter__.side_effect = [TimeoutError(), self.client]
        async with self.connect() as (_, status):
            self.assertEqual(status.installed_crc, 123)
        calls = self.client_type.call_args_list
        self.assertEqual([c.kwargs["winrt"]["use_cached_services"] for c in calls], [True, False])
        self.assertTrue(all(c.kwargs["services"] == [ota.OTA_SERVICE] for c in calls))
        self.assertEqual([c.args[0] for c in self.scanner.find_device_by_address.await_args_list],
                         [self.address, self.address])
        self.client.read_gatt_char.assert_awaited_once_with(ota.STATUS, use_cached=False)

    async def test_stale_services_and_failed_read_fall_back_to_full_discovery(self):
        self.client.services.get_characteristic.side_effect = [None] + [object()] * 8
        self.client.read_gatt_char.side_effect = [TimeoutError(), self.status]
        async with self.connect() as (_, status):
            self.assertEqual(status.window, 4096)
        self.assertIsNone(self.client_type.call_args.kwargs["services"])
        self.assertEqual(self.client_type.return_value.__aexit__.await_count, 3)

    async def test_sleeping_board_never_starts_upload(self):
        self.scanner.find_device_by_address.return_value = None
        with self.assertRaisesRegex(ota.AdvertisementTimeout, "等待广播"):
            async with self.connect():
                self.fail("No board is advertising")
        self.client_type.assert_not_called()

    async def test_silent_board_never_triggers_unpair(self):
        with (patch.object(ota, "send_usb_wake"),
              patch.object(ota, "choose_device_retrying", return_value=MagicMock(address=self.address)),
              patch("bleak.BleakScanner.find_device_by_address", side_effect=TimeoutError()),
              patch.object(ota.asyncio, "sleep", new_callable=AsyncMock),
              patch.object(ota, "repair_windows_bond") as repair,
              patch.object(ota, "upload") as upload):
            with self.assertRaises(ota.AdvertisementTimeout):
                await ota.run(b"test", 123)
            repair.assert_not_called()
            upload.assert_not_called()

    def test_targeted_wake_skips_unrelated_usb_ports(self):
        serial = MagicMock()
        other = SimpleNamespace(vid=0x1A86, pid=0x8040, serial_number="000000000002", device="COM2")
        serial.tools.list_ports.comports.return_value = [other]
        with patch.dict(sys.modules, {"serial": serial, "serial.tools": serial.tools}):
            self.assertFalse(ota.send_usb_wake(self.address))
            serial.Serial.assert_not_called()

    async def test_transfer_timeout_is_never_replayed(self):
        with self.assertRaisesRegex(TimeoutError, "write"):
            async with self.connect():
                raise TimeoutError("write")
        self.client_type.assert_called_once()
        self.client_type.return_value.__aexit__.assert_awaited_once()

    async def test_probe_without_ota_is_read_only(self):
        self.client.services.get_characteristic.side_effect = lambda uuid: uuid if uuid == ota.DEBUG_STATUS else None
        self.client.read_gatt_char.return_value = b"wake=motion\n"
        async with self.connect(probe=True) as (_, status):
            self.assertIsNone(status)
        self.client.write_gatt_char.assert_not_called()

    async def test_reboot_read_retries_but_bad_crc_is_rejected(self):
        self.client.read_gatt_char.side_effect = [ConnectionError(), self.status]
        with self.assertRaisesRegex(RuntimeError, "expected installed image"):
            await ota.verify_install(self.scanner, self.client_type, self.address, b"abcd", 456)
        self.assertEqual(self.client_type.call_count, 2)
        self.client.write_gatt_char.assert_not_called()


if __name__ == "__main__":
    unittest.main()
