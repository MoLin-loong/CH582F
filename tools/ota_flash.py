import argparse
import asyncio
from contextlib import AsyncExitStack, asynccontextmanager, contextmanager
from dataclasses import dataclass
from pathlib import Path
import re
import struct
import sys
from time import monotonic
import zlib

from package_ota import IMAGE_HEADER, IMAGE_MAGIC


DEVICE_NAME = "AI Reface"
OTA_SERVICE = "6d93019c-0ada-477e-b41b-cd63efdc0001"
CONTROL = "6d93019c-0ada-477e-b41b-cd63efdc0002"
DATA = "6d93019c-0ada-477e-b41b-cd63efdc0003"
STATUS = "6d93019c-0ada-477e-b41b-cd63efdc0004"
DEBUG_SERVICE = "6d93019c-0ada-477e-b41b-cd63efdd0001"
DEBUG_STATUS = "6d93019c-0ada-477e-b41b-cd63efdd0002"
PROTOCOL = 1
RECEIVING, WRITING, READY, REBOOTING, FAILED = 1, 2, 4, 6, 7
TARGET_BYTES_PER_SECOND = 10 * 1024


@dataclass(frozen=True)
class Status:
    protocol: int
    phase: int
    error: int
    window_units: int
    received: int
    persisted: int
    installed_length: int
    installed_crc: int

    @property
    def window(self):
        return self.window_units * 256


def load_image(path):
    raw = path.read_bytes()
    if len(raw) < IMAGE_HEADER.size:
        raise ValueError("Invalid CH582F OTA package")
    magic, address, length, crc = IMAGE_HEADER.unpack_from(raw)
    image = raw[IMAGE_HEADER.size:]
    if magic != IMAGE_MAGIC or address != 0x4000 or not 4 <= length <= 0x34000:
        raise ValueError("This package is not for the CH582F OTA application slot")
    if len(image) != length or zlib.crc32(image) != crc:
        raise ValueError("OTA package length or CRC does not match")
    return image, crc


def normalize_address(address):
    return re.sub(r"[:-]", "", address).casefold()


async def paired_addresses():
    from winrt.system import unbox_boolean, unbox_string
    from winrt.windows.devices.bluetooth import BluetoothLEDevice
    from winrt.windows.devices.enumeration import DeviceInformation

    address_property = "System.Devices.Aep.DeviceAddress"
    paired_property = "System.Devices.Aep.IsPaired"
    selector = BluetoothLEDevice.get_device_selector_from_pairing_state(True)
    devices = await DeviceInformation.find_all_async_aqs_filter_and_additional_properties(
        selector, [address_property, paired_property]
    )
    addresses = set()
    for device in devices:
        try:
            paired = unbox_boolean(device.properties[paired_property])
        except (KeyError, OSError, TypeError):
            paired = device.pairing.is_paired
        if not paired:
            continue
        try:
            address = unbox_string(device.properties[address_property])
        except (KeyError, OSError, TypeError):
            address = ""
        if not re.fullmatch(r"(?:[0-9a-f]{2}[:-]){5}[0-9a-f]{2}|[0-9a-f]{12}", address, re.I):
            match = re.search(r"((?:[0-9a-f]{2}:){5}[0-9a-f]{2})$", device.id, re.I)
            address = match[1] if match else ""
        if address:
            addresses.add(normalize_address(address))
    return addresses


async def discover_candidates(scanner, include_unpaired=False):
    print(f"Scanning for paired {DEVICE_NAME} devices...", flush=True)
    paired, advertising = await asyncio.gather(
        paired_addresses(), scanner.discover(timeout=6, return_adv=True)
    )
    visible = {device.address: (device, advert) for device, advert in advertising.values()
               if (advert.local_name or device.name) == DEVICE_NAME}
    candidates = sorted(
        (device for device, _ in visible.values()
         if include_unpaired or normalize_address(device.address) in paired),
        key=lambda device: device.address,
    )
    if not candidates:
        if visible:
            raise RuntimeError(f"Windows saw {len(visible)} {DEVICE_NAME} device(s), but none matched its paired list.")
        raise RuntimeError(f"Windows did not receive a {DEVICE_NAME} advertisement during the scan.")
    for index, device in enumerate(candidates, 1):
        _, advert = visible[device.address]
        version = advert.service_data.get(DEBUG_SERVICE, b"")
        suffix = f"  firmware {'.'.join(map(str, version))}" if len(version) == 3 else ""
        if normalize_address(device.address) not in paired:
            suffix += "  (未配对，将自动配对)"
        print(f"  {index}. {DEVICE_NAME}  {device.address}{suffix}")
    return candidates


async def choose_device(scanner, auto_first=False):
    candidates = await discover_candidates(scanner)
    if auto_first:
        device = candidates[0]
        print(f"自动选择第 1 台：{device.address}", flush=True)
        return device
    while True:
        selected = input(f"Choose a device [1-{len(candidates)}], or Enter to cancel: ").strip()
        if not selected:
            return None
        if selected.isdecimal() and 1 <= int(selected) <= len(candidates):
            return candidates[int(selected) - 1]


def send_usb_wake(address=None):
    """Best-effort wake via the USB debug CDC port ('a' requests advertising)."""
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        return False
    mac_hex = normalize_address(address) if address else ""
    matches = []
    for port in list_ports.comports():
        if port.vid == 0x1A86 and port.pid == 0x8040:
            if mac_hex and normalize_address(port.serial_number or "") != mac_hex:
                continue
            matches.append(port.device)
    for name in matches:
        try:
            with serial.Serial(name, 115200, timeout=0.2, write_timeout=0.2) as port:
                port.write(b"a")
                port.flush()
            return True
        except Exception:
            continue
    return False


async def choose_device_retrying(scanner, auto_first, budget_s=75.0):
    """Keep scanning while the board wakes (USB ping if attached, otherwise shake)."""
    deadline = monotonic() + budget_s
    last_hint = 0.0
    while True:
        try:
            candidates = await discover_candidates(scanner, include_unpaired=True)
        except RuntimeError as error:
            now = monotonic()
            if now >= deadline:
                raise RuntimeError(
                    f"等待板子广播超时。{error}（请确认板子已开机、磁铁已移开、手机未连接，然后重新运行）"
                ) from error
            if now - last_hint >= 12.0:
                usb_sent = send_usb_wake()
                suffix = "（已通过 USB 尝试唤醒）" if usb_sent else "（请轻晃板子唤醒广播，脚本会继续等待）"
                print(f"暂未搜到正在广播的 {DEVICE_NAME}，继续等待……{suffix}", flush=True)
                last_hint = now
            else:
                await asyncio.sleep(1.0)
            continue
        if auto_first:
            device = candidates[0]
            print(f"自动选择第 1 台：{device.address}", flush=True)
            return device
        while True:
            selected = input(f"Choose a device [1-{len(candidates)}], or Enter to cancel: ").strip()
            if not selected:
                return None
            if selected.isdecimal() and 1 <= int(selected) <= len(candidates):
                return candidates[int(selected) - 1]


async def repair_windows_bond(address):
    """Drop a mismatched Windows bond for this MAC only and pair afresh."""
    from bleak import BleakClient, BleakScanner
    from winrt.windows.devices.bluetooth import BluetoothLEDevice
    from winrt.windows.devices.enumeration import DeviceInformation

    target = normalize_address(address)
    selector = BluetoothLEDevice.get_device_selector_from_pairing_state(True)
    devices = await DeviceInformation.find_all_async_aqs_filter_and_additional_properties(
        selector, ["System.Devices.Aep.DeviceAddress"]
    )
    for device in devices:
        match = re.search(r"((?:[0-9a-f]{2}:){5}[0-9a-f]{2})$", device.id, re.I)
        dev_address = normalize_address(match[1]) if match else ""
        if dev_address == target:
            result = await device.pairing.unpair_async()
            print(f"已解除 Windows 旧配对绑定（{address}，结果码 {int(result.status)}）。", flush=True)
    await asyncio.sleep(1.5)
    # Same connection sequence verified repeatedly on Windows: full GATT discovery
    # with cache disabled on a freshly scanned device object (avoids post-unpair address cache misses).
    for attempt in range(2):
        send_usb_wake(address)
        scanned = await BleakScanner.find_device_by_address(address, timeout=12)
        if scanned is None:
            print(f"预配对等待广播超时（第 {attempt + 1} 次），将在正式连接时重试。", flush=True)
            continue
        client = BleakClient(scanned, timeout=25.0, winrt={"use_cached_services": False})
        try:
            await client.connect()
            await client.pair()
            debug = bytes(await client.read_gatt_char(DEBUG_STATUS, use_cached=False))
            if not debug.startswith(b"wake="):
                raise ConnectionError("配对后加密状态格式异常")
            print("已重新建立 Windows 配对并验证加密连接。", flush=True)
            break
        except Exception as error:
            print(f"预配对未完成（{type(error).__name__}），将在正式连接时自动配对。", flush=True)
        finally:
            try:
                await client.disconnect()
            except Exception:
                pass
    await asyncio.sleep(0.8)


async def read_status(client):
    raw = await client.read_gatt_char(STATUS, use_cached=False)
    if len(raw) != 20:
        raise ConnectionError(f"OTA status length {len(raw)} (expected 20)")
    status = Status(*struct.unpack("<BBBBIIII", raw))
    if status.protocol != PROTOCOL or status.window != 4096:
        raise RuntimeError("Unsupported OTA service protocol")
    if status.phase == FAILED:
        code = {1: "Flash write failed", 2: "Staged image CRC mismatch", 3: "OTA watchdog timed out"}
        raise RuntimeError(code.get(status.error, f"Device rejected OTA ({status.error})"))
    return status


class AdvertisementTimeout(ConnectionError):
    """A silent or sleeping board is not evidence of an invalid Windows bond."""


@asynccontextmanager
async def open_board(scanner, client_type, address, *, probe=False, verifying=False):
    """Retry discovery and live reads only. Never replay an OTA command."""
    from bleak.exc import BleakError

    services = [OTA_SERVICE, DEBUG_SERVICE] if probe else [OTA_SERVICE]
    # Windows may retain an old GATT table. Only trust it after a live read.
    attempts = (("优先使用服务缓存", services, True),
                ("刷新指定服务", services, False),
                ("刷新全部服务", None, False))
    for number, (label, requested, cached) in enumerate(attempts, 1):
        async with AsyncExitStack() as stack:
            stage = "等待广播"
            try:
                print(f"[{number}/{len(attempts)}] {address} 等待广播，请保持板子唤醒。", flush=True)
                # The board can go idle while the user is choosing a device.
                try:
                    device = await scanner.find_device_by_address(
                        address, timeout=20 if verifying and number == 1 else 8)
                except TimeoutError:
                    device = None
                if device is None:
                    raise AdvertisementTimeout("未收到目标广播，请断开手机连接、移开磁铁并轻晃板子")
                stage = "连接或发现 GATT 服务"
                print(f"已收到广播，正在{stage}（{label}）...", flush=True)
                async with asyncio.timeout(22):
                    client = await stack.enter_async_context(client_type(
                        device, timeout=20, services=requested, winrt={"use_cached_services": cached}))
                stage = "检查 GATT 特征"
                get_char = client.services.get_characteristic
                required = (DEBUG_STATUS,) if probe else (STATUS, CONTROL, DATA)
                for uuid in required:
                    if get_char(uuid) is None:
                        raise ConnectionError(f"找不到特征 {uuid}")
                status = None
                async with asyncio.timeout(8):
                    if probe:
                        stage = "读取加密调试状态"
                        debug = bytes(await client.read_gatt_char(DEBUG_STATUS, use_cached=False))
                        if not debug.startswith(b"wake=") or not debug.endswith(b"\n"):
                            raise ConnectionError("调试状态格式错误")
                        print(debug.decode("ascii").rstrip())
                    if get_char(STATUS) is not None:
                        stage = "实读 OTA 状态"
                        status = await read_status(client)
                        print(f"OTA 状态读取成功，协议 {status.protocol}，MTU {client.mtu_size}。", flush=True)
            except (BleakError, OSError) as error:
                reason = "超时" if isinstance(error, TimeoutError) else str(error) or type(error).__name__
                print(f"{stage}失败：{reason}", flush=True)
                if number == len(attempts):
                    if isinstance(error, AdvertisementTimeout):
                        raise AdvertisementTimeout(f"{address} {stage}失败。{reason}") from error
                    hint = "请检查手机是否已断开、灯是否闪烁。若持续闪烁仍无法连接，请核对 Windows 配对。"
                    raise ConnectionError(f"{address} {stage}失败。{hint}") from error
                continue
            # Exceptions from the caller (including BEGIN/ACTIVATE) must propagate.
            yield client, status
            return


async def wait_phase(client, phase, timeout=8):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        status = await read_status(client)
        if status.phase == phase:
            return status
        await asyncio.sleep(0.025)
    raise TimeoutError(f"OTA status did not reach phase {phase}")


async def windows_throughput_device(address):
    from winrt.windows.devices.bluetooth import BluetoothLEDevice

    try:
        return await BluetoothLEDevice.from_bluetooth_address_async(int(normalize_address(address), 16))
    except (OSError, AttributeError):
        return None


@contextmanager
def throughput_mode(device):
    from winrt.windows.devices.bluetooth import BluetoothLEPreferredConnectionParameters

    request = None
    try:
        if device is not None:
            try:
                request = device.request_preferred_connection_parameters(
                    BluetoothLEPreferredConnectionParameters.throughput_optimized
                )
            except (OSError, AttributeError):
                pass
        yield
    finally:
        if request is not None:
            request.close()
        if device is not None:
            device.close()


async def send_window(client, characteristic, image, start, end, payload_size):
    received = start
    async with asyncio.timeout(10):
        while True:
            for offset in range(received, end, payload_size):
                packet = struct.pack("<I", offset) + image[offset:min(offset + payload_size, end)]
                await client.write_gatt_char(characteristic, packet, response=False)
            status = await read_status(client)
            if status.persisted == end:
                return
            if not start <= status.received <= end or status.phase not in (RECEIVING, WRITING):
                raise RuntimeError("Device reported an invalid OTA window position")
            if status.received == received:
                await asyncio.sleep(0.015)
            received = status.received


async def upload(client, image, crc, initial):
    characteristic = client.services.get_characteristic(DATA)
    if characteristic is None or "write-without-response" not in characteristic.properties:
        raise RuntimeError("This board needs the wired OTA bootstrap image first")
    await client.write_gatt_char(CONTROL, struct.pack("<BBII", 1, PROTOCOL, len(image), crc), response=True)
    await wait_phase(client, RECEIVING)
    deadline = monotonic() + 2
    while characteristic.max_write_without_response_size == 20 and monotonic() < deadline:
        await asyncio.sleep(0.05)
    payload_size = min(characteristic.max_write_without_response_size - 4, 240)
    if payload_size <= 0:
        raise RuntimeError("Negotiated BLE payload is too small")
    print(f"Firmware payload per write: {payload_size} bytes, window: {initial.window} bytes")

    transfer_start = monotonic()
    for start in range(0, len(image), initial.window):
        end = min(start + initial.window, len(image))
        await send_window(client, characteristic, image, start, end, payload_size)
        print(f"\rPersisted {end:>6}/{len(image)} bytes", end="", flush=True)
    transfer_time = monotonic() - transfer_start
    rate = len(image) / transfer_time
    print(f"\nTransfer: {transfer_time:.2f} s, {rate / 1024:.2f} KiB/s", flush=True)
    if rate < TARGET_BYTES_PER_SECOND:
        print("Transfer was below the 10 KiB/s target on this connection.")

    verify_start = monotonic()
    await client.write_gatt_char(CONTROL, b"\x02", response=True)
    await wait_phase(client, READY)
    print(f"Staged CRC verified in {monotonic() - verify_start:.2f} s")
    await client.write_gatt_char(CONTROL, b"\x03", response=True)
    await wait_phase(client, REBOOTING)


async def verify_install(scanner, client_type, address, image, crc):
    print("已提交安装，正在等待重启并核对固件 CRC。", flush=True)
    try:
        async with open_board(scanner, client_type, address, verifying=True) as (_, status):
            if (status.installed_length, status.installed_crc) != (len(image), crc):
                raise RuntimeError("The running board did not report the expected installed image")
    except ConnectionError as error:
        raise RuntimeError(f"已提交安装，未能确认重启结果。{error}") from error


async def run(image=None, crc=None, auto_first=False):
    from bleak import BleakClient, BleakScanner

    send_usb_wake()
    device = await choose_device_retrying(BleakScanner, auto_first)
    if device is None:
        return
    started = monotonic()
    for round_index in range(3):
        upload_started = False
        try:
            async with open_board(BleakScanner, BleakClient, device.address, probe=image is None) as (client, status):
                if image is None:
                    return
                try:
                    await client.pair()
                except Exception:
                    # Already bonded or pairing on demand via encrypted writes.
                    pass
                upload_started = True
                with throughput_mode(await windows_throughput_device(device.address)):
                    await upload(client, image, crc, status)
            break
        except ConnectionError as error:
            # Never replay once BEGIN/WRITE/ACTIVATE has been attempted.
            if upload_started or round_index == 2:
                raise
            if isinstance(error, AdvertisementTimeout):
                print("板子广播暂不可达（可能进入待机），正在唤醒并重新尝试连接（尚未写入固件）...", flush=True)
                send_usb_wake(device.address)
                await asyncio.sleep(2.0)
            else:
                print("连接/GATT 阶段失败（尚未写入固件），正在自动修复 Windows 旧配对密钥后重试...", flush=True)
                try:
                    await repair_windows_bond(device.address)
                except Exception as repair_error:
                    print(f"自动修复配对未完成（{repair_error}），仍尝试再次连接...", flush=True)
    await verify_install(BleakScanner, BleakClient, device.address, image, crc)
    print(f"Installed CRC-32 {crc:08X} confirmed. Total upgrade time: {monotonic() - started:.2f} s.")


def main():
    parser = argparse.ArgumentParser(description="Upgrade a selected Windows-paired AI Reface")
    parser.add_argument("image", type=Path, nargs="?", default=Path("obj/CH582F.ota"))
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--check-only", action="store_true", help="Validate the package without using Bluetooth")
    modes.add_argument("--scan-only", action="store_true", help="List eligible paired boards without connecting")
    modes.add_argument("--probe", action="store_true", help="Verify GATT connection and reads without starting OTA")
    parser.add_argument("--first", action="store_true",
                        help="Upgrade the first scanned board without prompting")
    args = parser.parse_args()
    try:
        if args.scan_only:
            from bleak import BleakScanner

            asyncio.run(discover_candidates(BleakScanner))
            return
        if args.probe:
            asyncio.run(run(auto_first=args.first))
            return
        image, crc = load_image(args.image)
        print(f"Image: {len(image)} bytes, CRC-32 {crc:08X}")
        if not args.check_only:
            asyncio.run(run(image, crc, auto_first=args.first))
    except ImportError as error:
        sys.exit(f"Install the Windows BLE dependency with python -m pip install bleak: {error}")
    except Exception as error:
        sys.exit(f"OTA failed: {str(error) or type(error).__name__}")


if __name__ == "__main__":
    main()
