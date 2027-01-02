"""On-board verification of the game host protocol exposed by the AI Reface firmware.

Usage: python tools/test_game_ble.py address [--require-imu | --debug-fps | --game-fps]
Requires Windows paired with the board (encrypted link is required by game GATT attributes).
Follows the reference client rule: send `exit` and let in-flight notifications drain before
switching modes, then measure a clean window.
"""
import argparse
import asyncio
import re
import struct
from time import perf_counter

from bleak import BleakClient

NAME_UUID = "00002a00-0000-1000-8000-00805f9b34fb"
GAME_SERVICE = "7d1a0001-8f2b-4d31-9a62-4f1d96324000"
INPUT_DATA = "7d1a0002-8f2b-4d31-9a62-4f1d96324000"
CONTROL = "7d1a0003-8f2b-4d31-9a62-4f1d96324000"
STATUS = "7d1a0004-8f2b-4d31-9a62-4f1d96324000"
BATTERY_LEVEL = "00002a19-0000-1000-8000-00805f9b34fb"
DEBUG_STATUS = "6d93019c-0ada-477e-b41b-cd63efdd0002"

GAME_DEBUG_RE = re.compile(
    rb"\(([+-]\d+\.\d{2}),([+-]\d+\.\d{2}),-?\d+,-?\d+,(?:\d+\.\d{2}|-1\.00),[+-]\d+\.\d{3}\)"
)
PRESSURE_FIELD_RE = re.compile(rb"\d+")
ANGLE_FIELD_RE = re.compile(rb"-?\d+")


def parse_game_frame(frame, mask):
    """Parse an ASCII game frame: (field,field,...) in bit order, or None when malformed.

    Pressure fields are plain integers (mN); angles are whole degrees, negative values
    keep a leading '-', positive values carry no sign.
    """
    if not (frame.startswith(b"(") and frame.endswith(b")")):
        return None
    fields = frame[1:-1].split(b",")
    bits = [bit for bit in range(4) if mask & (1 << bit)]
    if len(fields) != len(bits):
        return None
    values = []
    for bit, field in zip(bits, fields):
        pattern = PRESSURE_FIELD_RE if bit < 2 else ANGLE_FIELD_RE
        if not pattern.fullmatch(field):
            return None
        values.append(int(field))
    return values


def parse_status(frame):
    assert len(frame) == 11, f"Status must be 11 bytes, got {len(frame)}"
    return {
        "streaming": frame[0],
        "data_notify": frame[1],
        "period_ms": struct.unpack_from("<H", frame, 2)[0],
        "last_error": struct.unpack_from("<h", frame, 4)[0],
        "led_mode": frame[6],
        "uptime_ms": struct.unpack_from("<I", frame, 7)[0],
    }


def is_valid_debug_frame(frame):
    match = GAME_DEBUG_RE.fullmatch(frame)
    if match is None:
        return False
    pitch, roll = float(match[1]), float(match[2])
    return (abs(pitch) <= 90 and abs(roll) <= 180) or (pitch, roll) == (91, 181)


async def measure_fps(client, command):
    """Count whole notifications at the receiver, excluding IMU and link warmup."""
    is_game = command == b"game"
    expected_period = 10 if is_game else 12
    frames = []
    statuses = []
    await client.start_notify(INPUT_DATA, lambda _, data: frames.append((perf_counter(), bytes(data))))
    passed = True
    try:
        await client.write_gatt_char(CONTROL, command, response=True)
        await asyncio.sleep(2)
        for with_status in (False, True):
            if with_status:
                await client.start_notify(STATUS, lambda _, data: statuses.append(bytes(data)))
                await asyncio.sleep(0.5)
            frames.clear()
            statuses.clear()
            start = perf_counter()
            await asyncio.sleep(10)
            elapsed = perf_counter() - start
            packets = list(frames)
            n_status = len(statuses)
            if is_game:
                good = sum(parse_game_frame(data, 1) is not None for _, data in packets)
            else:
                good = sum(is_valid_debug_frame(data) for _, data in packets)
            gaps = [b[0] - a[0] for a, b in zip(packets, packets[1:])]
            fps = good / elapsed
            st = parse_status(await client.read_gatt_char(STATUS, use_cached=False))
            print(f"{command.decode()} Status notify={with_status}: {good}/{len(packets)} valid in {elapsed:.3f}s, "
                  f"{fps:.1f} fps, max gap {1000*max(gaps, default=0):.1f} ms, "
                  f"Status {n_status/elapsed:.1f}/s, error={st['last_error']}")
            if packets:
                print(f"  sample={packets[-1][1]!r}")
            passed &= (fps >= 80 and good == len(packets) and st["last_error"] == 0
                       and st["streaming"] and st["data_notify"] and st["period_ms"] == expected_period
                       and (not with_status or 0 < n_status <= elapsed * 5 + 2))
    finally:
        if client.is_connected:
            await client.write_gatt_char(CONTROL, b"exit", response=True)
    if not passed:
        raise AssertionError("Expected >=80 valid frames/s, correct period and throttled Status in both windows")


async def run(address, require_imu=False, fps_command=None):
    input_frames = []
    status_frames = []
    battery_frames = []
    checks = 0

    def ok(condition, label):
        nonlocal checks
        if not condition:
            raise AssertionError(label)
        checks += 1
        print(f"  [PASS] {label}")

    async with BleakClient(address, timeout=20.0, winrt={"use_cached_services": False}) as client:
        print(f"Connected to {address}, MTU={client.mtu_size}")
        try:
            await client.pair()
        except Exception as exc:
            print(f"  pair note: {exc}")
        await asyncio.sleep(0.4)

        if fps_command:
            return await measure_fps(client, fps_command)

        services = {str(s.uuid) for s in client.services}
        ok(GAME_SERVICE in services, "Game service 7d1a0001 discovered")
        ok("0000180f-0000-1000-8000-00805f9b34fb" in services, "Battery service 180F discovered")
        ok("6d93019c-0ada-477e-b41b-cd63efdd0001" in services, "Existing debug service preserved")
        ok("6d93019c-0ada-477e-b41b-cd63efdc0001" in services, "Existing OTA service preserved")

        name = (await client.read_gatt_char(NAME_UUID)).decode("utf-8")
        ok(name == "AI Reface", f"GATT device name is '{name}'")

        debug_text = (await client.read_gatt_char(DEBUG_STATUS)).decode("ascii")
        print("  Debug status snippet:", " / ".join(debug_text.strip().splitlines()))

        await client.start_notify(INPUT_DATA, lambda _, data: input_frames.append(bytes(data)))
        await client.start_notify(STATUS, lambda _, data: status_frames.append(bytes(data)))
        await client.start_notify(BATTERY_LEVEL, lambda _, data: battery_frames.append(bytes(data)))

        st = parse_status(await client.read_gatt_char(STATUS))
        ok(st["streaming"] == 0 and st["led_mode"] == 1, f"Initial idle status: {st}")

        async def measure(cmd, seconds=0.5):
            await client.write_gatt_char(CONTROL, b"exit", response=True)
            await asyncio.sleep(0.35)  # Drain queued notifications from previous mode.
            input_frames.clear()
            status_frames.clear()
            if cmd is not None:
                await client.write_gatt_char(CONTROL, cmd, response=True)
            await asyncio.sleep(seconds)
            return list(input_frames), list(status_frames)

        async def expect_invalid(cmd, label):
            try:
                await client.write_gatt_char(CONTROL, cmd, response=True)
            except Exception as exc:
                text = str(exc)
                ok("19" in text or "Value Not Allowed" in text or "0x13" in text.lower(),
                   f"{label} rejected with ATT 0x13 ({text})")
                return
            raise AssertionError(f"{label} unexpectedly succeeded")

        for cmd, label in [(b"game0", "game0"), (b"game16", "game16"),
                           (b"hello", "hello"), (b"game1\n", "game1 with newline")]:
            await expect_invalid(cmd, label)

        frames, st_frames = await measure(b"game3", 0.6)
        ok(len(frames) >= 5 and all(parse_game_frame(f, 3) is not None for f in frames),
           f"game3 sends ASCII P1,P2 frames ({len(frames)} frames, sample={frames[:1]})")
        st = parse_status(await client.read_gatt_char(STATUS))
        ok(st["streaming"] == 1 and st["period_ms"] == 10 and st["data_notify"] == 1,
           f"game3 Status frame streaming=1 period=10 ({st})")
        ok(len(st_frames) > 0 and all(len(f) == 11 for f in st_frames),
           f"Status notifications 11 bytes ({len(st_frames)} frames)")

        frames, _ = await measure(b"game", 0.4)
        ok(len(frames) >= 5 and all(parse_game_frame(f, 1) is not None for f in frames),
           f"Bare game sends ASCII P1 frames ({len(frames)} frames, sample={frames[:1]})")

        frames, _ = await measure(b"game5", 0.8)
        game5 = [parse_game_frame(frame, 5) for frame in frames]
        ok(len(game5) >= 5 and all(frame is not None and (abs(frame[1]) <= 90 or frame[1] == 91)
                                   for frame in game5),
           f"game5 sends pressure with live or unavailable pitch ({len(frames)} frames)")
        if require_imu:
            ok(sum(abs(frame[1]) <= 90 for frame in game5) >= 5, "game5 has live pitch")

        frames, _ = await measure(b"game15", 1.5)
        game15 = [parse_game_frame(frame, 15) for frame in frames]
        ok(len(game15) >= 5 and all(frame is not None and
                                   ((abs(frame[2]) <= 90 and abs(frame[3]) <= 180) or frame[2:] == [91, 181])
                                   for frame in game15),
           f"game15 sends both pressures with live or unavailable angles ({len(frames)} frames)")
        if require_imu:
            ok(sum(abs(frame[2]) <= 90 and abs(frame[3]) <= 180 for frame in game15) >= 5,
               "game15 has live pitch and roll")

        if require_imu:
            frames, _ = await measure(b"game12", 2.0)
            st = parse_status(await client.read_gatt_char(STATUS))
            ok(st["last_error"] == 0 and len(frames) >= 5 and
               all(parse_game_frame(f, 12) is not None for f in frames),
               f"game12 Pitch/Roll ({len(frames)} frames, status={st})")
            angles = [parse_game_frame(frame, 12) for frame in frames]
            ok(all(abs(p) <= 90 and abs(r) <= 180 for p, r in angles),
               f"Pitch/Roll in range, first={angles[0]} last={angles[-1]} (deg)")

        frames, _ = await measure(b"debug", 1.2)
        ok(len(frames) > 0 and all(is_valid_debug_frame(f) for f in frames),
           f"debug sends complete ASCII 6-tuples ({len(frames)} frames, sample={frames[:2]})")
        st = parse_status(await client.read_gatt_char(STATUS))
        ok(st["period_ms"] == 12, f"debug Status period=12 ({st})")
        if require_imu:
            ok(st["last_error"] == 0, f"debug IMU available ({st})")

        await measure(None, 0.5)
        frames, _ = await measure(None, 0.4)
        st = parse_status(await client.read_gatt_char(STATUS))
        ok(len(frames) == 0 and st["streaming"] == 0, f"exit stops Input Data cleanly ({st})")

        await client.write_gatt_char(CONTROL, b"std", response=True)
        ok(True, "std command accepted with write response")
        await asyncio.sleep(3.5 if require_imu else 1.5)
        if require_imu:
            st = parse_status(await client.read_gatt_char(STATUS, use_cached=False))
            ok(st["last_error"] == 0, f"std completed with last_error={st['last_error']}")
        await client.write_gatt_char(CONTROL, b"exit", response=True)

        await asyncio.sleep(1.2)
        ok(len(battery_frames) >= 1 and all(0 <= b[0] <= 100 for b in battery_frames),
           f"Battery 0x2A19 notifications received ({[b[0] for b in battery_frames]})")
        batt_read = await client.read_gatt_char(BATTERY_LEVEL)
        ok(len(batt_read) == 1 and 0 <= batt_read[0] <= 100, f"Battery 0x2A19 read={batt_read[0]}%")

        await client.stop_notify(INPUT_DATA)
        await client.stop_notify(STATUS)
        await client.stop_notify(BATTERY_LEVEL)
        print(f"\nALL {checks} BLE game protocol checks PASSED.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Check the game service on a paired board")
    parser.add_argument("address", help="Bluetooth address of the paired AI Reface to test")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--game-fps", dest="fps_command", action="store_const", const=b"game",
                      help="Measure ASCII P1 notifications with and without Status. No calibration.")
    mode.add_argument("--debug-fps", dest="fps_command", action="store_const", const=b"debug",
                      help="Measure debug notifications with and without Status. No calibration.")
    mode.add_argument("--require-imu", action="store_true",
                        help="Require angle data and successful std calibration. Keep the board still.")
    args = parser.parse_args()
    asyncio.run(run(args.address, args.require_imu, args.fps_command))
