from pathlib import Path
import struct
import sys
import zlib


IMAGE_HEADER = struct.Struct("<8sIII")
IMAGE_MAGIC = b"CH582OTA"


def hex_record(address: int, kind: int, data: bytes = b"") -> str:
    record = struct.pack(">BHB", len(data), address, kind) + data
    return ":" + (record + bytes([-sum(record) & 0xFF])).hex().upper()


def write_factory_hex(boot: bytes, app: bytes, app_address: int) -> None:
    current_bank = -1
    with Path("obj/CH582F_OTA_FirstFlash.hex").open("w", encoding="ascii") as output:
        for address, image in ((0, boot), (app_address, app)):
            for offset in range(0, len(image), 16):
                absolute = address + offset
                bank, relative = divmod(absolute, 65536)
                if bank != current_bank:
                    output.write(hex_record(0, 4, struct.pack(">H", bank)) + "\n")
                    current_bank = bank
                output.write(hex_record(relative, 0, image[offset:offset + 16]) + "\n")
        output.write(hex_record(0, 1) + "\n")


def package(app_address: int, app_capacity: int) -> None:
    boot = Path("build/ota_boot.bin").read_bytes()
    app = Path("build/ota_app.bin").read_bytes()
    if not 0 < len(boot) <= app_address or not 4 <= len(app) <= app_capacity:
        raise ValueError("Bootloader or application does not fit its flash slot")
    crc = zlib.crc32(app)
    Path("obj/CH582F.ota").write_bytes(IMAGE_HEADER.pack(IMAGE_MAGIC, app_address, len(app), crc) + app)
    Path("obj/CH582F_OTA_FirstFlash.bin").write_bytes(boot.ljust(app_address, b"\xff") + app)
    write_factory_hex(boot, app, app_address)
    print(f"OTA application: {len(app)} bytes, CRC-32 {crc:08X}")


if __name__ == "__main__":
    package(int(sys.argv[1], 0), int(sys.argv[2], 0))
