"""Load a new program into a station over the AnimCom RS485 bus.

    python scripts/rs485_flash.py COM13 --station 5
    python scripts/rs485_flash.py COM13 --station 5 path/to/firmware.bin
    python scripts/rs485_flash.py COM13 --station auto     find the ID first

Defaults to this project's last build (.pio/build/rpipico_rc/firmware.bin).
As with rs485_console.py, move the station's RS485 cable from the splitter
to the USB-RS485 adapter first - only one master may drive the bus.

The station must be idle: no show step running, no axis homing. Stop the
show over the remote console first, without saving, so the reboot restores
it:
    python scripts/rs485_console.py COM13 --station 5 -c "cfg set autorun off" -c "manual off"
('manual on' alone is not enough on firmware 2.1.0+4fc3149 and older: a show
running when it was given still counts as running.) From the moment it accepts the
image until it reboots, every motor coasts - park anything that needs
holding torque first.

Sequence (src/comms/AnimComProtocol.h, UPDATE_*): BEGIN with size, CRC-32
and key; DATA in 28-byte chunks, a window at a time, each window confirmed
with STATUS and resent from wherever the station got to; END, which checks
length, CRC and image type and stages the file; COMMIT, which reboots the
station so the framework's OTA loader installs it. Then the console is
polled until the new firmware answers 'ver'.

The image is sent gzipped (about 70 % of the size) unless --no-gzip; the
loader decompresses it. Before compressing, the image is checked here to be
an RP2040 image of this firmware - the station can only check the raw form.
"""
import argparse
import gzip
import os
import sys
import time
import zlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rs485_console as rc  # noqa: E402  (shared framing)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_IMAGE = os.path.join(ROOT, ".pio", "build", "rpipico_rc", "firmware.bin")
FW_NAME = b"Quad Motor Controller"

MSG_BEGIN, MSG_DATA, MSG_STATUS, MSG_END, MSG_COMMIT, MSG_ABORT = range(0x10, 0x16)
KEY = (0x21434D51).to_bytes(4, "little")     # "QMC!"
CHUNK = 28

STATUS_TEXT = {
    0: "ok",
    1: "busy - a show step is running or an axis is homing; stop it first (rs485_console.py -c \"cfg set autorun off\" -c \"manual off\")",
    2: "bad key",
    3: "bad size - image empty or larger than the station's file area",
    4: "file system error on the station",
    5: "no update in progress (timed out or aborted)",
    6: "incomplete - not every byte arrived",
    7: "CRC mismatch - image corrupted in transit",
    8: "not a Quad Motor Controller image",
    9: "nothing staged to commit",
}


def crc32_mpeg2(data):
    crc = 0xFFFFFFFF
    for b in data:
        crc ^= b << 24
        for _ in range(8):
            crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def check_image(raw):
    if len(raw) < 256 or crc32_mpeg2(raw[:252]) != int.from_bytes(raw[252:256], "little"):
        sys.exit("not an RP2040 flash image (boot2 checksum fails) - use the build's firmware.bin")
    if FW_NAME not in raw:
        sys.exit(f"image does not contain '{FW_NAME.decode()}' - not this project's firmware")


def request(bus, msg, payload=b"", timeout=0.5, tries=3):
    """Send a request and return its reply payload, or exit."""
    for _ in range(tries):
        bus.send(msg, payload)
        reply = bus.read_reply(msg | rc.REPLY, timeout)
        if reply:
            return reply
    sys.exit(f"no reply from station {bus.station} to request 0x{msg:02X}")


def expect_ok(reply, what):
    if reply[0] != 0:
        sys.exit(f"{what} refused: {STATUS_TEXT.get(reply[0], f'status {reply[0]}')}")


def send_image(bus, image, window):
    size = len(image)
    offset = 0
    stalls = 0
    resent = 0
    t0 = time.monotonic()
    while offset < size:
        end = min(size, offset + window * CHUNK)
        frames = bytearray()
        for at in range(offset, end, CHUNK):
            chunk = image[at:at + CHUNK]
            body = bytes([bus.station, bus.seq, MSG_DATA, 4 + len(chunk)]) + at.to_bytes(4, "little") + chunk
            bus.seq = (bus.seq + 1) & 0xFF
            c = rc.crc16(body)
            frames += bytes([rc.SYNC0, rc.SYNC1]) + body + bytes([c >> 8, c & 0xFF])
        bus.ser.write(frames)
        reply = request(bus, MSG_STATUS, timeout=0.5)
        if reply[0] != 0:
            expect_ok(reply, "transfer")
        got = int.from_bytes(reply[1:5], "little")
        if got < end:
            resent += end - got
        stalls = stalls + 1 if got == offset else 0
        if stalls >= 5:
            sys.exit(f"station stuck at byte {got} of {size}")
        offset = got
        rate = offset / max(time.monotonic() - t0, 1e-3)
        sys.stdout.write(f"\r  {offset * 100 // size:3d} %  {offset:7d}/{size} bytes  {rate / 1024:5.1f} KB/s")
        sys.stdout.flush()
    dt = time.monotonic() - t0
    print(f"\n  sent in {dt:.1f} s ({resent} bytes resent)")


def wait_for_new_firmware(bus, timeout_s):
    """After COMMIT: the OTA loader copies the image, then the app boots."""
    t0 = time.monotonic()
    time.sleep(1.0)
    while time.monotonic() - t0 < timeout_s:
        bus.rx.clear()
        try:
            bus.send_text("ver\r")
        except ConnectionError:
            time.sleep(0.5)
            continue
        time.sleep(0.2)
        text, _ = bus.poll()
        for line in text.splitlines():
            if FW_NAME.decode() in line:
                return line.strip(), time.monotonic() - t0
    return None, timeout_s


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("port", help="USB-RS485 adapter, e.g. COM13")
    ap.add_argument("--station", type=rc.station_arg, required=True,
                    help="station ID (1-254), or 'auto' to find it first")
    ap.add_argument("image", nargs="?", default=DEFAULT_IMAGE, help="firmware.bin (default: last build)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-gzip", action="store_true", help="send the raw image")
    ap.add_argument("--window", type=int, default=36, help="DATA frames per STATUS check (36 = ~1 KB)")
    args = ap.parse_intermixed_args()   # image may follow --station

    raw = open(args.image, "rb").read()
    check_image(raw)
    image = raw if args.no_gzip else gzip.compress(raw, 9, mtime=0)
    crc = zlib.crc32(image) & 0xFFFFFFFF
    age = time.time() - os.path.getmtime(args.image)
    print(f"{args.image}\n  {len(raw)} bytes, built {age / 60:.0f} min ago"
          + ("" if args.no_gzip else f", sending {len(image)} gzipped"))

    bus = rc.open_station(args.port, args.baud, args.station)
    try:
        print(f"station {bus.station}: begin")
        expect_ok(request(bus, MSG_BEGIN, len(image).to_bytes(4, "little")
                          + crc.to_bytes(4, "little") + KEY, timeout=5.0), "begin")
        try:
            send_image(bus, image, args.window)
            print("  verifying and staging")
            expect_ok(request(bus, MSG_END, timeout=8.0), "end")
        except SystemExit:
            bus.send(MSG_ABORT)         # release the station's motors
            raise
        print("  rebooting into the new program")
        expect_ok(request(bus, MSG_COMMIT, KEY), "commit")
        ver, dt = wait_for_new_firmware(bus, 60)
        if ver is None:
            sys.exit("station did not answer after the reboot - check it over USB")
        print(f"  up after {dt:.1f} s: {ver}")
    except KeyboardInterrupt:
        bus.send(MSG_ABORT)
        sys.exit("\naborted - station released")
    finally:
        bus.ser.close()


if __name__ == "__main__":
    main()
