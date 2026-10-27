"""Remote console for a Quad Motor Controller station over the AnimCom RS485 bus.

Stands in for the animation controller: unplug the station's RS485 cable from
the splitter and connect it to a USB-RS485 adapter instead (only one master
may drive the bus), then talk to the station's console exactly as over USB.

    python scripts/rs485_console.py COM12 --station 5
    python scripts/rs485_console.py COM12 --station 5 -c "cfg show" -c "status"

Interactive: type commands as usual; Ctrl+C or 'exit' to leave. With -c the
commands run in order, each one's output is printed, and the tool exits.

Protocol (src/comms/AnimComProtocol.h): CONSOLE_IN 0x06 carries typed text and
is acked by 0x86; CONSOLE_POLL 0x07 is answered by a burst of 0x87 frames of
output, the last flagged END, and MORE on it while output is still buffered. A station transmits only
in answer to a frame addressed to it, so the bus never has two talkers.

Needs pyserial (it ships with PlatformIO's Python):
    %USERPROFILE%\\.platformio\\penv\\Scripts\\python.exe scripts/rs485_console.py ...
"""
import argparse
import queue
import sys
import threading
import time

SYNC0, SYNC1 = 0x55, 0xAA
MAX_PAYLOAD = 32
MSG_CONSOLE_IN = 0x06
MSG_CONSOLE_POLL = 0x07
REPLY = 0x80
CONSOLE_MORE = 0x01   # output still buffered: poll again
CONSOLE_END = 0x02    # last frame of this reply burst

# A reply should start within a few ms; USB adapters on Windows can add up to
# ~16 ms of latency each way, so allow generously before calling it lost.
REPLY_TIMEOUT_S = 0.15
RETRIES = 3


def crc16(data):
    """CRC-16/CCITT-FALSE, as animcom_crc16()."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Bus:
    def __init__(self, port, baud, station):
        import serial  # pyserial

        self.ser = serial.Serial(port, baud, timeout=0.01)
        self.station = station
        self.seq = 0
        self.rx = bytearray()
        self.timeouts = 0

    def send(self, msg_type, payload=b"", seq=None):
        if seq is None:
            seq = self.seq
            self.seq = (self.seq + 1) & 0xFF
        body = bytes([self.station, seq, msg_type, len(payload)]) + payload
        c = crc16(body)
        self.ser.write(bytes([SYNC0, SYNC1]) + body + bytes([c >> 8, c & 0xFF]))
        return seq

    def read_reply(self, want_type, timeout=REPLY_TIMEOUT_S):
        """Next valid reply frame of want_type from our station, or None."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            frame = self._parse()
            if frame is None:
                chunk = self.ser.read(256)
                if chunk:
                    self.rx += chunk
                continue
            sid, _seq, mtype, payload = frame
            # Skip anything else on the bus, including our own frames echoed
            # back by adapters that listen while they transmit.
            if sid == self.station and mtype == want_type:
                return payload
        self.timeouts += 1
        return None

    def _parse(self):
        while True:
            i = self.rx.find(bytes([SYNC0, SYNC1]))
            if i < 0:
                del self.rx[:-1]   # keep a possible lone SYNC0
                return None
            del self.rx[:i]
            if len(self.rx) < 6:
                return None
            n = self.rx[5]
            if n > MAX_PAYLOAD:
                del self.rx[:1]
                continue
            if len(self.rx) < 8 + n:
                return None
            body = bytes(self.rx[2:6 + n])
            got = (self.rx[6 + n] << 8) | self.rx[7 + n]
            if crc16(body) != got:
                del self.rx[:1]    # resync on the next sync pair
                continue
            del self.rx[:8 + n]
            return body[0], body[1], body[2], body[4:]

    def send_text(self, text):
        """Deliver text in <=32-byte frames, each acked; retries reuse the seq."""
        data = text.encode("ascii", "replace")
        for i in range(0, len(data), MAX_PAYLOAD):
            chunk = data[i:i + MAX_PAYLOAD]
            seq = self.send(MSG_CONSOLE_IN, chunk)
            for _ in range(RETRIES):
                ack = self.read_reply(MSG_CONSOLE_IN | REPLY)
                if ack and ack[0] == seq:
                    break
                self.send(MSG_CONSOLE_IN, chunk, seq=seq)   # same seq: not re-applied
            else:
                raise ConnectionError(f"station {self.station} did not ack console input")

    def poll(self):
        """Fetch buffered output. Returns (text, station answered)."""
        out = bytearray()
        while True:
            self.send(MSG_CONSOLE_POLL)
            more = False
            got_any = False
            while True:
                payload = self.read_reply(MSG_CONSOLE_POLL | REPLY)
                if payload is None:
                    break
                got_any = True
                out += payload[1:]
                if payload[0] & CONSOLE_END:
                    more = bool(payload[0] & CONSOLE_MORE)
                    break
            if not (got_any and more):
                return out.decode("ascii", "replace"), got_any


def run_commands(bus, commands, quiet_s):
    for cmd in commands:
        bus.send_text(cmd + "\r")
        last = time.monotonic()
        while time.monotonic() - last < quiet_s:
            text, _ = bus.poll()
            if text:
                sys.stdout.write(text)
                sys.stdout.flush()
                last = time.monotonic()
            else:
                time.sleep(0.02)
    sys.stdout.write("\n")


def run_interactive(bus, poll_s):
    lines = queue.Queue()

    def reader():
        for line in sys.stdin:
            lines.put(line.rstrip("\r\n"))
        lines.put(None)

    threading.Thread(target=reader, daemon=True).start()
    print(f"station {bus.station} remote console - 'exit' or Ctrl+C to leave")
    bus.send_text("\r")                      # draws a fresh prompt
    silent = 0
    while True:
        try:
            line = lines.get_nowait()
        except queue.Empty:
            line = ""
        if line is None or line.strip().lower() == "exit":
            return
        if line:
            bus.send_text(line + "\r")
        text, answered = bus.poll()
        if text:
            sys.stdout.write(text)
            sys.stdout.flush()
        silent = 0 if answered else silent + 1
        if silent == 20:
            print(f"\n[no reply from station {bus.station} - check wiring, ID, "
                  "and that the station is off the splitter]")
        time.sleep(poll_s)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("port", help="USB-RS485 adapter, e.g. COM12")
    ap.add_argument("--station", type=int, required=True, help="station ID (1-254)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("-c", "--command", action="append", default=[],
                    help="run this command and exit (repeatable)")
    ap.add_argument("--poll", type=float, default=0.05, help="poll interval, s")
    ap.add_argument("--quiet", type=float, default=0.6,
                    help="with -c: a command is done after this long with no output, s")
    args = ap.parse_args()
    if not 1 <= args.station <= 254:
        ap.error("station must be 1-254 (0 is the master, 255 broadcast)")

    bus = Bus(args.port, args.baud, args.station)
    try:
        if args.command:
            run_commands(bus, args.command, args.quiet)
        else:
            run_interactive(bus, args.poll)
    except KeyboardInterrupt:
        pass
    except ConnectionError as e:
        sys.exit(str(e))
    finally:
        bus.ser.close()


if __name__ == "__main__":
    main()
