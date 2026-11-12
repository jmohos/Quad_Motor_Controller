"""Remote console for a Quad Motor Controller station over the AnimCom RS485 bus.

Stands in for the animation controller: unplug the station's RS485 cable from
the splitter and connect it to a USB-RS485 adapter instead (only one master
may drive the bus), then talk to the station's console exactly as over USB.

    python scripts/rs485_console.py COM12 --station 5
    python scripts/rs485_console.py COM12 --station 5 -c "cfg show" -c "status"
    python scripts/rs485_console.py COM12 --find              which ID is this?
    python scripts/rs485_console.py COM12 --station auto      find it, then connect

Interactive: type commands as usual; Ctrl+C or 'exit' to leave. With -c the
commands run in order, each one's output is printed, and the tool exits.

Protocol (src/comms/AnimComProtocol.h): CONSOLE_IN 0x06 carries typed text and
is acked by 0x86; CONSOLE_POLL 0x07 is answered by a burst of 0x87 frames of
output, the last flagged END, and MORE on it while output is still buffered.
A station transmits only in answer to a frame addressed to it, so the bus
never has two talkers - which is also how --find works: it polls one ID at a
time and waits for an answer before trying the next.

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

    def read_reply(self, want_type, timeout=REPLY_TIMEOUT_S, any_station=False):
        """Next valid reply frame of want_type from our station, or None.

        any_station: accept the reply from whichever station sent it and
        return (station, payload) - for discovery, where a reply that lands
        after its probe timed out still names the station that sent it.
        """
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            frame = self._parse()
            if frame is None:
                chunk = self.ser.read(256)
                if chunk:
                    self.rx += chunk
                continue
            sid, _seq, mtype, payload = frame
            if any_station and mtype == want_type:
                return sid, payload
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


# Quad stations are 0x03-0x09 in the system topology; try those first.
LIKELY_IDS = list(range(3, 10))
# A poll is answered in ~15 ms typically, but up to ~40 ms has been measured
# through an FTDI adapter (its USB latency timer) - wait comfortably longer.
FIND_TIMEOUT_S = 0.06
FIND_LATE_S = 0.3       # after the sweep, for a reply to the last probes


def find_station(bus, verbose=True):
    """Poll IDs one at a time; return the station that answers, or None.

    Waiting for each answer (or its timeout) before the next poll matters:
    a station replies ~0.2 ms after its frame, so a back-to-back burst would
    have it talking over the rest of the sweep. A reply is accepted whenever
    it arrives and identified by the ID it carries, so one that lands while
    a later ID is being probed still finds the station.
    """
    ids = LIKELY_IDS + [i for i in range(1, 255) if i not in LIKELY_IDS]
    t0 = time.monotonic()
    bus.ser.reset_input_buffer()
    bus.rx.clear()
    found = None
    for n, sid in enumerate(ids):
        if verbose and n % 16 == 0:
            sys.stderr.write(f"\rsearching... ID {sid:3d}  ({n}/{len(ids)})")
            sys.stderr.flush()
        bus.station = sid
        bus.send(MSG_CONSOLE_POLL)
        found = bus.read_reply(MSG_CONSOLE_POLL | REPLY, FIND_TIMEOUT_S, any_station=True)
        if found:
            break
    else:
        found = bus.read_reply(MSG_CONSOLE_POLL | REPLY, FIND_LATE_S, any_station=True)
    bus.timeouts = 0
    if found:
        sid = found[0]
        bus.station = sid
        if verbose:
            sys.stderr.write(f"\rfound station {sid} in {time.monotonic() - t0:.1f} s"
                             + " " * 20 + "\n")
        return sid
    if verbose:
        sys.stderr.write(f"\rno station answered on IDs 1-254 ({time.monotonic() - t0:.0f} s)"
                         " - check the port, A/B wiring, and that the board runs\n"
                         "RS485-capable firmware (e28c3be or later)\n")
    return None


def station_arg(text):
    """--station: an ID 1-254, or 'auto' to find it."""
    if text.lower() == "auto":
        return "auto"
    try:
        sid = int(text, 0)
    except ValueError:
        raise argparse.ArgumentTypeError("an ID 1-254, or 'auto'")
    if not 1 <= sid <= 254:
        raise argparse.ArgumentTypeError("must be 1-254 (0 is the master, 255 broadcast)")
    return sid


def open_station(port, baud, station):
    """A Bus for station (an ID, or 'auto'), or exit if 'auto' finds nothing."""
    bus = Bus(port, baud, station if station != "auto" else 0)
    if station == "auto" and find_station(bus) is None:
        bus.ser.close()
        sys.exit(1)
    return bus


# A station restarting ('reboot', a program load, the watchdog) is silent for
# a few seconds; wait this long for it before giving up.
REBOOT_WAIT_S = 15.0


def is_reboot(cmd):
    return cmd.strip().lower() == "reboot"


def wait_until_back(bus, timeout_s):
    """Poll until the station answers again; True if it did in time."""
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        _, answered = bus.poll()
        if answered:
            return True
        time.sleep(0.2)
    return False


def run_commands(bus, commands, quiet_s):
    for cmd in commands:
        bus.send_text(cmd + "\r")
        if is_reboot(cmd):
            # Its output is lost with the reset; wait for the restart so the
            # next command is not sent into a station that is still booting.
            time.sleep(1.0)
            if not wait_until_back(bus, REBOOT_WAIT_S):
                raise ConnectionError(f"station {bus.station} did not come back after reboot")
            sys.stdout.write(f"[station {bus.station} rebooted]\n")
            continue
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
    """Type at the station until 'exit' or Ctrl+C.

    Never gives up on the station: one that stops answering - rebooting,
    reprogrammed, or unplugged - is reported once and picked up again when it
    answers, with a fresh prompt. Lines typed meanwhile are reported as not
    sent rather than ending the session.
    """
    lines = queue.Queue()

    def reader():
        for line in sys.stdin:
            lines.put(line.rstrip("\r\n"))
        lines.put(None)

    threading.Thread(target=reader, daemon=True).start()
    print(f"station {bus.station} remote console - 'exit' or Ctrl+C to leave")
    bus.send_text("\r")                      # draws a fresh prompt
    silent = 0
    lost = False                             # told the user it went quiet
    while True:
        try:
            line = lines.get_nowait()
        except queue.Empty:
            line = ""
        if line is None or line.strip().lower() == "exit":
            return
        if line:
            try:
                bus.send_text(line + "\r")
                if is_reboot(line):
                    print(f"[station {bus.station} rebooting - reconnects when it answers]")
                    lost = True
                    time.sleep(1.0)
            except ConnectionError:
                print(f"[station {bus.station} not answering - '{line}' was not sent]")
        text, answered = bus.poll()
        if text:
            sys.stdout.write(text)
            sys.stdout.flush()
        if answered:
            if lost:
                print(f"[station {bus.station} is back]")
                lost = False
                try:
                    bus.send_text("\r")      # a prompt to type at
                except ConnectionError:
                    pass
            silent = 0
        else:
            silent += 1
            if silent == 20 and not lost:
                print(f"\n[no reply from station {bus.station} - waiting; check wiring, ID, "
                      "and that the station is off the splitter]")
                lost = True
        # Back off while it is silent: each unanswered poll already waits
        # out its timeout, and there is nothing to fetch.
        time.sleep(poll_s if not lost else 0.25)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("port", help="USB-RS485 adapter, e.g. COM12")
    target = ap.add_mutually_exclusive_group(required=True)
    target.add_argument("--station", type=station_arg,
                        help="station ID (1-254), or 'auto' to find it first")
    target.add_argument("--find", action="store_true",
                        help="report the attached station's ID and exit")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("-c", "--command", action="append", default=[],
                    help="run this command and exit (repeatable)")
    ap.add_argument("--poll", type=float, default=0.05, help="poll interval, s")
    ap.add_argument("--quiet", type=float, default=0.6,
                    help="with -c: a command is done after this long with no output, s")
    args = ap.parse_args()

    if args.find:
        bus = Bus(args.port, args.baud, 0)
        try:
            sid = find_station(bus)
        except KeyboardInterrupt:
            sid = None
        finally:
            bus.ser.close()
        if sid is None:
            sys.exit(1)
        print(sid)
        return

    bus = open_station(args.port, args.baud, args.station)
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
