#include "Console.h"
#include <string.h>
#include <stdlib.h>
#include "../board/Board.h"
#include "../drivers/EstopOutput.h"
#include "../system/Faults.h"
#include "../system/MotorProfiles.h"
#include "../system/Settings.h"
#include "../system/SharedState.h"
#include "../system/StateMachine.h"
#include "../system/Watchdog.h"
#include "../system/JogBus.h"
#include "../drivers/As5600.h"
#include "../motion/Bts7960Channel.h"
#include "../motion/FollowMonitor.h"
#include "../system/FaultRestart.h"
#include "../system/ResetReason.h"
#include "../motion/MotorChannel.h"
#include "../motion/RoboclawChannel.h"
#include "../animation/AnimationEngine.h"
#include "../animation/Stations.h"
#include "AnimComProtocol.h"
#include "AnimComSlave.h"
#include "RemoteConsole.h"
#include "RemoteUpdate.h"

// ---------------------------------------------------------------------------
// Settings field table - every NVM value editable as "cfg set <key> <value>".
// Built once at begin(); the future UI config screen reuses this table.
// ---------------------------------------------------------------------------
namespace {

Print& out();   // the terminal being served - see "terminals" below

const char* kMotorTypeNames[]   ={"roboclaw", "bts7960", "none"};
const char* kEncoderTypeNames[] = {"none", "quad", "as5600"};
const char* kEndstopTypeNames[] = {"none", "switch"};
const char* kHomeDirNames[]     = {"cw", "ccw"};
const char* kJogModeNames[]     = {"duty", "vel", "pos"};
const char* kIdleNames[]        = {"coast", "hold"};
const char* kEndstopHitNames[]  = {"rehome", "fault", "warn", "rest"};
const char* kServoTypeNames[]   = {"servo", "none"};
const char* kBoolNames[]        = {"off", "on"};
const char* kBoardNames[]       = {"auto", "rcv2", "v1"};   // Board::BoardModel

// Settings whose units or applicability depend on the driver backend carry a
// note for each. Only the one matching this channel's actual type is shown,
// so an operator sees the real engineering unit for the hardware in front of
// them rather than being told that it varies.
struct Field {
    char  key[24];
    enum Kind : uint8_t { U8, I32, U32, F32, EN } kind;
    void* p;
    const char* const* names;   // EN (and bool-as-EN) only
    uint8_t nNames;
    const char* noteRc;         // shown on a roboclaw channel (nullptr = none)
    const char* noteBts;        // shown on a bts7960 channel
    int8_t  motor;              // 0/1 for per-motor fields, -1 for globals
};

// 4 globals + 29 per motor + 5 per servo = 72 today; leave headroom. A full
// table is reported, not silently truncated - a missing key looks like a bug
// somewhere else entirely.
Field   g_fields[96];
uint8_t g_nFields = 0;

void addField(const char* prefix, const char* name, Field::Kind kind, void* p,
              const char* const* names = nullptr, uint8_t nNames = 0,
              const char* noteRc = nullptr, const char* noteBts = nullptr) {
    if (g_nFields >= sizeof(g_fields) / sizeof(g_fields[0])) {
        out().printf("cfg: field table full - '%s%s' dropped; enlarge g_fields\r\n",
                      prefix, name);
        return;
    }
    Field& f = g_fields[g_nFields++];
    snprintf(f.key, sizeof(f.key), "%s%s", prefix, name);
    f.kind = kind; f.p = p; f.names = names; f.nNames = nNames;
    f.noteRc = noteRc; f.noteBts = noteBts;
    f.motor = (prefix[0] == 'm' && (prefix[1] == '1' || prefix[1] == '2'))
              ? (int8_t)(prefix[1] - '1') : (int8_t)-1;
}

// The note for the backend this channel actually uses. Globals resolve
// against whether any motor uses the Roboclaw.
const char* fieldNote(const Field& f) {
    if (!f.noteRc && !f.noteBts) return "";
    bool isRc;
    if (f.motor >= 0) {
        isRc = Settings::d.motor[f.motor].motorType == (uint8_t)MotorType::ROBOCLAW;
    } else {
        isRc = false;
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            if (Settings::d.motor[m].motorType == (uint8_t)MotorType::ROBOCLAW) isRc = true;
        }
    }
    const char* n = isRc ? f.noteRc : f.noteBts;
    return n ? n : "";
}

void printFieldValue(const Field& f) {
    switch (f.kind) {
        case Field::U8:  out().printf("%u",  *(uint8_t*)f.p); break;
        case Field::I32: out().printf("%ld", (long)*(int32_t*)f.p); break;
        case Field::U32: out().printf("%lu", (unsigned long)*(uint32_t*)f.p); break;
        case Field::F32: out().printf("%.3f", *(float*)f.p); break;
        case Field::EN: {
            uint8_t v = *(uint8_t*)f.p;
            if (v < f.nNames) out().print(f.names[v]);
            else              out().printf("?%u", v);
            break;
        }
    }
}

bool setFieldValue(Field& f, const char* val) {
    switch (f.kind) {
        case Field::U8:  *(uint8_t*)f.p  = (uint8_t)strtoul(val, nullptr, 0); return true;
        case Field::I32: *(int32_t*)f.p  = (int32_t)strtol(val, nullptr, 0);  return true;
        case Field::U32: *(uint32_t*)f.p = (uint32_t)strtoul(val, nullptr, 0); return true;
        case Field::F32: *(float*)f.p    = strtof(val, nullptr);              return true;
        case Field::EN:
            for (uint8_t i = 0; i < f.nNames; i++) {
                if (strcasecmp(val, f.names[i]) == 0) { *(uint8_t*)f.p = i; return true; }
            }
            if (isdigit((unsigned char)val[0])) {
                uint8_t v = (uint8_t)strtoul(val, nullptr, 0);
                if (v < f.nNames) { *(uint8_t*)f.p = v; return true; }
            }
            return false;
    }
    return false;
}

// --- terminals ---------------------------------------------------------------
// Two terminals share one console: USB, and RS485 via RemoteConsole. Each has
// its own line being typed; every command prints to the terminal it came
// from, through out().
struct Terminal {
    Print*  port;
    bool    echo;          // USB echoes keystrokes; the RS485 tool shows its own
    char    line[96];
    uint8_t len;
};
Terminal g_usb    = {&Serial, true, {}, 0};
Terminal g_remote = {&RemoteConsole::port(), false, {}, 0};
Terminal* g_term  = &g_usb;    // the terminal being served right now

Print& out() { return *g_term->port; }

bool    g_wasConnected = false;
const char* g_fwName = "";
const char* g_fwVer  = "";

} // namespace

static const char* animStateName(uint8_t s);
static const char* stepLabel(uint8_t i);
static void warnEncInvert(const char* key);

// homespeed, homedist and hometimeout are coupled: the timeout covers the
// whole homing sequence, so it must outlast the worst-case seek at the
// configured creep speed. Getting this wrong aborts a perfectly healthy
// home, so say so at the moment a related value changes.
// encinvert corrects an encoder that counts against its motor, but only where
// the Pico closes the loop. On a Roboclaw the velocity loop runs inside the
// controller against its own encoder, so flipping our copy of the reading
// would make the console look right while the controller still winds up into
// a runaway - and would blind the runaway detector at the same time.
static void warnEncInvert(const char* key) {
    if (!strstr(key, "encinvert")) return;
    uint8_t m = (key[1] == '2') ? 1 : 0;
    if (m >= Board::NUM_MOTORS) return;
    if (!Settings::d.motor[m].encInvert) return;
    if (Settings::d.motor[m].motorType != (uint8_t)MotorType::ROBOCLAW) return;

    out().printf("  warning: m%u is a roboclaw channel - encinvert is IGNORED there.\r\n", m + 1);
    out().println("  The Roboclaw closes its own velocity loop on its own encoder, so a");
    out().println("  backwards encoder must be fixed in hardware: swap that encoder's A/B");
    out().println("  leads, or swap the motor leads. encinvert applies to bts7960 only.");
}

// The station keeps answering on its boot-time ID (Settings::activeStationId),
// so a session on the RS485 console survives changing it - say when it applies.
static void noteStationId(const char* key) {
    if (strcmp(key, "station") != 0) return;
    if (Settings::stationIdPending()) {
        out().printf("  note: still station %u until reboot - 'cfg save' then 'reboot' to become %u\r\n",
                     Settings::activeStationId(), Settings::d.stationId);
    }
}

// Hardware this board does not have. A Quad V1 board has no Roboclaw and no
// quadrature inputs - its GPIO8/9 are motor 1's endstops - so those choices
// are refused outright rather than accepted and silently dropped at boot.
static bool refuseForBoard(const char* key, const char* val) {
    if (Board::hasRoboclaw()) return false;
    size_t n = strlen(key);
    bool type = n > 5 && key[0] == 'm' && strcasecmp(key + n - 5, ".type") == 0;
    bool enc  = n > 8 && strcasecmp(key + n - 8, ".encoder") == 0;
    if ((type && strcasecmp(val, "roboclaw") == 0) || (enc && strcasecmp(val, "quad") == 0)) {
        out().printf("refused: this is a %s board - no Roboclaw or quadrature inputs. "
                     "Use bts7960 + as5600 (or none).\r\n", Board::modelName(Board::model()));
        return true;
    }
    return false;
}

// The model is fixed at boot, like the motor types - say when a change applies.
static void noteBoard(const char* key) {
    if (strcmp(key, "board") != 0) return;
    out().printf("  note: running as %s until reboot (probe found %s) - 'cfg save' then 'reboot'\r\n",
                 Board::modelName(Board::model()), Board::modelName(Board::detected()));
}

static void warnHomingConsistency(const char* key) {
    if (!strstr(key, "home")) return;
    uint8_t m = (key[1] == '2') ? 1 : 0;
    if (m >= Board::NUM_MOTORS) return;
    const MotorSettings& ms = Settings::d.motor[m];
    if (ms.homeSpeedDps <= 0.0f || ms.homeDistanceLimitDeg <= 0.0f) return;

    float needS = ms.homeDistanceLimitDeg / ms.homeSpeedDps;
    if (ms.homeTimeoutS < needS) {
        out().printf("  warning: m%u.hometimeout %.0fs cannot cover %.0f deg at %.0f deg/s"
                      " (needs > %.0fs) - homing will abort with HOME TIME\r\n",
                      m + 1, ms.homeTimeoutS, ms.homeDistanceLimitDeg,
                      ms.homeSpeedDps, needS);
    }
    if (ms.endstopType == (uint8_t)EndstopType::LIMIT_SWITCH &&
        ms.homeOffsetDeg <= 0.0f &&
        Settings::d.endstopHitPolicy != (uint8_t)EndstopHitPolicy::REST) {
        out().printf("  warning: m%u.homeoffset 0 homes ONTO the switch - set endstophit rest,"
                      " or resting there counts as a strike\r\n", m + 1);
    }
}

// Print active fault bits by name. Operators should never have to decode a
// hex mask to find out why the machine stopped.
static void printFaultNames(uint32_t mask) {
    if (!mask) { out().print("none"); return; }
    bool first = true;
    for (uint8_t b = 0; b < FAULT_COUNT; b++) {
        if (!(mask & (1u << b))) continue;
        out().printf("%s%s", first ? "" : ", ", Faults::name((FaultBit)b));
        first = false;
    }
}

// ---------------------------------------------------------------------------

static void cmdBoard();   // defined with cmdStatus

void Console::buildFieldTable() {
    g_nFields = 0;
    addField("", "station", Field::U8, &Settings::d.stationId);
    addField("", "rcaddr",  Field::U8, &Settings::d.rcAddr, nullptr, 0,
             "   # RC: packet serial address",
             "   # BTS: unused - no roboclaw configured");
    addField("", "autorun", Field::EN, &Settings::d.autoRun, kBoolNames, 2);
    addField("", "endstophit", Field::EN, &Settings::d.endstopHitPolicy, kEndstopHitNames, 4);
    addField("", "board",   Field::EN, &Settings::d.boardModel, kBoardNames, 3);

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        char pre[4];
        snprintf(pre, sizeof(pre), "m%u.", m + 1);
        MotorSettings& ms = Settings::d.motor[m];
        addField(pre, "type",        Field::EN,  &ms.motorType,   kMotorTypeNames,   3);
        addField(pre, "encoder",     Field::EN,  &ms.encoderType, kEncoderTypeNames, 3);
        addField(pre, "endstop",     Field::EN,  &ms.endstopType, kEndstopTypeNames, 2);
        addField(pre, "homeonstart", Field::EN,  &ms.homeOnStart, kBoolNames, 2);
        addField(pre, "homedir",     Field::EN,  &ms.homeDir,     kHomeDirNames, 2);
        addField(pre, "invert",      Field::EN,  &ms.invert,      kBoolNames, 2);
        addField(pre, "encinvert",   Field::EN,  &ms.encInvert,   kBoolNames, 2,
                 "   # RC: ignored - swap encoder A/B or motor leads instead",
                 "   # BTS: flips the AS5600 sign only");
        addField(pre, "jog",         Field::EN,  &ms.jogMode,     kJogModeNames, 3);
        addField(pre, "idle",        Field::EN,  &ms.idleHold,    kIdleNames, 2,
                 "   # RC: coast = drive removed, shaft free",
                 "   # BTS: coast still BRAKES - driver enables are not routed");
        addField(pre, "homespeed",   Field::F32, &ms.homeSpeedDps);
        addField(pre, "hometimeout", Field::F32, &ms.homeTimeoutS);
        addField(pre, "homedist",    Field::F32, &ms.homeDistanceLimitDeg);
        addField(pre, "homeoffset",  Field::F32, &ms.homeOffsetDeg);
        addField(pre, "cpr",         Field::I32, &ms.countsPerRev, nullptr, 0,
                 "   # RC: quadrature PPR x 4, per motor shaft rev",
                 "   # BTS: 4096 for an AS5600 (12-bit, one turn)");
        addField(pre, "gearratio",   Field::F32, &ms.gearRatio);
        addField(pre, "velkp",       Field::F32, &ms.velKp, nullptr, 0,
                 "   # RC: Roboclaw gain, QPPS domain (pushed to controller)",
                 "   # BTS: Pico gain, %duty per deg/s");
        addField(pre, "velki",       Field::F32, &ms.velKi, nullptr, 0,
                 "   # RC: Roboclaw gain, QPPS domain (pushed to controller)",
                 "   # BTS: Pico gain, %duty per deg (accumulated error)");
        addField(pre, "velkd",       Field::F32, &ms.velKd, nullptr, 0,
                 "   # RC: Roboclaw gain, QPPS domain (pushed to controller)",
                 "   # BTS: Pico gain, %duty per deg/s^2");
        addField(pre, "velmaxqpps",  Field::U32, &ms.velMaxQpps, nullptr, 0,
                 "   # RC: encoder counts/sec free-run, scales the Roboclaw PID",
                 "   # BTS: unused - maxvel is the speed clamp here");
        addField(pre, "poskp",       Field::F32, &ms.posKp);
        addField(pre, "poski",       Field::F32, &ms.posKi);
        addField(pre, "poskd",       Field::F32, &ms.posKd);
        addField(pre, "travelmin",   Field::F32, &ms.travelMinDeg);
        addField(pre, "travelmax",   Field::F32, &ms.travelMaxDeg);
        addField(pre, "traversevel", Field::F32, &ms.traverseVelDps);
        addField(pre, "accel",       Field::F32, &ms.accelDps2);
        addField(pre, "maxvel",      Field::F32, &ms.maxVelDps);
        // Set by the 'zero' command; listed so a capture restores it. The
        // angle is where THIS board's magnet sits - re-zero after a rebuild.
        addField(pre, "zeroset",     Field::EN,  &Settings::d.zeroSet[m], kBoolNames, 2,
                 "   # RC: unused - needs an AS5600",
                 "   # BTS: on = boot position from the AS5600 angle (see 'zero')");
        addField(pre, "zeroraw",     Field::I32, &Settings::d.zeroRaw[m], nullptr, 0,
                 "   # RC: unused - needs an AS5600",
                 "   # BTS: AS5600 angle 0..4095 at 0 deg");
        addField(pre, "friction",    Field::U8,  &Settings::d.frictionPct[m], nullptr, 0,
                 "   # RC: unused",
                 "   # BTS: %duty added along the motion to cancel breakaway friction (0 = off)");
    }

    for (uint8_t s = 0; s < Board::NUM_SERVOS; s++) {
        char pre[4];
        snprintf(pre, sizeof(pre), "s%u.", s + 3);   // servos are motors 3/4
        ServoSettings& sv = Settings::d.servo[s];
        addField(pre, "type",    Field::EN,  &sv.type, kServoTypeNames, 2);
        addField(pre, "min",     Field::F32, &sv.minDeg);
        addField(pre, "max",     Field::F32, &sv.maxDeg);
        addField(pre, "startup", Field::F32, &sv.startupDeg);
        addField(pre, "slew",    Field::F32, &sv.slewDpsMax);
    }
}

void Console::begin(const char* fwName, const char* fwVersion) {
    g_fwName = fwName;
    g_fwVer  = fwVersion;
    buildFieldTable();
}

void Console::poll() {
    // Banner on every terminal attach - solves the "missed the boot print"
    // problem of a shared programming/console USB port.
    bool connected = (bool)Serial;
    if (connected && !g_wasConnected) {
        delay(50);                 // let the host finish opening the port
        g_term = &g_usb;
        printBanner();
        printPrompt();
        g_usb.len = 0;
    }
    g_wasConnected = connected;

    pollAnimTrace(connected);

    if (connected) {
        g_term = &g_usb;
        while (Serial.available()) feed((char)Serial.read());
    }
    // RS485 needs no attach: AnimComSlave queues CONSOLE_IN text whenever a
    // laptop sends it, and output waits in RemoteConsole until polled.
    g_term = &g_remote;
    char c;
    while (RemoteConsole::port().readChar(c)) feed(c);
    g_term = &g_usb;
}

// One received character for the terminal being served (g_term).
void Console::feed(char c) {
    Terminal& t = *g_term;
    if (c == '\r' || c == '\n') {
        out().println();
        t.line[t.len] = '\0';
        if (t.len > 0) handleLine(t.line);
        t.len = 0;
        printPrompt();
    } else if (c == 0x08 || c == 0x7F) {          // backspace / delete
        if (t.len > 0) { t.len--; if (t.echo) out().print("\b \b"); }
    } else if (c >= 0x20 && t.len < sizeof(t.line) - 1) {
        t.line[t.len++] = c;
        if (t.echo) out().print(c);
    }
}

void Console::printBanner() {
    Snapshot s = SharedState::read();
    out().println();
    out().printf("%s v%s\r\n", g_fwName, g_fwVer);
    out().printf("station %u | state %s | type 'help'\r\n",
                  Settings::activeStationId(), sysStateName(s.state));

    // Losing or upgrading a stored configuration is never silent.
    switch (Settings::loadResult()) {
        case Settings::LoadResult::DEFAULTED:
            out().println("*** SETTINGS WERE RESET TO FACTORY DEFAULTS ***");
            out().println("    No valid stored configuration was found. Re-enter this");
            out().println("    board's settings (see docs/motor_setup_guide.md) and save.");
            break;
        case Settings::LoadResult::MIGRATED:
            out().printf("settings upgraded from v%u - run 'cfg save' to persist\r\n",
                          Settings::migratedFrom());
            break;
        default:
            break;
    }
}

void Console::printPrompt() {
    out().print("> ");
}

#ifdef SERVO_PULSE_MEASURE
// ---------------------------------------------------------------------------
// Debug build only - off by default; uncomment -D SERVO_PULSE_MEASURE in
// platformio.ini (usage: docs/motor_setup_guide.md section 8). Times a servo
// output with no instrument: the pad's input buffer still sees the level
// while the Servo library's PIO drives the pin, so we poll it and timestamp
// the edges. Interrupts stay on (USB needs them), so a few us of jitter
// shows up as the min..max spread. This is the Pico pin, before the 1k
// series resistor - it proves the timing, not the trace or the connector.
// ---------------------------------------------------------------------------
static bool waitLevel(uint pin, bool level, uint32_t deadlineUs, uint32_t& atUs) {
    while ((int32_t)(time_us_32() - deadlineUs) < 0) {
        if (gpio_get(pin) == level) { atUs = time_us_32(); return true; }
    }
    return false;
}

static void cmdServoMeasure(int argc, char** argv) {
    if (argc < 3 || strcasecmp(argv[1], "measure") != 0 ||
        (strcasecmp(argv[2], "s3") != 0 && strcasecmp(argv[2], "s4") != 0)) {
        out().println("usage: servo measure s3|s4");
        return;
    }
    const uint8_t v   = (uint8_t)(argv[2][1] - '3');
    const uint    pin = Board::SERVO[v];
    if (Settings::d.servo[v].type != (uint8_t)ServoType::SERVO) {
        out().printf("note: s%u.type is none - the pin is not driven, expect no pulses\r\n", v + 3);
    }

    // Sync to a rising edge, then time kCycles full periods.
    static constexpr uint8_t kCycles = 5;
    uint32_t t, rise, fall, next;
    uint32_t deadline = time_us_32() + 100000;
    if (!waitLevel(pin, false, deadline, t)) {
        out().printf("s%u (GPIO%u): stuck HIGH for 100 ms - no pulses\r\n", v + 3, pin);
        return;
    }
    if (!waitLevel(pin, true, deadline, rise)) {
        out().printf("s%u (GPIO%u): stuck LOW for 100 ms - no pulses\r\n", v + 3, pin);
        return;
    }
    uint32_t hiMin = UINT32_MAX, hiMax = 0, perMin = UINT32_MAX, perMax = 0;
    uint64_t hiSum = 0, perSum = 0;
    uint8_t  n = 0;
    for (uint8_t i = 0; i < kCycles; i++) {
        if (!waitLevel(pin, false, rise + 50000, fall)) break;
        if (!waitLevel(pin, true,  rise + 50000, next)) break;
        uint32_t hi = fall - rise, per = next - rise;
        hiMin  = min(hiMin, hi);   hiMax  = max(hiMax, hi);   hiSum  += hi;
        perMin = min(perMin, per); perMax = max(perMax, per); perSum += per;
        n++;
        rise = next;
    }
    if (n == 0) {
        out().printf("s%u (GPIO%u): one pulse seen, but it did not repeat within 50 ms\r\n", v + 3, pin);
        return;
    }
    uint32_t hiAvg = (uint32_t)(hiSum / n), perAvg = (uint32_t)(perSum / n);
    out().printf("s%u (GPIO%u): high %lu us (%lu..%lu), period %lu us (%lu..%lu) = %.1f Hz, %u cycles\r\n",
                  v + 3, pin, (unsigned long)hiAvg, (unsigned long)hiMin, (unsigned long)hiMax,
                  (unsigned long)perAvg, (unsigned long)perMin, (unsigned long)perMax,
                  1e6f / perAvg, n);

    // What the firmware asked for: Servo.write() maps whole degrees 0..180
    // onto 1000..2000 us.
    long deg = lroundf(SharedState::read().servoActual[v]);
    out().printf("  firmware angle %ld deg -> expected %ld us, period 20000 us (50 Hz)\r\n",
                  deg, map(constrain(deg, 0L, 180L), 0L, 180L, 1000L, 2000L));
}
#endif

void Console::handleLine(char* line) {
    // Strip '#' comments so an annotated configuration block can be pasted
    // straight from the setup guide without each comment line coming back
    // as an unknown command.
    for (char* p = line; *p; p++) {
        if (*p == '#') { *p = '\0'; break; }
    }
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    // Tokenize in place.
    char* argv[8];
    int argc = 0;
    for (char* tok = strtok(line, " \t"); tok && argc < 8; tok = strtok(nullptr, " \t")) {
        argv[argc++] = tok;
    }
    if (argc == 0) return;

    if      (strcasecmp(argv[0], "help")   == 0) cmdHelp();
    else if (strcasecmp(argv[0], "ver")    == 0) out().printf("%s v%s\r\n", g_fwName, g_fwVer);
    else if (strcasecmp(argv[0], "board")  == 0) cmdBoard();
    else if (strcasecmp(argv[0], "status") == 0) cmdStatus();
    else if (strcasecmp(argv[0], "faults") == 0) cmdFaults();
    else if (strcasecmp(argv[0], "fault")  == 0) cmdFault(argc, argv);
    else if (strcasecmp(argv[0], "cfg")    == 0) cmdCfg(argc, argv);
    else if (strcasecmp(argv[0], "estop")  == 0) cmdEstop(argc, argv);
    else if (strcasecmp(argv[0], "jog")    == 0) cmdJog(argc, argv);
    else if (strcasecmp(argv[0], "zero")   == 0) cmdZero(argc, argv);
    else if (strcasecmp(argv[0], "mot")    == 0) cmdMot();
    else if (strcasecmp(argv[0], "enc")    == 0) cmdEnc();
    else if (strcasecmp(argv[0], "home")   == 0) {
        out().println(StateMachine::requestHome()
                       ? "homing all motors with endstop switches"
                       : "refused - must be in an operating state (not BOOT/FAULT)");
    }
    else if (strcasecmp(argv[0], "manual") == 0) {
        if (argc >= 2 && strcasecmp(argv[1], "on") == 0) {
            const bool homing = StateMachine::state() == SysState::HOME;
            if (!StateMachine::requestManual(true)) {
                out().println("refused - FAULT: recover with 'fault ack' first");
            } else if (homing) {
                out().println("manual mode requested - homing halted, axes left unhomed");
            } else {
                out().println("manual mode requested");
            }
        }
        else if (argc >= 2 && strcasecmp(argv[1], "off") == 0) { StateMachine::requestManual(false); out().println("manual mode released"); }
        else out().println("usage: manual on|off");
    }
    else if (strcasecmp(argv[0], "sim")    == 0) cmdSim(argc, argv);
#ifdef SERVO_PULSE_MEASURE
    else if (strcasecmp(argv[0], "servo")  == 0) cmdServoMeasure(argc, argv);
#endif
    else if (strcasecmp(argv[0], "anim")   == 0) cmdAnim(argc, argv);
    else if (strcasecmp(argv[0], "preset") == 0) cmdPreset(argc, argv);
    else if (strcasecmp(argv[0], "reboot") == 0) { out().println("rebooting..."); out().flush(); RoboclawChannel::quiesceForReboot(); rp2040.reboot(); }
    else if (strcasecmp(argv[0], "hang")   == 0) {
        // Deliberately stall this core so the watchdog can be proven to work
        // on the bench. Without a way to trigger it, an untested watchdog is
        // just an assumption.
        out().println("stalling core 0 - the watchdog should reset the board");
        out().flush();
        for (;;) { /* wait for the watchdog */ }
    }
    else out().printf("unknown command '%s' - type 'help'\r\n", argv[0]);
}

void Console::cmdHelp() {
    out().println("status                    system overview");
    out().println("faults                    active + latched faults by name");
    out().println("fault raise|clear <n>     test-inject fault bit n");
    out().println("fault ack                 operator acknowledge (as FAULT screen)");
    out().println("cfg show [m1|m2|s3|s4]    list settings (optionally one group; m3/m4 = s3/s4)");
    out().println("cfg set <key> <value>     change a setting in RAM");
    out().println("cfg save                  persist settings to flash");
    out().println("cfg load                  reload last saved settings");
    out().println("cfg defaults              factory defaults (RAM only)");
    out().println("preset                    list known motor profiles");
    out().println("preset <name> m1|m2       load a whole motor config from a profile");
    out().println("manual on|off             enter/exit MANUAL_LOCAL_OP");
    out().println("jog m1|m2 vel|pos|duty <v>  jog a motor (MANUAL state only)");
    out().println("jog s3|s4 <deg> | stop      move a servo (MANUAL state only)");
    out().println("jog stop                  stop all jogs");
    out().println("zero m1|m2 [deg] | clear  store this position as 0 (or deg); kept by cfg save");
#ifdef SERVO_PULSE_MEASURE
    out().println("servo measure s3|s4       time a servo's PWM pulse (debug build)");
#endif
    out().println("mot                       motor channel + Roboclaw bus detail");
    out().println("enc                       AS5600 encoder detail: why ENCODER Mx is faulted");
    out().println("home                      re-home motors with endstop switches");
    out().println("anim                      station program, current step + what it waits on, recent steps");
    out().println("anim trace on|off         print every step change live, with why it ended");
    out().println("sim link on|off           force master link online (bench)");
    out().println("sim anim run|stop|off [pct]  inject/release a show command (bench)");
    out().println("estop                     show E-stop line (state machine owns it)");
    out().println("board                     which carrier board this is (probe, pins)");
    out().println("ver | reboot | hang (watchdog test)");
    out().println("(text after '#' is ignored, so guide config blocks paste as-is)");
    out().println("(cfg show notes the units of backend-specific settings, RC vs BTS)");
}

extern bool g_boardRefused[Board::NUM_MOTORS];

// "board     : Quad V1 (probe Quad V1, cfg auto)" - plus any channel the board
// could not honour.
static void printBoardLine() {
    out().printf("board     : %s (probe %s, cfg %s)\r\n",
                 Board::modelName(Board::model()), Board::modelName(Board::detected()),
                 kBoardNames[Settings::d.boardModel < 3 ? Settings::d.boardModel : 0]);
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (g_boardRefused[m]) {
            out().printf("  *** m%u is set to roboclaw, which this board lacks - running unfitted;"
                         " set m%u.type bts7960 ***\r\n", m + 1, m + 1);
        }
    }
}

// 'board': identification detail for bench checks.
static void cmdBoard() {
    printBoardLine();
    uint8_t b = Board::probeBits();
    out().printf("probe     : GPIO%u reads %s with pull-up, %s with pull-down -> %s\r\n",
                 Board::BOARD_ID_PIN, (b & 1) ? "HIGH" : "LOW", (b & 2) ? "HIGH" : "LOW",
                 (b == 1) ? "floating (no Roboclaw E-stop net) = Quad V1"
                          : (b == 0) ? "held low (Roboclaw E-stop pull-down) = Quad RC V2"
                                     : "driven high - unexpected, treated as Quad RC V2");
    out().print("endstops  :");
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        out().printf(" m%u GPIO%u", m + 1, Board::endstopPin(m));
        if (Board::endstopFarPin(m) != Board::PIN_NONE)
            out().printf(" (far end GPIO%u)", Board::endstopFarPin(m));
    }
    out().println();
    out().printf("roboclaw  : %s\r\n", Board::hasRoboclaw() ? "supported (UART1 GPIO8/9, E-stop GPIO28)"
                                                            : "not on this board");
}

// Auto-restart (FaultRestart): one pending now, or the one that started this
// boot - the fault record itself does not survive the reboot, this does.
static void printRestartLine() {
    // Why this boot happened (ResetReason). A watchdog reset also says which
    // bring-up stage was running - the only trace a hang leaves.
    out().printf("reset     : %s", ResetReason::reasonName(ResetReason::reason()));
    if (ResetReason::watchdog()) {
        out().printf(" during %s", ResetReason::stageName(ResetReason::watchdogStage()));
        uint8_t n = ResetReason::watchdogInARow();
        if (n > 1) out().printf(" (%u in a row before running)", n);
    }
    out().println();

    int32_t left = FaultRestart::msUntilRestart();
    if (left >= 0) {
        out().printf("restart   : auto-restart in %.1f s ('fault ack' cancels)\r\n",
                      left / 1000.0f);
    }
    if (FaultRestart::restarted()) {
        out().print("restart   : this boot was an auto-restart after ");
        printFaultNames(FaultRestart::causeFaults());
        uint32_t n = FaultRestart::runCount();
        out().printf(" (%lu in a row)\r\n", (unsigned long)n);
    }
}

void Console::cmdStatus() {
    Snapshot s = SharedState::read();
    uint32_t up = millis() / 1000;
    out().printf("%s v%s | up %lum%02lus\r\n", g_fwName, g_fwVer,
                  (unsigned long)(up / 60), (unsigned long)(up % 60));
    out().printf("state     : %s\r\n", sysStateName(s.state));
    printBoardLine();
    out().printf("station   : %u", Settings::activeStationId());
    if (Settings::stationIdPending()) {
        out().printf("  (set to %u - takes effect after save + reboot)", Settings::d.stationId);
    }
    out().println();
    out().printf("animcom   : %s | show %s %u%% | %s step %u/%u %s  (see 'anim')\r\n",
                  s.linkOnline ? "online" : "offline",
                  animStateName(s.animState), s.animIntensity,
                  AnimationEngine::programName(),
                  s.animStep + 1, s.animSteps, stepLabel(s.animStep));
    if (Settings::loadResult() == Settings::LoadResult::DEFAULTED) {
        out().println("settings  : *** RESET TO DEFAULTS - re-enter and save ***");
    } else if (Settings::loadResult() == Settings::LoadResult::MIGRATED) {
        out().printf("settings  : upgraded from v%u - 'cfg save' to persist\r\n",
                      Settings::migratedFrom());
    }
    out().print("faults    : active ");
    printFaultNames(s.faultsActive);
    out().print(" | latched ");
    printFaultNames(s.faultsLatched);
    out().println();
    printRestartLine();
    if (RemoteUpdate::receiving()) {
        out().printf("update    : receiving %lu/%lu bytes over RS485 - every motor coasts\r\n",
                     (unsigned long)RemoteUpdate::received(), (unsigned long)RemoteUpdate::size());
    } else if (RemoteUpdate::staged()) {
        out().println("update    : new program staged, waiting for commit - every motor coasts");
    }
    if (EstopOutput::fitted()) out().printf("estop out : %s\r\n", s.estopHalted ? "HALT" : "PERMIT");
    else                       out().println("estop out : none on this board (no Roboclaw)");
    static const char* kHomePhases[] = {"idle", "release", "seek", "settle", "offset", "done", "FAILED"};
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        out().printf("endstop m%u: %-7s | home: ", m + 1,
                      s.endstopTripped[m] ? "TRIPPED" : "open");
        if (!s.homeEligible[m]) {
            // Distinguish "not configured to home" from "configured but idle" -
            // the usual reason homing appears not to run at boot.
            out().printf("not configured (needs m%u.endstop=switch + m%u.homeonstart=on)\r\n",
                          m + 1, m + 1);
        } else {
            out().printf("%s%s", kHomePhases[s.homePhase[m] < 7 ? s.homePhase[m] : 0],
                          s.homed[m] ? " (homed)" : "");
            if (s.endstopHits[m]) {
                out().printf(" | %u unexpected strike%s (policy: %s)",
                              s.endstopHits[m], s.endstopHits[m] == 1 ? "" : "s",
                              kEndstopHitNames[Settings::d.endstopHitPolicy < 4
                                               ? Settings::d.endstopHitPolicy : 0]);
            }
            out().println();
        }
    }
    out().printf("ctrl loop : tick %lu, worst %luus of %lums, overruns %lu\r\n",
                  (unsigned long)s.tick, (unsigned long)s.loopMaxUs,
                  (unsigned long)Board::CONTROL_PERIOD_MS,
                  (unsigned long)s.loopOverruns);
    out().printf("watchdog  : %s\r\n",
                  Watchdog::armed() ? "armed (both cores)" : "off");
}

void Console::cmdFaults() {
    uint32_t active = Faults::active(), latched = Faults::latched();
    printRestartLine();
    if (!active && !latched) { out().println("no faults"); return; }
    for (uint8_t b = 0; b < FAULT_COUNT; b++) {
        uint32_t m = 1u << b;
        if (!(active & m) && !(latched & m)) continue;
        out().printf("[%2u] %-14s %s%s%s\r\n", b, Faults::name((FaultBit)b),
                      (active & m) ? "ACTIVE" : "",
                      ((active & m) && (latched & m)) ? "+" : "",
                      (latched & m) ? "latched" : "");
    }
    if ((active | latched) & (1u << FAULT_POS_RUNAWAY)) {
        Snapshot s = SharedState::read();
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            if (s.motor[m].followTrip == (uint8_t)FollowTrip::NONE) continue;
            out().printf("     m%u %s | commanded %.1f dps, measured %.1f dps\r\n",
                          m + 1,
                          FollowMonitor::tripName((FollowTrip)s.motor[m].followTrip),
                          s.motor[m].followCmdDps, s.motor[m].followMeasDps);
        }
    }
    if ((active | latched) & (1u << FAULT_RC_STATUS)) {
        Snapshot s = SharedState::read();
        out().printf("     RCLAW STATUS register at fault: 0x%08lx =",
                      (unsigned long)s.rcLastErrStatus);
        static const struct { uint32_t m; const char* n; } kBits[] = {
            {RoboClawDriver::STATUS_ESTOP,           "estop"},
            {RoboClawDriver::STATUS_TEMP_ERR,        "temp-err"},
            {RoboClawDriver::STATUS_TEMP2_ERR,       "temp2-err"},
            {RoboClawDriver::STATUS_LBATT_HIGH,      "logic-batt-high"},
            {RoboClawDriver::STATUS_LBATT_LOW,       "logic-batt-low"},
            {RoboClawDriver::STATUS_M1_FAULT,        "M1-driver-fault"},
            {RoboClawDriver::STATUS_M2_FAULT,        "M2-driver-fault"},
            {RoboClawDriver::STATUS_M1_SPEED_ERR,    "M1-speed-err"},
            {RoboClawDriver::STATUS_M2_SPEED_ERR,    "M2-speed-err"},
            {RoboClawDriver::STATUS_M1_POS_ERR,      "M1-pos-err"},
            {RoboClawDriver::STATUS_M2_POS_ERR,      "M2-pos-err"},
            {RoboClawDriver::STATUS_M1_CURRENT_ERR,  "M1-current-err"},
            {RoboClawDriver::STATUS_M2_CURRENT_ERR,  "M2-current-err"},
            {RoboClawDriver::STATUS_M1_OVERCUR_WARN, "M1-overcur-warn"},
            {RoboClawDriver::STATUS_M2_OVERCUR_WARN, "M2-overcur-warn"},
            {RoboClawDriver::STATUS_MBATT_HIGH_WARN, "main-batt-high-warn"},
            {RoboClawDriver::STATUS_MBATT_LOW_WARN,  "main-batt-low-warn"},
            {RoboClawDriver::STATUS_TEMP_WARN,       "temp-warn"},
            {RoboClawDriver::STATUS_TEMP2_WARN,      "temp2-warn"},
            {RoboClawDriver::STATUS_S4_LIMIT,        "S4-limit"},
            {RoboClawDriver::STATUS_S5_LIMIT,        "S5-limit"},
            {RoboClawDriver::STATUS_M1_IDLE,         "M1-idle"},
            {RoboClawDriver::STATUS_M2_IDLE,         "M2-idle"},
            {RoboClawDriver::STATUS_RESET_WARN,      "reset"},
            {RoboClawDriver::STATUS_M1_REGEN_WARN,   "M1-regen-warn"},
            {RoboClawDriver::STATUS_M2_REGEN_WARN,   "M2-regen-warn"},
        };
        for (auto& b : kBits) {
            if (s.rcLastErrStatus & b.m) out().printf(" %s", b.n);
        }
        out().println();
    }
}

void Console::cmdFault(int argc, char** argv) {
    if (argc >= 2 && strcasecmp(argv[1], "ack") == 0) {
        out().println(StateMachine::requestFaultAck()
                       ? "acknowledged - re-running BOOT"
                       : "refused - critical fault still active");
        return;
    }
    if (argc < 3) { out().println("usage: fault raise|clear <bit>  |  fault ack"); return; }
    int b = atoi(argv[2]);
    if (b < 0 || b >= FAULT_COUNT) { out().printf("bit must be 0-%d\r\n", FAULT_COUNT - 1); return; }
    if      (strcasecmp(argv[1], "raise") == 0) { Faults::raise((FaultBit)b); out().printf("raised [%d] %s\r\n", b, Faults::name((FaultBit)b)); }
    else if (strcasecmp(argv[1], "clear") == 0) { Faults::clear((FaultBit)b); out().printf("cleared [%d] %s\r\n", b, Faults::name((FaultBit)b)); }
    else out().println("usage: fault raise|clear <bit>  |  fault ack");
}

void Console::cmdCfg(int argc, char** argv) {
    if (argc < 2) { out().println("usage: cfg show|set|save|load|defaults"); return; }

    if (strcasecmp(argv[1], "show") == 0) {
        const char* filter = (argc >= 3) ? argv[2] : nullptr;
        // Motors 3/4 are the servo channels, keyed s3./s4.; accept m3/m4 too
        // so the natural spelling doesn't silently match nothing.
        char alias[24];
        if (filter && (filter[0] == 'm' || filter[0] == 'M') &&
            (filter[1] == '3' || filter[1] == '4')) {
            snprintf(alias, sizeof(alias), "s%s", filter + 1);
            filter = alias;
        }
        uint8_t shown = 0;
        for (uint8_t i = 0; i < g_nFields; i++) {
            if (filter && strncasecmp(g_fields[i].key, filter, strlen(filter)) != 0) continue;
            out().printf("%-16s= ", g_fields[i].key);
            printFieldValue(g_fields[i]);
            out().println(fieldNote(g_fields[i]));
            shown++;
        }
        if (filter && shown == 0)
            out().printf("no settings match '%s' - groups are m1, m2, s3, s4\r\n", argv[2]);
        return;
    }
    if (strcasecmp(argv[1], "set") == 0) {
        if (argc < 4) { out().println("usage: cfg set <key> <value>"); return; }
        for (uint8_t i = 0; i < g_nFields; i++) {
            if (strcasecmp(g_fields[i].key, argv[2]) != 0) continue;
            if (refuseForBoard(g_fields[i].key, argv[3])) return;
            if (!setFieldValue(g_fields[i], argv[3])) {
                out().print("bad value; expected one of:");
                for (uint8_t n = 0; n < g_fields[i].nNames; n++) out().printf(" %s", g_fields[i].names[n]);
                out().println();
                return;
            }
            out().printf("%s = ", g_fields[i].key);
            printFieldValue(g_fields[i]);
            out().println("  (RAM only - 'cfg save' to persist)");
            {   // Repeat the backend-specific meaning at the moment it is set,
                // so an inert or misread setting is obvious immediately.
                const char* note = fieldNote(g_fields[i]);
                if (note[0]) out().printf(" %s\r\n", note);
            }
            warnHomingConsistency(g_fields[i].key);
            warnEncInvert(g_fields[i].key);
            noteStationId(g_fields[i].key);
            noteBoard(g_fields[i].key);
            return;
        }
        out().printf("unknown key '%s' - 'cfg show' lists keys\r\n", argv[2]);
        return;
    }
    if (strcasecmp(argv[1], "save") == 0) {
        Settings::save();
        out().println("saved to flash");
        return;
    }
    if (strcasecmp(argv[1], "load") == 0) {
        out().println(Settings::load() ? "reloaded from flash" : "flash invalid - RAM unchanged");
        return;
    }
    if (strcasecmp(argv[1], "defaults") == 0) {
        Settings::defaults();
        out().println("factory defaults in RAM - 'cfg save' to persist");
        return;
    }
    out().println("usage: cfg show|set|save|load|defaults");
}

void Console::cmdJog(int argc, char** argv) {
    // jog m1|m2 vel <dps> | pos <deg> | duty <pct> | stop     jog stop
    if (argc >= 2 && strcasecmp(argv[1], "stop") == 0) {
        JogBus::clearAll();
        out().println("all jogs stopped");
        return;
    }
    if (argc < 3) {
        out().println("usage: jog m1|m2 vel <dps> | pos <deg> | duty <pct> | stop");
        out().println("       jog s3|s4 <deg> | stop");
        out().println("       jog stop            (stop all)");
        return;
    }

    // Servos 3/4 take an absolute angle, as the Manual screen sets them.
    if (strcasecmp(argv[1], "s3") == 0 || strcasecmp(argv[1], "s4") == 0) {
        uint8_t v = (uint8_t)(argv[1][1] - '3');
        if (strcasecmp(argv[2], "stop") == 0) {
            JogBus::setServo(v, false, 0.0f);
            out().printf("s%u jog released\r\n", v + 3);
            return;
        }
        const ServoSettings& sv = Settings::d.servo[v];
        if (sv.type != (uint8_t)ServoType::SERVO) {
            out().printf("refused - s%u.type is none, so nothing is driven on it\r\n", v + 3);
            return;
        }
        char* end;
        float deg = strtof(argv[2], &end);
        if (end == argv[2]) { out().println("usage: jog s3|s4 <deg> | stop"); return; }
        float clamped = constrain(deg, sv.minDeg, sv.maxDeg);
        JogBus::setServo(v, true, clamped);
        out().printf("s%u jog %.1f deg", v + 3, clamped);
        if (clamped != deg) {
            out().printf("  (clamped from %.1f to s%u.min..max %.0f..%.0f)",
                          deg, v + 3, sv.minDeg, sv.maxDeg);
        }
        out().println();
        if (StateMachine::state() != SysState::MANUAL_LOCAL_OP) {
            out().println("note: jogs only act in MANUAL - type 'manual on'");
        }
        return;
    }

    uint8_t m;
    if      (strcasecmp(argv[1], "m1") == 0) m = 0;
    else if (strcasecmp(argv[1], "m2") == 0) m = 1;
    else { out().println("motor must be m1 or m2"); return; }

    if (strcasecmp(argv[2], "stop") == 0) {
        JogBus::set(m, JogKind::NONE, 0.0f);
        out().printf("m%u jog stopped\r\n", m + 1);
        return;
    }
    if (argc < 4) { out().println("missing value"); return; }
    float v = strtof(argv[3], nullptr);

    JogKind kind;
    if      (strcasecmp(argv[2], "vel")  == 0) kind = JogKind::VELOCITY;
    else if (strcasecmp(argv[2], "pos")  == 0) kind = JogKind::POSITION;
    else if (strcasecmp(argv[2], "duty") == 0) kind = JogKind::DUTY;
    else { out().println("kind must be vel, pos, duty, or stop"); return; }

    // Closed-loop jogs need feedback. The channels refuse them anyway; say so
    // here rather than leaving the operator watching a motionless motor.
    const MotorSettings& ms = Settings::d.motor[m];
    bool noEncoder = ms.encoderType == (uint8_t)EncoderType::NONE;
    bool isRoboclaw = ms.motorType == (uint8_t)MotorType::ROBOCLAW;
    if (noEncoder && kind == JogKind::POSITION) {
        out().printf("refused - m%u has no encoder, so there is no position to servo to\r\n", m + 1);
        return;
    }
    if (noEncoder && kind == JogKind::VELOCITY && isRoboclaw) {
        out().printf("refused - m%u is a roboclaw with no encoder: it closes its own\r\n", m + 1);
        out().println("          velocity loop, so a speed command would wind up to full");
        out().println("          output. Use 'jog duty' on this channel.");
        return;
    }

    JogBus::set(m, kind, v);
    out().printf("m%u jog %s %.2f\r\n", m + 1, argv[2], v);
    if (StateMachine::state() != SysState::MANUAL_LOCAL_OP) {
        out().println("note: jogs only act in MANUAL - type 'manual on'");
    }
}

// zero m1|m2 [deg] | clear     zero    (show both)
// Stores the AS5600 angle at which the axis reads 0 deg, so an axis with no
// endstop keeps its reference through a power cycle (Bts7960Channel::
// applyStoredZero). [deg] says what the CURRENT position should read, for a
// mechanism that cannot be parked exactly at zero. RAM only, like every other
// setting, until 'cfg save'.
void Console::cmdZero(int argc, char** argv) {
    Snapshot s = SharedState::read();
    if (argc < 2) {
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            if (Settings::d.zeroSet[m]) {
                out().printf("m%u: stored zero at AS5600 angle %ld | now angle %u, pos %.2f deg\r\n",
                              m + 1, (long)Settings::d.zeroRaw[m], s.motor[m].encRaw,
                              s.motor[m].posDeg);
            } else {
                out().printf("m%u: no stored zero - 0 deg is the power-up position (or home)\r\n", m + 1);
            }
        }
        out().println("usage: zero m1|m2 [deg]   (current position reads deg, default 0)");
        out().println("       zero m1|m2 clear");
        return;
    }

    uint8_t m;
    if      (strcasecmp(argv[1], "m1") == 0) m = 0;
    else if (strcasecmp(argv[1], "m2") == 0) m = 1;
    else { out().println("usage: zero m1|m2 [deg] | clear"); return; }

    if (argc >= 3 && strcasecmp(argv[2], "clear") == 0) {
        Settings::d.zeroSet[m] = 0;
        out().printf("m%u stored zero cleared - after 'cfg save' and a reboot, 0 deg is the\r\n"
                     "  power-up position again (position now is unchanged)\r\n", m + 1);
        return;
    }

    const MotorSettings& ms = Settings::d.motor[m];
    const MotorSnap& sn = s.motor[m];
    if (sn.backend != BACKEND_BTS7960 ||
        ms.encoderType != (uint8_t)EncoderType::AS5600) {
        out().printf("refused - m%u needs a bts7960 with an as5600: only an absolute encoder\r\n"
                     "  can remember a zero through a power cycle\r\n", m + 1);
        return;
    }
    if (StateMachine::state() != SysState::MANUAL_LOCAL_OP) {
        out().println("refused - moving the reference under a running axis is unsafe: 'manual on' first");
        return;
    }
    if (!sn.encHealthy || !sn.encPrimed) {
        out().printf("refused - m%u encoder is not reading (run 'enc')\r\n", m + 1);
        return;
    }

    float deg = 0.0f;
    if (argc >= 3) {
        char* end;
        deg = strtof(argv[2], &end);
        if (end == argv[2]) { out().println("usage: zero m1|m2 [deg] | clear"); return; }
    }

    // Same scale and sign the channel uses to turn counts into degrees.
    float cpd = ((float)ms.countsPerRev * ms.gearRatio) / 360.0f;
    if (cpd == 0.0f) cpd = 1.0f;
    float fb = ms.invert ? -1.0f : 1.0f;
    if (ms.encInvert) fb = -fb;
    const int32_t rev = As5600::kCountsPerRev;
    int32_t raw = ((int32_t)sn.encRaw - (int32_t)lroundf(deg * cpd * fb)) % rev;
    if (raw < 0) raw += rev;

    JogBus::set(m, JogKind::NONE, 0.0f);   // its target was in the old frame
    Settings::d.zeroRaw[m] = raw;
    Settings::d.zeroSet[m] = 1;
    JogBus::requestZero(m);
    delay(30);                             // a few control ticks to apply it

    out().printf("m%u zeroed: now reads %.2f deg (stored AS5600 angle %ld)\r\n",
                  m + 1, SharedState::read().motor[m].posDeg, (long)raw);
    out().println("  'cfg save' to keep it through a power cycle");

    float period = (float)rev / cpd;       // output deg per encoder turn
    if (ms.travelMaxDeg - ms.travelMinDeg >= period) {
        out().printf("  warning: travel %.0f..%.0f spans a full encoder turn (%.0f deg) - the\r\n"
                     "  AS5600 repeats every turn, so the boot position can be a turn out.\r\n"
                     "  A stored zero needs travel inside one turn; otherwise home this axis.\r\n",
                      ms.travelMinDeg, ms.travelMaxDeg, period);
    }
    if (ms.endstopType == (uint8_t)EndstopType::LIMIT_SWITCH) {
        out().printf("  note: m%u has a home switch - homing re-zeros on it and replaces this\r\n", m + 1);
    }
}

static const char* rcCmdName(uint8_t cmd) {
    switch (cmd) {
        case 16: return "read enc M1";   case 17: return "read enc M2";
        case 18: return "read spd M1";   case 19: return "read spd M2";
        case 20: return "reset encs";    case 21: return "read version";
        case 22: return "set enc M1";    case 23: return "set enc M2";
        case 24: return "read battery";
        case 28: return "set vel PID M1"; case 29: return "set vel PID M2";
        case 32: return "duty M1";       case 33: return "duty M2";
        case 35: return "speed M1";      case 36: return "speed M2";
        case 37: return "speed M1+M2";   case 90: return "read status";
        default: return "?";
    }
}

// The first few failed Roboclaw transactions since the bus started: where a
// boot-time error count comes from, and whether it is still happening.
static void printRoboclawFailLog() {
    out().print("     vel PID:");
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (Settings::d.motor[m].motorType != (uint8_t)MotorType::ROBOCLAW) continue;
        out().printf(" m%u %s", m + 1, RoboclawChannel::pidStateName(m));
        uint8_t w = RoboclawChannel::pidWrites(m);
        if (w) out().printf(" (%u write%s)", w, w == 1 ? "" : "s");
        out().print(" |");
    }
    out().println();

    const RoboClawDriver::FailRecord* r = nullptr;
    uint8_t n = RoboclawChannel::failLog(r);
    if (n == 0) { out().println("     first errors: none since boot"); return; }
    out().printf("     first %u error%s since boot (ms after the bus started):\r\n",
                 n, n == 1 ? "" : "s");
    for (uint8_t i = 0; i < n; i++) {
        out().printf("       +%-7lu %-15s %-11s rx %u",
                     (unsigned long)r[i].ms, rcCmdName(r[i].cmd),
                     RoboClawDriver::failKindName(r[i].kind), r[i].rx);
        if (r[i].kind == RoboClawDriver::FAIL_NAK) out().printf(" (got 0x%02x)", r[i].extra);
        else if (r[i].extra)                       out().printf(" (%u stale bytes drained)", r[i].extra);
        out().println();
    }
}

void Console::cmdMot() {
    static const char* kModeNames[] = {"STOP", "VEL", "POS", "DUTY", "COAST"};
    Snapshot s = SharedState::read();
    bool anyRoboclaw = false;
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        const MotorSnap& ms = s.motor[m];
        const char* mode = kModeNames[ms.mode < 5 ? ms.mode : 4];
        if (ms.backend == BACKEND_ROBOCLAW) {
            anyRoboclaw = true;
            out().printf("m%u: RC  %-5s target %8.2f | pos %8.2f deg | vel %7.2f dps | enc %ld | cmd %ld qpps\r\n",
                          m + 1, mode, ms.target, ms.posDeg, ms.velDps,
                          (long)ms.encCounts, (long)ms.cmdQpps);
        } else if (ms.backend == BACKEND_BTS7960) {
            out().printf("m%u: BTS %-5s target %8.2f | pos %8.2f deg | vel %7.2f dps | enc %ld | duty %6.1f%% | enc %s\r\n",
                          m + 1, mode, ms.target, ms.posDeg, ms.velDps,
                          (long)ms.encCounts, ms.outDutyPct,
                          ms.encHealthy ? "ok" : "FAULT");
            if (!ms.encHealthy) {
                out().printf("     enc fault: %s - run 'enc' for detail\r\n",
                              encErrorName((EncError)ms.encError));
            }
        } else {
            out().printf("m%u: unconfigured (cfg set m%u.type)\r\n", m + 1, m + 1);
        }
    }
    if (anyRoboclaw) {
        char ver[48];
        RoboclawChannel::getVersion(ver, sizeof(ver));
        out().printf("bus: %s | fw '%s' | tx errs %lu | rx bytes %lu",
                      s.rcBusOnline ? "online" : "OFFLINE (backoff probe 2 Hz)",
                      ver, (unsigned long)s.rcErrCount,
                      (unsigned long)RoboclawChannel::rxBytes());
        if (!s.rcBusOnline) {
            out().print(RoboclawChannel::rxBytes() == 0
                ? "\r\n     rx bytes 0: nothing is arriving - check the S1/S2 harness, or"
                  " that the Roboclaw is still in Packet Serial mode"
                : "\r\n     bytes arriving but transactions fail - suspect baud/address"
                  " mismatch or line noise");
        }
        if (s.rcStatusValid) out().printf(" | status 0x%08lx", (unsigned long)s.rcStatusReg);
        if (s.rcBattValid)   out().printf(" | batt %u.%02u V", s.rcBattMv / 1000, (s.rcBattMv % 1000) / 10);
        out().println();
        printRoboclawFailLog();
    }
}

// Encoder detail. The point of this command is that "ENCODER M1" alone cannot
// tell an operator whether to seat a connector, fix wiring, or move a magnet -
// three completely different jobs. The STATUS register is the fork: if it read
// back at all then the chip is alive and the wiring is good, so the problem is
// mechanical (the magnet). If it did not, the idle line levels say whether the
// bus is empty or being held low.
void Console::cmdEnc() {
    Snapshot s = SharedState::read();
    bool any = false;

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        const MotorSnap& ms = s.motor[m];
        if (ms.backend != BACKEND_BTS7960) continue;
        if (Settings::d.motor[m].encoderType != (uint8_t)EncoderType::AS5600) {
            out().printf("m%u: encoder type is '%s' - no AS5600 to report on\r\n",
                          m + 1,
                          kEncoderTypeNames[Settings::d.motor[m].encoderType < 3
                                            ? Settings::d.motor[m].encoderType : 0]);
            any = true;
            continue;
        }
        any = true;

        EncError err = (EncError)ms.encError;
        out().printf("m%u: AS5600 on I2C%u (SDA gpio%u, SCL gpio%u) @ %lu kHz, addr 0x%02X\r\n",
                      m + 1, m, Board::AS5600_SDA[m], Board::AS5600_SCL[m],
                      (unsigned long)(Board::AS5600_I2C_HZ / 1000), As5600::kAddr);
        out().printf("    state    : %s", ms.encHealthy ? "ok" : "FAULT");
        if (!ms.encHealthy) out().printf("  (%s)", encErrorName(err));
        out().println();
        out().printf("    samples  : %lu ok, %lu failed, %u failing in a row\r\n",
                      (unsigned long)ms.encOkCount, (unsigned long)ms.encFailCount,
                      ms.encFailRun);

        // Did the chip answer at all? This is the whole diagnosis in one line.
        if (ms.encStatusValid) {
            out().printf("    chip     : REPLIED - STATUS 0x%02X  MD=%u ML=%u MH=%u\r\n",
                          ms.encStatus,
                          (ms.encStatus & As5600::ST_MAGNET_DET)  ? 1 : 0,
                          (ms.encStatus & As5600::ST_MAGNET_LOW)  ? 1 : 0,
                          (ms.encStatus & As5600::ST_MAGNET_HIGH) ? 1 : 0);
            out().println("               (MD=magnet detected, ML=too weak/far, MH=too strong/close)");
            out().printf("    counts   : %ld (from zero) | pos %.2f deg\r\n",
                          (long)ms.encCounts, ms.posDeg);
        } else if (err == EncError::NOT_STARTED) {
            // No transaction was ever attempted, so there is no bus evidence
            // to report - claiming the chip was silent would be a lie.
            out().println("    chip     : NOT POLLED - this bus was never brought up");
        } else {
            out().println("    chip     : SILENT - no reply to a STATUS read");
            if (ms.encLinesSampled) {
                out().printf("    bus idle : SDA %s, SCL %s\r\n",
                              ms.encSdaHigh ? "HIGH (free)" : "LOW  (held!)",
                              ms.encSclHigh ? "HIGH (free)" : "LOW  (held!)");
                if (ms.encSdaHigh && ms.encSclHigh) {
                    out().println("               both lines free, so the bus is healthy and empty:");
                    out().println("               nothing is answering at 0x36 at all");
                } else {
                    out().println("               a held line means the pull-ups cannot release the bus:");
                    out().println("               short to ground, unpowered sensor, or wrong gpio");
                }
            }
        }

        out().printf("    -> %s\r\n", encErrorHint(err));
    }

    if (!any) {
        out().println("no BTS7960 motor is configured (cfg set m1.type bts7960)");
    }
}

static const char* animStateName(uint8_t s) {
    switch (s) {
        case ANIMCOM_STATE_STOP:     return "STOP";
        case ANIMCOM_STATE_RUN_AUTO: return "RUN";
        case ANIMCOM_STATE_MANUAL:   return "MANUAL(master)";
        default:                     return "?";
    }
}

// ---------------------------------------------------------------------------
// Animation debugging: what the program is doing and why it moved on.
// ---------------------------------------------------------------------------
static bool     g_animTrace   = false;
static uint32_t g_traceSeq    = 0;     // events already printed
static uint32_t g_tracePollMs = 0;
static Terminal* g_traceTerm  = &g_usb;  // the terminal that turned tracing on

static const AnimStep* progStep(uint8_t i) {
    const StationProgram* p = AnimationEngine::program();
    return (p && i < p->stepCount) ? &p->steps[i] : nullptr;
}

static const char* stepLabel(uint8_t i) {
    const AnimStep* st = progStep(i);
    return (st && st->label) ? st->label : "";
}

static void printEvent(const AnimEvent& e, uint8_t nSteps) {
    out().printf("[%8.2f s] ", e.atMs * 0.001f);
    switch (e.cause) {
    case StepEnd::START:
        out().printf("step %u/%u %-14s <- show started\r\n",
                      e.toStep + 1, nSteps, stepLabel(e.toStep));
        break;
    case StepEnd::STOPPED:
        out().printf("show stopped in step %u/%u %s after %.1f s\r\n",
                      e.fromStep + 1, nSteps, stepLabel(e.fromStep), e.heldMs * 0.001f);
        break;
    default:
        out().printf("step %u/%u %-14s <- step %u %s after %.1f s%s\r\n",
                      e.toStep + 1, nSteps, stepLabel(e.toStep),
                      e.fromStep + 1, stepEndName(e.cause), e.heldMs * 0.001f,
                      (e.cause == StepEnd::TIMEOUT)
                          ? "  (a commanded move never arrived)" : "");
        break;
    }
}

// What each channel is told to do in this step, on one line. A position
// move shows the speed it really gets: the step's (or traversevel), scaled
// by intensity, floored like the engine, then capped by maxvel.
static void printStepCommands(const AnimStep& st, uint8_t intensity) {
    out().print("commands  :");
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        out().printf(" m%u ", m + 1);
        switch (st.act[m]) {
            case AnimAct::POSITION: {
                const MotorSettings& ms = Settings::d.motor[m];
                float base  = (st.speed[m] > 0.0f) ? st.speed[m] : ms.traverseVelDps;
                float scale = st.fixedSpeed[m] ? 1.0f : intensity * 0.01f;
                float vel   = max(5.0f, base * scale);
                bool capped = ms.maxVelDps > 0.0f && vel > ms.maxVelDps;
                if (capped) vel = ms.maxVelDps;
                out().printf("pos %.1f deg @ %.0f deg/s%s", st.deg[m], vel,
                              capped ? " (maxvel cap)" : "");
                break;
            }
            case AnimAct::GAUGE: {
                const MotorSettings& ms = Settings::d.motor[m];
                float vel = (st.speed[m] > 0.0f) ? st.speed[m] : ms.traverseVelDps;
                if (ms.maxVelDps > 0.0f) vel = min(vel, ms.maxVelDps);
                out().printf("gauge %u%% of %.0f deg -> %.1f deg", min(intensity, (uint8_t)100),
                              st.deg[m],
                              AnimationEngine::gaugeTargetDeg(st, m, intensity, millis()));
                if (st.wobbleDeg[m] != 0.0f && st.wobbleMs > 0)
                    out().printf(" (live +-%.0f every ~%.1f s)", st.wobbleDeg[m], st.wobbleMs * 0.001f);
                out().printf(" @ %.0f deg/s", vel);
                break;
            }
            case AnimAct::VELOCITY: out().printf("vel %.1f deg/s", st.deg[m]);   break;
            case AnimAct::DUTY:     out().printf("duty %+.0f%%", st.deg[m]);     break;
            case AnimAct::STOP:     out().print("stop");                        break;
            default:                out().print("idle");                        break;
        }
        if (st.fixedSpeed[m]) out().print(" (fixed)");
        out().print(" |");
    }
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        if (st.servoAct[v] == ServoAct::MOVE) out().printf(" s%u %.0f deg", v + 3, st.servoDeg[v]);
        else                                  out().printf(" s%u hold", v + 3);
        if (v + 1 < Board::NUM_SERVOS) out().print(" |");
    }
    out().println();
}

// The step's end condition, with live progress toward it.
static void printStepWait(const AnimStep& st, const Snapshot& s) {
    const float tmoS = s.animStepTimeoutMs * 0.001f;
    if (st.durationMs == ANIM_FOREVER) {
        out().println("ends      : never (continuous motion)");
        return;
    }
    if (st.durationMs > 0) {
        out().printf("ends      : timer %.1f / %.1f s\r\n",
                      s.animStepElapsedMs * 0.001f, st.durationMs * 0.001f);
        return;
    }
    if (st.passMotor >= 1 && st.passMotor <= Board::NUM_MOTORS) {
        uint8_t m = st.passMotor - 1;
        out().printf("ends      : when m%u passes %.1f deg (now %.1f, heading to %.1f)"
                      " | timeout in %.1f s\r\n",
                      m + 1, st.passDeg, s.motor[m].posDeg, st.deg[m], tmoS);
        return;
    }
    out().printf("ends      : when every channel below arrives | timeout in %.1f s\r\n", tmoS);
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        if (st.act[m] != AnimAct::POSITION) continue;
        const MotorSettings& ms = Settings::d.motor[m];
        float target = constrain(st.deg[m], ms.travelMinDeg, ms.travelMaxDeg);
        if (ms.encoderType == (uint8_t)EncoderType::NONE) {
            out().printf("            m%u no encoder - not waited on\r\n", m + 1);
            continue;
        }
        bool at = fabsf(s.motor[m].posDeg - target) <= AnimationEngine::kArriveTolDeg;
        out().printf("            m%u %8.1f -> %8.1f deg  %s%s\r\n", m + 1,
                      s.motor[m].posDeg, target, at ? "arrived" : "waiting",
                      (target != st.deg[m]) ? "  (clamped to travel limits)" : "");
    }
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        if (st.servoAct[v] != ServoAct::MOVE) continue;
        bool at = fabsf(s.servoActual[v] - s.servoTarget[v]) < 0.5f;
        out().printf("            s%u %8.1f -> %8.1f deg  %s\r\n", v + 3,
                      s.servoActual[v], s.servoTarget[v], at ? "arrived" : "waiting");
    }
}

void Console::pollAnimTrace(bool usbConnected) {
    if (!g_animTrace) return;
    if (g_traceTerm == &g_usb && !usbConnected) return;
    uint32_t now = millis();
    if (now - g_tracePollMs < 20) return;          // the snapshot is 200 Hz anyway
    g_tracePollMs = now;

    Snapshot s = SharedState::read();
    if (s.animEventSeq == g_traceSeq) return;

    g_term = g_traceTerm;
    out().print("\r\x1b[K");                      // clear the prompt line
    uint32_t pending = s.animEventSeq - g_traceSeq;
    if (pending > ANIM_LOG_LEN) {
        out().printf("(%lu step changes missed)\r\n",
                      (unsigned long)(pending - ANIM_LOG_LEN));
        g_traceSeq = s.animEventSeq - ANIM_LOG_LEN;
    }
    for (; g_traceSeq != s.animEventSeq; g_traceSeq++) {
        printEvent(s.animEvents[g_traceSeq % ANIM_LOG_LEN], s.animSteps);
    }
    printPrompt();                                 // restore anything typed
    if (g_term->echo) {
        for (uint8_t i = 0; i < g_term->len; i++) out().print(g_term->line[i]);
    }
    g_term = &g_usb;
}

void Console::cmdAnim(int argc, char** argv) {
    if (argc >= 3 && strcasecmp(argv[1], "trace") == 0) {
        g_animTrace = (strcasecmp(argv[2], "on") == 0);
        g_traceTerm = g_term;
        g_traceSeq  = SharedState::read().animEventSeq;   // only new changes
        out().println(g_animTrace
            ? "anim trace on - every step change prints here; 'anim trace off' to stop"
            : "anim trace off");
        return;
    }
    if (argc >= 2) { out().println("usage: anim  |  anim trace on|off"); return; }

    Snapshot s = SharedState::read();
    // System state first: nothing below matters if the machine is not in an
    // operating state, and that is the usual reason for "no motion".
    out().printf("state     : %s", sysStateName(s.state));
    if (s.state == SysState::FAULT) {
        out().print("  <- ");
        printFaultNames(s.faultsActive ? s.faultsActive : s.faultsLatched);
        out().print(s.faultsActive ? " (active) - fix, then 'fault ack'"
                                    : " (cleared) - 'fault ack' to resume");
    }
    out().println();
    out().printf("station   : %u (%s)\r\n", Settings::activeStationId(),
                  AnimationEngine::programName());
    if (!AnimationEngine::hasProgram()) {
        out().println("            no program for this station id - motors stay idle");
        out().print("            defined stations:");
        for (uint8_t i = 0; i < stations_count(); i++) {
            const StationProgram* p = stations_at(i);
            out().printf(" %u=%s", p->stationId, p->name);
        }
        out().println();
    } else if (!s.animStepRunning) {
        out().printf("program   : not running - starts at step 1/%u %s when the show runs\r\n",
                      s.animSteps, stepLabel(0));
    } else if (const AnimStep* st = progStep(s.animStep)) {
        out().printf("step      : %u/%u %s - %.1f s in\r\n", s.animStep + 1,
                      s.animSteps, stepLabel(s.animStep), s.animStepElapsedMs * 0.001f);
        printStepCommands(*st, s.animEffIntensity);
        printStepWait(*st, s);
    }
    out().printf("show      : %s intensity %u%%", animStateName(s.animState), s.animIntensity);
    if (s.animEffIntensity != s.animIntensity)
        out().printf(" -> plays at %u%%", s.animEffIntensity);
    out().printf("%s\r\n",
                  AnimComSlave::controlSimulated()
                      ? "  [bench override - 'sim anim off' to release]" : "");
    out().printf("autorun   : %s (master silent -> %s)\r\n",
                  Settings::d.autoRun ? "on" : "off",
                  Settings::d.autoRun ? "perform locally"
                                      : "stay as last commanded");
    out().printf("link      : %s%s | rx %lu frames, crc errs %lu, seq gaps %lu\r\n",
                  s.linkOnline ? "ONLINE" : "offline (running locally)",
                  AnimComSlave::linkSimulated() ? " [simulated]" : "",
                  (unsigned long)s.animRxFrames,
                  (unsigned long)s.animCrcErrors,
                  (unsigned long)s.animSeqGaps);
    if (s.reportCount) {
        out().printf("events    : %lu for the controller, last id %u, %.1f s ago\r\n",
                      (unsigned long)s.reportCount, s.reportId, (millis() - s.reportMs) * 0.001f);
    }
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        out().printf("servo %u   : target %.1f deg, at %.1f deg\r\n",
                      v + 3, s.servoTarget[v], s.servoActual[v]);
    }

    // Recent history, oldest first - enough to see the last cycle or two.
    uint32_t n = min(s.animEventSeq, (uint32_t)ANIM_LOG_LEN);
    if (n == 0) return;
    out().printf("recent    : (live with 'anim trace on')\r\n");
    for (uint32_t q = s.animEventSeq - n; q != s.animEventSeq; q++) {
        out().print("  ");
        printEvent(s.animEvents[q % ANIM_LOG_LEN], s.animSteps);
    }
}

void Console::cmdSim(int argc, char** argv) {
    if (argc >= 3 && strcasecmp(argv[1], "link") == 0) {
        bool on = (strcasecmp(argv[2], "on") == 0);
        AnimComSlave::simulateLink(on);
        out().printf("sim: master link forced %s\r\n", on ? "ONLINE" : "off (real link only)");
        return;
    }
    if (argc >= 3 && strcasecmp(argv[1], "anim") == 0) {
        uint8_t intensity = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 100;
        if (strcasecmp(argv[2], "off") == 0) {
            AnimComSlave::releaseControl();
            out().println("sim: released - the master's own show commands apply again");
            return;
        }
        if      (strcasecmp(argv[2], "run")  == 0) { AnimComSlave::simulateControl(ANIMCOM_STATE_RUN_AUTO, 0, intensity); out().printf("sim: RUN at %u%%\r\n", intensity); }
        else if (strcasecmp(argv[2], "stop") == 0) { AnimComSlave::simulateControl(ANIMCOM_STATE_STOP, 0, intensity);     out().println("sim: STOP"); }
        else { out().println("usage: sim anim run|stop|off [intensity]"); return; }

        // The show state only produces motion from an operating state - say
        // so rather than letting the operator watch a motionless motor.
        SysState st = StateMachine::state();
        if (st != SysState::ONLINE_REMOTE_OP && st != SysState::OFFLINE_LOCAL_OP) {
            out().printf("note: state is %s - no motion until it reaches REMOTE/LOCAL%s\r\n",
                          sysStateName(st),
                          (st == SysState::FAULT) ? " (try 'fault ack')" : "");
        }
        return;
    }
    out().println("usage: sim link on|off          force the master link online for bench tests");
    out().println("       sim anim run|stop [pct]  inject a show command (overrides the master)");
    out().println("       sim anim off             release the override back to the master");
}

void Console::cmdPreset(int argc, char** argv) {
    if (argc < 2) {
        out().println("available motor profiles:");
        for (uint8_t i = 0; i < motorProfiles_count(); i++) {
            const MotorProfile* p = motorProfiles_at(i);
            out().printf("  %-16s %s\r\n", p->name, p->summary);
        }
        out().println("usage: preset <name> m1|m2      (RAM only - 'cfg save' to persist)");
        return;
    }
    if (argc < 3) { out().println("usage: preset <name> m1|m2"); return; }

    const MotorProfile* p = motorProfiles_find(argv[1]);
    if (!p) { out().printf("unknown profile '%s' - type 'preset' to list\r\n", argv[1]); return; }

    uint8_t m;
    if      (strcasecmp(argv[2], "m1") == 0) m = 0;
    else if (strcasecmp(argv[2], "m2") == 0) m = 1;
    else { out().println("motor must be m1 or m2"); return; }

    // Refuse while something could be driving the motor: a profile swap
    // changes counts-per-degree and travel limits under a live control loop.
    Snapshot snap = SharedState::read();
    if (StateMachine::state() == SysState::MANUAL_LOCAL_OP) {
        out().println("refused - leave manual mode first ('manual off')");
        return;
    }
    if (snap.animState == ANIMCOM_STATE_RUN_AUTO) {
        out().println("refused - the animation is running ('sim anim stop')");
        return;
    }

    Settings::d.motor[m] = p->settings;
    out().printf("m%u loaded from profile '%s'\r\n", m + 1, p->name);
    out().printf("  %s\r\n", p->summary);
    out().println("  review with 'cfg show m<n>', then 'cfg save' to persist");
    out().printf("  homeonstart is off - turn it on once m%u polarity and switch are verified\r\n",
                  m + 1);
}

void Console::cmdEstop(int argc, char** argv) {
    (void)argc; (void)argv;
    // Read-only since Phase 2: the state machine drives this line every tick.
    // To see it change, walk the states (fault raise/ack, manual, sim link).
    out().printf("E-stop line: %s (owned by state machine, state %s)\r\n",
                  EstopOutput::halted() ? "HALT" : "PERMIT",
                  sysStateName(StateMachine::state()));
}
