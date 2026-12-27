// =============================================================================
//  main.cpp — Quad Motor Controller firmware (clean rewrite)
//
//  Phase 3: Roboclaw motor channels — velocity/position control through the
//  MotorChannel seam, bus fault supervision, debounced endstops, console jog.
//  Architecture: docs/software_architecture_plan.md
//    core 0 (setup/loop)   — console, UI, comms
//    core 1 (setup1/loop1) — 200 Hz control loop
// =============================================================================
#include <Arduino.h>
#include "FwVersion.h"      // generated: FW_GIT_DESC
#include "animation/AnimationEngine.h"
#include "board/Board.h"
#include "comms/AnimComProtocol.h"
#include "comms/AnimComSlave.h"
#include "comms/Console.h"
#include "comms/RemoteUpdate.h"
#include "drivers/Endstop.h"
#include "drivers/EstopOutput.h"
#include "motion/Bts7960Channel.h"
#include "motion/Homing.h"
#include "motion/MotorChannel.h"
#include "motion/RoboclawChannel.h"
#include "motion/ServoChannel.h"
#include "system/AnimBus.h"
#include "system/FaultRestart.h"
#include "system/Faults.h"
#include "system/JogBus.h"
#include "system/ResetReason.h"
#include "system/LocalControl.h"
#include "system/Settings.h"
#include "system/SharedState.h"
#include "system/StateMachine.h"
#include "system/States.h"
#include "system/Watchdog.h"
#include "ui/Ui.h"

static constexpr const char* kFirmwareName    = "Quad Motor Controller";
// Release number by hand; the git commit (and "-dirty" for uncommitted
// changes) is stamped in at build time by scripts/git_version.py.
static constexpr const char* kFirmwareVersion = "2.1.0+" FW_GIT_DESC;

// Channel objects live statically; g_motor[] holds whichever backend the NVM
// personality selects (nullptr = not yet supported, e.g. BTS until Phase 5).
// Both backends are constructed statically; g_motor[] points at whichever
// one this board's NVM personality selects, per plan D1/D2.
static RoboclawChannel g_rcChannel0(0);
static RoboclawChannel g_rcChannel1(1);
static Bts7960Channel  g_btsChannel0(0);
static Bts7960Channel  g_btsChannel1(1);
static MotorChannel*   g_motor[Board::NUM_MOTORS] = {nullptr, nullptr};
static uint8_t         g_backend[Board::NUM_MOTORS] = {BACKEND_NONE, BACKEND_NONE};
static Endstop         g_endstop[Board::NUM_MOTORS];
static ServoChannel    g_servo[Board::NUM_SERVOS];
static uint8_t         g_effIntensity = 100;   // what the program last played at
bool                   g_boardRefused[Board::NUM_MOTORS] = {false, false};  // roboclaw on a board without one
static bool            g_offlinePlaying = false; // playing the master-silent show
static uint32_t        g_offlineSinceMs = 0;     // ...since this tick

// setup() and setup1() run CONCURRENTLY on this core. Core 1 must not touch
// Settings or the mutexes until core 0 has initialized them.
static volatile bool g_core0Ready = false;

static uint32_t g_loopOverruns = 0;

// Longest setup() may take before the watchdog resets the board. The RP2040's
// limit is ~8.3 s; setup() normally takes well under a second.
static constexpr uint32_t kBootWatchdogMs = 8000;

// =============================================================================
//  Core 0 — console / UI / comms
// =============================================================================
void setup() {
    // Why this boot happened. FIRST: arming the watchdog below overwrites the
    // marker that tells a watchdog timeout from a deliberate reboot. Each
    // mark() after it leaves a breadcrumb that survives a watchdog reset.
    ResetReason::capture();

    // Identify the carrier board before anything drives its pins: the probe
    // reads GPIO28, which on the Quad RC V2 is the Roboclaw E-stop line.
    ResetReason::mark(BootStage::BOARD);
    Board::probe();

    // Safe state FIRST: E-stop line at halt level, RS485 receive-only.
    EstopOutput::begin();
    // Quad RC V2: lift the Roboclaw TX line out of the reset-time break (the
    // pad pulls it low) right away rather than when core 1 opens the UART.
    // Not on a Quad V1, where GPIO8 is an endstop input and is never driven.
    if (Board::detected() == Board::BoardModel::QUAD_RC_V2) {
        RoboClawDriver::holdIdle(Board::ROBOCLAW_TX);
    }
    pinMode(Board::RS485_DE, OUTPUT);
    digitalWrite(Board::RS485_DE, LOW);
    pinMode(Board::STATUS_LED, OUTPUT);

    // Arm a long watchdog before any bring-up that could hang on a cold or
    // sagging supply (flash, TFT, UARTs). Nothing feeds it during setup(), so
    // a bring-up that never finishes resets the board and tries again; it is
    // re-armed at the normal timeout once setup() is done.
    Watchdog::begin(kBootWatchdogMs);

    ResetReason::mark(BootStage::CORE_INIT);
    FaultRestart::begin();   // why the last boot ended, if a fault restarted it
    SharedState::begin();
    JogBus::begin();
    AnimBus::begin();
    ResetReason::mark(BootStage::SETTINGS);
    Settings::begin();
    Board::resolve(Settings::d.boardModel);   // fixed for this boot
    ResetReason::mark(BootStage::CONSOLE);
    Serial.begin(115200);
    Console::begin(kFirmwareName, kFirmwareVersion);
    ResetReason::mark(BootStage::REMOTE_UPDATE);
    RemoteUpdate::begin(kFirmwareName);
    ResetReason::mark(BootStage::ANIMCOM);
    AnimComSlave::begin();
    ResetReason::mark(BootStage::LOCAL_UI);
    Ui::begin();

    ResetReason::mark(BootStage::CORE1_START);   // core 1 marks RUNNING on its first tick
    g_core0Ready = true;   // release core 1

    // Re-armed at the normal timeout now bring-up is done; the early arm
    // above covers a bring-up that hangs.
    Watchdog::begin();
}

void loop() {
    Watchdog::service();
    AnimComSlave::poll();
    Console::poll();
    Ui::poll();
    FaultRestart::poll();    // FAULT for 3 s -> reboot
    digitalWrite(Board::STATUS_LED, (millis() / 500) & 1);   // 1 Hz heartbeat
    delay(1);
}

// =============================================================================
//  Core 1 — control loop, fixed rate
// =============================================================================
void setup1() {
    // Wait for core 0: Settings loaded, mutexes initialized. Without this,
    // beginBus() reads a zeroed rcAddr and every packet goes to address 0x00.
    while (!g_core0Ready) delay(1);

    // Construct the board personality from NVM (plan D1/D2).
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        g_endstop[m].begin(Board::endstopPin(m));
        MotorType type = (MotorType)Settings::d.motor[m].motorType;
        if (type == MotorType::ROBOCLAW && !Board::hasRoboclaw()) {
            // A Roboclaw channel on a board with no Roboclaw (e.g. a config
            // restored onto a Quad V1 board): leave it unfitted. Its UART pins
            // are endstop inputs there and must never be driven.
            g_boardRefused[m] = true;
            type = MotorType::NONE;
        }
        switch (type) {
        case MotorType::ROBOCLAW:
            g_motor[m]   = (m == 0) ? (MotorChannel*)&g_rcChannel0
                                    : (MotorChannel*)&g_rcChannel1;
            g_backend[m] = BACKEND_ROBOCLAW;
            break;
        case MotorType::BTS7960:
            g_motor[m]   = (m == 0) ? (MotorChannel*)&g_btsChannel0
                                    : (MotorChannel*)&g_btsChannel1;
            g_backend[m] = BACKEND_BTS7960;
            break;
        default:                      // NONE - channel not fitted
            g_motor[m]   = nullptr;
            g_backend[m] = BACKEND_NONE;
            break;
        }
        if (g_motor[m]) g_motor[m]->begin();
    }
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        g_servo[v].begin(v, Board::SERVO[v]);
    }

    RoboclawChannel::beginBus();
    Homing::init(g_motor, g_endstop);
    AnimationEngine::begin();
    StateMachine::begin();
}

// --- unexpected endstop strike on a homed axis ------------------------------
static bool     g_endstopHitSeen[Board::NUM_MOTORS] = {false, false};
static uint16_t g_endstopHits[Board::NUM_MOTORS] = {0, 0};
static uint32_t g_rehomeWindowMs = 0;
static uint8_t  g_rehomeCount = 0;

// Repeated strikes in a short window mean re-homing is not curing the cause
// (a stuck or chattering switch, a mechanism fouling its own limit), so stop
// asking and hand it to an operator rather than re-homing forever.
static constexpr uint32_t kRehomeWindowMs   = 60000;
static constexpr uint8_t  kRehomeMaxPerWindow = 3;

static void handleUnexpectedEndstop(uint8_t m, uint32_t nowMs) {
    // Resting on the switch is expected here, so it is not a strike: the
    // encoder keeps its reference and the interlock below lets the axis
    // drive back off.
    if ((EndstopHitPolicy)Settings::d.endstopHitPolicy == EndstopHitPolicy::REST) return;

    if (g_endstopHits[m] < 0xFFFF) g_endstopHits[m]++;

    switch ((EndstopHitPolicy)Settings::d.endstopHitPolicy) {
    case EndstopHitPolicy::FAULT:
        Faults::raise((FaultBit)(FAULT_ENDSTOP_HIT_M1 + m));
        break;

    case EndstopHitPolicy::WARN:
        break;   // counted only; the show continues on the old reference

    case EndstopHitPolicy::REHOME:
    default:
        if (nowMs - g_rehomeWindowMs > kRehomeWindowMs) {
            g_rehomeWindowMs = nowMs;
            g_rehomeCount = 0;
        }
        if (++g_rehomeCount > kRehomeMaxPerWindow) {
            Faults::raise((FaultBit)(FAULT_ENDSTOP_HIT_M1 + m));
        } else {
            StateMachine::requestHome();
        }
        break;
    }
}

// Idle policy when nothing actively commands speed/position: per-motor NVM
// choice between fully free (coast, default) and servo-holding zero velocity
// (hold - for axes that must not backdrive, e.g. gravity-loaded lifts).
static void applyIdle(MotorChannel* ch, uint8_t m) {
    if (Settings::d.motor[m].idleHold) ch->stop();
    else                               ch->coast();
}

static void applyStateToChannels(SysState state, float dt, uint32_t nowMs,
                                 const AnimShowState& show) {
    // Set for each motor something actively commanded this tick; the rest
    // fall back to the configured idle policy.
    bool driven[Board::NUM_MOTORS] = {false, false};

    // A program load in progress: LittleFS writes park this core, so no
    // motor may be left under closed-loop control. Coast them all, as in
    // FAULT, until the station reboots into the new image or the load is
    // abandoned (RemoteUpdate).
    if (RemoteUpdate::holding()) state = SysState::FAULT;

    switch (state) {

    case SysState::MANUAL_LOCAL_OP:
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            MotorChannel* ch = g_motor[m];
            if (!ch) continue;
            // 'zero' re-references the axis; the console has already
            // dropped this motor's jog, whose target was in the old frame.
            if (JogBus::takeZero(m) && g_backend[m] == BACKEND_BTS7960) {
                Bts7960Channel* bc = (m == 0) ? &g_btsChannel0 : &g_btsChannel1;
                ch->stop();
                bc->applyStoredZero();
            }
            JogRequest jr = JogBus::get(m);
            switch (jr.kind) {
                case JogKind::VELOCITY: ch->setVelocity(jr.value); driven[m] = true; break;
                case JogKind::POSITION: ch->setPosition(jr.value); driven[m] = true; break;
                case JogKind::DUTY:     ch->setDutyPct(jr.value);  driven[m] = true; break;
                default: break;
            }
        }
        for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
            if (JogBus::servoActive(v)) g_servo[v].setTarget(JogBus::servoDeg(v));
        }
        break;

    case SysState::HOME:
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            driven[m] = Homing::driving(m);   // Homing::update() commands these
        }
        for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) g_servo[v].goStartup();
        break;

    case SysState::ONLINE_REMOTE_OP:
    case SysState::OFFLINE_LOCAL_OP: {
        AnimShowState eff = show;
        const StationProgram* prog = AnimationEngine::program();
        if (prog && prog->local && !AnimComSlave::controlSimulated()) {
            // Stand-alone station: the knob is the show controller, whatever
            // the master link is doing. Stopped hands the motor to its idle
            // policy (hold = ramp down at accel); running plays the program
            // at the knob's speed as a fraction of the program's max.
            g_offlinePlaying = false;
            eff.state = LocalControl::running() ? ANIMCOM_STATE_RUN_AUTO : ANIMCOM_STATE_STOP;
            float frac = LocalControl::rpm() / prog->local->maxRpm;
            eff.intensity = (uint8_t)constrain(lroundf(frac * 100.0f), 0L, 100L);
        } else if (state == SysState::OFFLINE_LOCAL_OP && Settings::d.autoRun &&
            !AnimComSlave::controlSimulated()) {
            // Master silent and this station is configured to carry on
            // (plan D4): perform locally at the program's default intensity,
            // or its offline cycle if it has one (restarted each time the
            // link drops). With autorun off we leave the last commanded show
            // state alone, so a bench board stays still until something asks
            // it to run. A bench 'sim anim' override stands in for the
            // master, so its state and intensity are played as given.
            if (!g_offlinePlaying) { g_offlinePlaying = true; g_offlineSinceMs = nowMs; }
            eff.state     = ANIMCOM_STATE_RUN_AUTO;
            eff.intensity = AnimationEngine::offlineIntensity(nowMs - g_offlineSinceMs);
        } else {
            g_offlinePlaying = false;
            // The master's own show value: lift it onto the program's floor
            // (StationProgram::minIntensity). A bench 'sim anim' is the real
            // scale, so it is left alone.
            if (prog && prog->minIntensity && !AnimComSlave::controlSimulated() &&
                eff.intensity <= 100) {
                eff.intensity = (uint8_t)(prog->minIntensity +
                    ((100 - prog->minIntensity) * eff.intensity + 50) / 100);
            }
        }
        g_effIntensity = eff.intensity;
        AnimationEngine::update(dt, nowMs, eff, g_motor, g_servo, driven);

        // A homed axis should never touch its switch again: zero sits
        // homeoffset degrees clear of it, so a trip means the mechanism ran
        // past its known range and the position reference is suspect.
        //
        // Only meaningful once homed. An axis that was never homed has no
        // reference to have lost, and may legitimately be parked on its
        // switch at power-up; faulting there would strand the board with no
        // way to move off, since the interlock also refuses motion into it.
        //
        // Edge-triggered: act once per strike, not every tick while held.
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            bool hit = Settings::d.motor[m].endstopType == (uint8_t)EndstopType::LIMIT_SWITCH &&
                       Homing::homed(m) && g_endstop[m].tripped();
            if (!hit) { g_endstopHitSeen[m] = false; continue; }
            if (g_endstopHitSeen[m]) continue;
            g_endstopHitSeen[m] = true;
            handleUnexpectedEndstop(m, nowMs);
        }
        break;
    }

    case SysState::BOOT:
    case SysState::FAULT:
    default:
        for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
            if (g_motor[m]) g_motor[m]->coast();
            driven[m] = true;            // coast is the command here
        }
        break;
    }

    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        MotorChannel* ch = g_motor[m];
        if (!ch) continue;
        if (!driven[m]) applyIdle(ch, m);

        // Endstop interlock, applied after every policy layer has had its
        // say and before the channel computes output: while the switch is
        // made, motion further into it is refused. The homing switch sits
        // at the homedir end, so that is the blocked direction.
        const MotorSettings& ms = Settings::d.motor[m];
        float block = 0.0f;
        if (ms.endstopType == (uint8_t)EndstopType::LIMIT_SWITCH &&
            g_endstop[m].tripped()) {
            block = (ms.homeDir == (uint8_t)HomeDir::CCW) ? -1.0f : 1.0f;
        }
        ch->blockDirection(block);

        ch->update(dt);
    }
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) g_servo[v].update(dt);
}

void loop1() {
    static uint32_t nextTickUs = 0;
    static uint32_t tick = 0;
    static uint32_t loopMaxUs = 0;
    static SysState prevState = SysState::BOOT;

    // Fixed-rate scheduler: run one tick every CONTROL_PERIOD_MS.
    uint32_t nowUs = micros();
    if (nextTickUs == 0) nextTickUs = nowUs;
    if ((int32_t)(nowUs - nextTickUs) < 0) return;
    nextTickUs += Board::CONTROL_PERIOD_MS * 1000;
    if ((int32_t)(nowUs - nextTickUs) > 0) {
        // Fell more than a whole period behind. A deliberate flash write
        // (cfg save) is expected to stall us - resync without complaint.
        nextTickUs = nowUs + Board::CONTROL_PERIOD_MS * 1000;
        if (!Settings::consumeFlashStall() && tick > 0) {
            g_loopOverruns++;
            Faults::raise(FAULT_LOOP_OVERRUN);
        }
    }
    tick++;
    Watchdog::controlTick();       // proof of life for core 0's watchdog feed
    if (tick == 1) ResetReason::mark(BootStage::RUNNING);   // bring-up finished
    const float dt = Board::CONTROL_PERIOD_MS / 1000.0f;

    // --- tick body ----------------------------------------------------------
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) g_endstop[m].update();

    uint32_t nowMs = millis();
    AnimShowState show = AnimBus::read();
    StateMachine::setLink(show.linkOnline);
    StateMachine::update(nowMs);
    SysState state = StateMachine::state();
    if (state != SysState::MANUAL_LOCAL_OP && prevState == SysState::MANUAL_LOCAL_OP) {
        JogBus::clearAll();   // stale jogs must not fire on re-entry
    }
    // Entering an operating state restarts the show from the top; leaving one
    // (manual, fault) stops it there, since the engine is no longer updated
    // and would otherwise still report a step running - which RemoteUpdate
    // reads as a show in progress and refuses a program load.
    const bool operating     = state == SysState::ONLINE_REMOTE_OP || state == SysState::OFFLINE_LOCAL_OP;
    const bool wasOperating  = prevState == SysState::ONLINE_REMOTE_OP || prevState == SysState::OFFLINE_LOCAL_OP;
    if (operating != wasOperating) AnimationEngine::reset();
    prevState = state;

    if (state == SysState::HOME) Homing::update(dt);
    applyStateToChannels(state, dt, nowMs, show);
    RoboclawChannel::serviceBus(tick);

    // --- publish ------------------------------------------------------------
    Snapshot s = {};
    s.tick          = tick;
    s.state         = state;
    s.faultsActive  = Faults::active();
    s.faultsLatched = Faults::latched();
    s.estopHalted   = EstopOutput::halted();
    s.linkOnline    = StateMachine::linkOnline();
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) {
        s.endstopTripped[m] = g_endstop[m].tripped();
        s.homePhase[m] = (uint8_t)Homing::phase(m);
        s.homed[m]     = Homing::homed(m);
        s.endstopHits[m] = g_endstopHits[m];
        s.homeEligible[m] =
            Settings::d.motor[m].homeOnStart &&
            Settings::d.motor[m].endstopType == (uint8_t)EndstopType::LIMIT_SWITCH;
        MotorChannel* ch = g_motor[m];
        if (!ch) continue;
        MotorSnap& msn = s.motor[m];
        msn.backend = g_backend[m];
        msn.mode    = (uint8_t)ch->mode();
        msn.posDeg  = ch->positionDeg();
        msn.velDps  = ch->velocityDps();
        msn.target  = ch->target();
        const FollowMonitor* fm = nullptr;
        if (g_backend[m] == BACKEND_ROBOCLAW) {
            RoboclawChannel* rcc = (m == 0) ? &g_rcChannel0 : &g_rcChannel1;
            msn.encCounts = rcc->encCounts();
            msn.cmdQpps   = rcc->cmdQpps();
            msn.encHealthy = true;
            fm = &rcc->follow();
        } else {
            Bts7960Channel* bc = (m == 0) ? &g_btsChannel0 : &g_btsChannel1;
            msn.encCounts  = bc->encCounts();
            msn.outDutyPct = bc->outDutyPct();
            msn.encHealthy = bc->encoderHealthy();
            const As5600& enc = bc->encoder();
            msn.encError       = (uint8_t)enc.lastError();
            msn.encStatus      = enc.status();
            msn.encStatusValid = enc.statusValid();
            msn.encLinesSampled = enc.linesSampled();
            msn.encSdaHigh     = enc.sdaHigh();
            msn.encSclHigh     = enc.sclHigh();
            msn.encOkCount     = enc.okCount();
            msn.encFailCount   = enc.failCount();
            msn.encFailRun     = bc->encFailRun();
            msn.encRaw         = enc.rawAngle();
            msn.encPrimed      = enc.primed();
            fm = &bc->follow();
        }
        msn.followTrip    = (uint8_t)fm->trip();
        msn.followCmdDps  = fm->tripCmdDps();
        msn.followMeasDps = fm->tripMeasDps();
    }
    for (uint8_t v = 0; v < Board::NUM_SERVOS; v++) {
        s.servoTarget[v] = g_servo[v].target();
        s.servoActual[v] = g_servo[v].actual();
        s.servoFitted[v] = g_servo[v].attached();
    }
    s.homingRunning = Homing::running();
    s.animState     = show.state;
    s.animIntensity = show.intensity;
    s.animEffIntensity = g_effIntensity;
    s.animStep      = AnimationEngine::stepIndex();
    s.animSteps     = AnimationEngine::stepCount();
    s.animStepRunning   = AnimationEngine::stepRunning();
    s.animStepElapsedMs = nowMs - AnimationEngine::stepStartMs();
    s.animStepTimeoutMs = (int32_t)(AnimationEngine::stepDeadlineMs() - nowMs);
    s.animEventSeq      = AnimationEngine::eventSeq();
    for (uint8_t i = 0; i < ANIM_LOG_LEN; i++) s.animEvents[i] = AnimationEngine::event(i);
    s.reportCount   = AnimationEngine::reportCount();
    s.reportId      = AnimationEngine::reportId();
    s.reportMs      = AnimationEngine::reportMs();
    s.animRxFrames  = show.rxFrames;
    s.animCrcErrors = show.crcErrors;
    s.animSeqGaps   = show.seqGaps;

    s.rcBusOnline = RoboclawChannel::busOnline();
    s.rcStatusReg = RoboclawChannel::statusReg(s.rcStatusValid);
    s.rcLastErrStatus = RoboclawChannel::lastErrStatus();
    s.rcBattMv    = RoboclawChannel::battMv(s.rcBattValid);
    s.rcErrCount  = RoboclawChannel::errCount();

    uint32_t bodyUs = micros() - nowUs;
    if (bodyUs > loopMaxUs) loopMaxUs = bodyUs;
    s.loopMaxUs = loopMaxUs;
    s.loopOverruns = g_loopOverruns;
    SharedState::publish(s);
}
