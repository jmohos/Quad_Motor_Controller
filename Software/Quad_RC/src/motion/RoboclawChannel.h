#pragma once
// =============================================================================
//  RoboclawChannel.h - MotorChannel backend for the Roboclaw configuration
//
//  Both channels share ONE packet-serial bus, so bus traffic is scheduled
//  centrally: serviceBus() runs one transaction per control tick, rotating
//  through drive commands, encoder/speed reads, and (decimated) status and
//  battery reads. The Roboclaw holds its last speed command, so a ~25 Hz
//  per-motor command rate is ample.
//
//  Control split (plan D2): Roboclaw closes the velocity loop in hardware
//  from its quadrature encoders; this class runs the position outer loop on
//  the Pico and feeds the result to the Roboclaw as QPPS.
//
//  Fault supervision (owned here):
//    FAULT_RC_COMM   - 5 consecutive failed transactions; enters a 0.5 s
//                      probe backoff so timeouts don't starve the tick;
//                      cleared (active bit) when the bus answers again.
//    FAULT_RC_STATUS - error bits in the Roboclaw status register
//    FAULT_RC_ESTOP  - Roboclaw reports its E-stop input active
// =============================================================================
#include "FollowMonitor.h"
#include "MotorChannel.h"
#include "Pid.h"
#include "../board/Board.h"
#include "../drivers/RoboClawDriver.h"

class RoboclawChannel : public MotorChannel {
public:
    explicit RoboclawChannel(uint8_t motorIdx);

    bool begin() override;
    void update(float dt) override;

    void setVelocity(float dps) override;
    void setPosition(float deg) override;
    void setDutyPct(float pct) override;
    void setTraverseSpeed(float dps) override { _traverseOverride = max(0.0f, dps); }
    void blockDirection(float sign) override  { _blockSign = sign; }
    void stop() override;
    void coast() override;

    void  zeroHere(float deg) override;
    float positionDeg() const override { return _posDeg; }
    float velocityDps() const override { return _velDps; }
    float target() const override      { return _target; }
    ChannelMode mode() const override  { return _mode; }

    // A Roboclaw closes its velocity loop on its own encoder. With none
    // fitted, any closed-loop command gives it an error it can never reduce,
    // so it winds up to full output - and the runaway detector is blind
    // because there is nothing to measure. Such a channel is duty-only.
    bool closedLoopOk() const;

    int32_t encCounts() const { return _counts; }
    int32_t cmdQpps() const   { return _outQpps; }
    const FollowMonitor& follow() const { return _follow; }

    // --- shared bus ---------------------------------------------------------
    static void beginBus();                  // UART up, probe, push PIDs
    static void serviceBus(uint32_t tick);   // one transaction per tick
    static bool busOnline()   { return !_backoff; }
    static bool busConfigured() { return _busBegun; }
    // BOOT gate: true once the Roboclaw has answered, or the power-up grace
    // window has expired (at which point the comm fault has been raised).
    // Power-up order is uncontrolled on a float - the Roboclaw may come up
    // seconds after the Pico, and that must not strand the system in FAULT.
    static bool busResolved();
    static uint32_t statusReg(bool& valid) { valid = _statusValid; return _status; }
    static uint32_t lastErrStatus() { return _lastErrStatus; }  // reg at last RC_STATUS raise
    static uint16_t battMv(bool& valid)    { valid = _battValid;   return _batt; }
    static uint32_t errCount();
    static uint32_t rxBytes();
    static void getVersion(char* buf, uint8_t len);
    static uint8_t failLog(const RoboClawDriver::FailRecord*& recs) { return _rc.failLog(recs); }

    // Core 0, just before a software reboot: stop issuing Roboclaw packets
    // and wait (briefly) until core 1 is between transactions, so the reset
    // never lands mid-packet and leaves the Roboclaw holding half a command.
    static void quiesceForReboot();

    // Boot PID check per motor, for 'mot'.
    enum : uint8_t { PID_UNCHECKED = 0, PID_MATCHED, PID_WRITTEN, PID_WONT_STICK };
    static const char* pidStateName(uint8_t m);
    static uint8_t pidWrites(uint8_t m) { return _pidWrites[m]; }

private:
    float countsPerDeg() const;
    float signf() const;                     // -1 when invert configured

    uint8_t     _m;
    ChannelMode _mode = ChannelMode::COAST;
    float       _target = 0.0f;              // dps, deg, or % per mode
    float       _posDeg = 0.0f;
    float       _velDps = 0.0f;
    float       _rampVel = 0.0f;             // accel-limited command, dps
    float       _traverseOverride = 0.0f;    // 0 = use configured traversevel
    float       _blockSign = 0.0f;           // endstop directional interlock
    int32_t     _counts = 0;
    int32_t     _outQpps = 0;                // last computed drive value
    int16_t     _outDuty = 0;
    Pid           _posPid;
    FollowMonitor _follow;

    // shared bus state
    static RoboClawDriver   _rc;
    static RoboclawChannel* _ch[Board::NUM_MOTORS];
    static bool     _busBegun;
    static volatile bool _quietReq;  // core 0: no more packets, please
    static volatile bool _quietAck;  // core 1: done, and the bus is idle
    static bool     _everOnline;     // answered at least once since boot
    static bool     _provisioned;    // version read + PIDs verified
    enum : uint8_t { PROV_VERSION = 0, PROV_PID, PROV_DONE };
    static uint8_t  _provStep;
    static uint8_t  _provMotor;      // PROV_PID: motor being checked
    static uint8_t  _pidWrites[Board::NUM_MOTORS];
    static uint8_t  _pidState[Board::NUM_MOTORS];
    static bool     _hold;           // bus quiet after a PID write...
    static uint32_t _holdUntilMs;    // ...until then
    static bool     _graceRaised;    // comm fault raised after boot grace
    static uint32_t _busStartMs;
    static uint8_t  _consecFails;
    static bool     _backoff;
    static uint32_t _status;
    static uint32_t _lastErrStatus;
    static bool     _statusValid;
    static uint16_t _batt;
    static bool     _battValid;
    static char     _version[48];

    static void txResult(bool ok);
    static void handleStatus(uint32_t status);
    static bool motorIsRoboclaw(uint8_t m);
    static void provisionStep();     // one provisioning transaction
};
