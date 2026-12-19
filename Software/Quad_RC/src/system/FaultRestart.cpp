#include "FaultRestart.h"
#include <hardware/structs/watchdog.h>
#include "../comms/RemoteUpdate.h"
#include "../motion/RoboclawChannel.h"
#include "Faults.h"
#include "StateMachine.h"

// Watchdog scratch 0..3 are free for the application (the SDK's reboot-to-PC
// uses 4..7). They survive a watchdog reboot and clear on power-up.
static constexpr uint32_t kMagic = 0x46525354;   // 'FRST'
enum { SCR_MAGIC = 0, SCR_FAULTS = 1, SCR_COUNT = 2 };

bool     FaultRestart::_restarted      = false;
uint32_t FaultRestart::_causeFaults    = 0;
uint32_t FaultRestart::_bootRunCount   = 0;
uint32_t FaultRestart::_runCount       = 0;
bool     FaultRestart::_inFault        = false;
uint32_t FaultRestart::_faultSinceMs   = 0;
uint32_t FaultRestart::_healthySinceMs = 0;

void FaultRestart::begin() {
    if (watchdog_hw->scratch[SCR_MAGIC] == kMagic) {
        _restarted   = true;
        _causeFaults = watchdog_hw->scratch[SCR_FAULTS];
        _runCount    = watchdog_hw->scratch[SCR_COUNT];
        _bootRunCount = _runCount;
    }
    // Consumed: a later reboot for any other reason must not repeat it.
    watchdog_hw->scratch[SCR_MAGIC]  = 0;
    watchdog_hw->scratch[SCR_FAULTS] = 0;
    watchdog_hw->scratch[SCR_COUNT]  = 0;
    _healthySinceMs = millis();
}

static bool operating(SysState s) {
    return s == SysState::ONLINE_REMOTE_OP || s == SysState::OFFLINE_LOCAL_OP ||
           s == SysState::MANUAL_LOCAL_OP;
}

int32_t FaultRestart::msUntilRestart() {
    if (!_inFault) return -1;
    uint32_t in = millis() - _faultSinceMs;
    return in >= kDelayMs ? 0 : (int32_t)(kDelayMs - in);
}

void FaultRestart::poll() {
    const uint32_t now = millis();
    const SysState s = StateMachine::state();

    // A run of restarts ends once the board has run normally for a while.
    if (!operating(s)) _healthySinceMs = now;
    else if (_runCount && now - _healthySinceMs >= kHealthyMs) _runCount = 0;

    if (s != SysState::FAULT) { _inFault = false; return; }
    if (!_inFault) { _inFault = true; _faultSinceMs = now; }
    if (now - _faultSinceMs < kDelayMs) return;

    // Never under a program load: that reboots on its own when it commits,
    // and is often how the cause of a repeating fault gets fixed.
    if (RemoteUpdate::receiving() || RemoteUpdate::staged()) return;

    watchdog_hw->scratch[SCR_FAULTS] = Faults::active() | Faults::latched();
    watchdog_hw->scratch[SCR_COUNT]  = _runCount + 1;
    watchdog_hw->scratch[SCR_MAGIC]  = kMagic;
    RoboclawChannel::quiesceForReboot();   // not mid-packet
    rp2040.reboot();
}
