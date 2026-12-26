#include "Watchdog.h"

volatile uint32_t Watchdog::_tick = 0;
uint32_t Watchdog::_lastTick = 0;
uint32_t Watchdog::_lastTickMs = 0;
uint32_t Watchdog::_stalls = 0;
uint32_t Watchdog::_armedMs = 0;
bool     Watchdog::_armed = false;

void Watchdog::begin(uint32_t timeoutMs) {
    _lastTick = 0;
    _lastTickMs = millis();
    _stalls = 0;
    _armedMs = millis();
    rp2040.wdt_begin(timeoutMs);
    _armed = true;
}

void Watchdog::controlTick() {
    _tick++;
}

void Watchdog::pause() {
    if (_armed) rp2040.wdt_reset();
}

void Watchdog::service() {
    if (!_armed) return;

    uint32_t t = _tick;
    uint32_t now = millis();

    if (t != _lastTick) {
        _lastTick = t;
        _lastTickMs = now;
    } else if (t == 0) {
        // Core 1 has not started yet - it waits for core 0 to finish init.
        // Only for so long: a core 1 that never reaches loop1() is a hang.
        if (now - _armedMs > kCore1StartLimitMs) { _stalls++; return; }
        _lastTickMs = now;
    } else if (now - _lastTickMs > kStallLimitMs) {
        // The control loop has stopped. Withhold the feed and let the
        // hardware reset us; boot drives the E-stop line low immediately.
        _stalls++;
        return;
    }

    rp2040.wdt_reset();
}
