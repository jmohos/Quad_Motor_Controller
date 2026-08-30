#include "JogBus.h"

mutex_t    JogBus::_mtx;
JogRequest JogBus::_req[Board::NUM_MOTORS];

void JogBus::begin() {
    mutex_init(&_mtx);
}

void JogBus::set(uint8_t motor, JogKind kind, float value) {
    if (motor >= Board::NUM_MOTORS) return;
    mutex_enter_blocking(&_mtx);
    _req[motor].kind  = kind;
    _req[motor].value = value;
    mutex_exit(&_mtx);
}

JogRequest JogBus::get(uint8_t motor) {
    JogRequest r;
    if (motor >= Board::NUM_MOTORS) return r;
    mutex_enter_blocking(&_mtx);
    r = _req[motor];
    mutex_exit(&_mtx);
    return r;
}

void JogBus::clearAll() {
    mutex_enter_blocking(&_mtx);
    for (uint8_t m = 0; m < Board::NUM_MOTORS; m++) _req[m] = JogRequest{};
    mutex_exit(&_mtx);
}
