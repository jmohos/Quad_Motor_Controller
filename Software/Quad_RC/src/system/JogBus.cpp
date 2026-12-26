#include "JogBus.h"

mutex_t    JogBus::_mtx;
JogRequest JogBus::_req[Board::NUM_MOTORS];
bool       JogBus::_servoActive[Board::NUM_SERVOS] = {false, false};
float      JogBus::_servoDeg[Board::NUM_SERVOS] = {90.0f, 90.0f};
bool       JogBus::_zeroReq[Board::NUM_MOTORS] = {false, false};
volatile uint32_t JogBus::_lastMs = 0;

void JogBus::begin() {
    mutex_init(&_mtx);
}

void JogBus::set(uint8_t motor, JogKind kind, float value) {
    if (motor >= Board::NUM_MOTORS) return;
    _lastMs = millis();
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
    for (uint8_t s = 0; s < Board::NUM_SERVOS; s++) _servoActive[s] = false;
    mutex_exit(&_mtx);
}

void JogBus::setServo(uint8_t servo, bool active, float deg) {
    if (servo >= Board::NUM_SERVOS) return;
    _lastMs = millis();
    mutex_enter_blocking(&_mtx);
    _servoActive[servo] = active;
    _servoDeg[servo] = deg;
    mutex_exit(&_mtx);
}

bool JogBus::servoActive(uint8_t servo) {
    if (servo >= Board::NUM_SERVOS) return false;
    mutex_enter_blocking(&_mtx);
    bool a = _servoActive[servo];
    mutex_exit(&_mtx);
    return a;
}

float JogBus::servoDeg(uint8_t servo) {
    if (servo >= Board::NUM_SERVOS) return 90.0f;
    mutex_enter_blocking(&_mtx);
    float d = _servoDeg[servo];
    mutex_exit(&_mtx);
    return d;
}

void JogBus::requestZero(uint8_t motor) {
    if (motor >= Board::NUM_MOTORS) return;
    _lastMs = millis();
    mutex_enter_blocking(&_mtx);
    _zeroReq[motor] = true;
    mutex_exit(&_mtx);
}

bool JogBus::takeZero(uint8_t motor) {
    if (motor >= Board::NUM_MOTORS) return false;
    mutex_enter_blocking(&_mtx);
    bool r = _zeroReq[motor];
    _zeroReq[motor] = false;
    mutex_exit(&_mtx);
    return r;
}
