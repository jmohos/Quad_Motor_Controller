#include "AnimBus.h"

mutex_t       AnimBus::_mtx;
AnimShowState AnimBus::_s;

void AnimBus::begin() {
    mutex_init(&_mtx);
}

void AnimBus::publish(const AnimShowState& s) {
    mutex_enter_blocking(&_mtx);
    _s = s;
    mutex_exit(&_mtx);
}

AnimShowState AnimBus::read() {
    mutex_enter_blocking(&_mtx);
    AnimShowState copy = _s;
    mutex_exit(&_mtx);
    return copy;
}
