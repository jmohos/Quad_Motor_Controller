#include "SharedState.h"

mutex_t  SharedState::_mtx;
Snapshot SharedState::_snap = {};

void SharedState::begin() {
    mutex_init(&_mtx);
}

void SharedState::publish(const Snapshot& s) {
    mutex_enter_blocking(&_mtx);
    _snap = s;
    mutex_exit(&_mtx);
}

Snapshot SharedState::read() {
    mutex_enter_blocking(&_mtx);
    Snapshot copy = _snap;
    mutex_exit(&_mtx);
    return copy;
}
