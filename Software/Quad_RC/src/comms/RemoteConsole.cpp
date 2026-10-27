#include "RemoteConsole.h"

RemoteConsole& RemoteConsole::port() {
    static RemoteConsole instance;
    return instance;
}

size_t RemoteConsole::write(uint8_t c) {
    if (_outCount >= kOutSize) { _outDropped++; return 0; }
    _out[(_outHead + _outCount) % kOutSize] = c;
    _outCount++;
    return 1;
}

size_t RemoteConsole::takeOutput(uint8_t* dst, size_t max) {
    size_t n = min(max, _outCount);
    for (size_t i = 0; i < n; i++) dst[i] = _out[(_outHead + i) % kOutSize];
    _outHead = (_outHead + n) % kOutSize;
    _outCount -= n;
    return n;
}

void RemoteConsole::pushInput(const uint8_t* data, uint8_t n) {
    for (uint8_t i = 0; i < n && _inCount < kInSize; i++) {
        _in[(_inHead + _inCount) % kInSize] = data[i];
        _inCount++;
    }
}

bool RemoteConsole::readChar(char& c) {
    if (_inCount == 0) return false;
    c = (char)_in[_inHead];
    _inHead = (_inHead + 1) % kInSize;
    _inCount--;
    return true;
}
