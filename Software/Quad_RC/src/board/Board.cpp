#include "Board.h"

namespace Board {

static BoardModel s_detected = BoardModel::QUAD_RC_V2;
static BoardModel s_model    = BoardModel::QUAD_RC_V2;
static uint8_t    s_bits     = 0;

// Majority of a few reads, after letting the pull settle. A floating pin on
// the Quad V1 board has only a trace's worth of capacitance, so the Pico's
// ~50k pull charges it in well under a microsecond; 200 us is ample margin.
static bool readWithPull(uint8_t mode) {
    pinMode(BOARD_ID_PIN, mode);
    delayMicroseconds(200);
    uint8_t high = 0;
    for (uint8_t i = 0; i < 5; i++) {
        if (digitalRead(BOARD_ID_PIN) == HIGH) high++;
        delayMicroseconds(20);
    }
    return high >= 3;
}

void probe() {
    // Quad RC V2: ~3.2k to GND outweighs the pull-up -> LOW both ways.
    // Quad V1:    nothing connected -> the pin follows whichever pull is on.
    // The Roboclaw stays halted throughout: on the Quad RC V2 the line never
    // rises above ~0.2 V, and it is left pulled down for EstopOutput.
    bool up   = readWithPull(INPUT_PULLUP);
    bool down = readWithPull(INPUT_PULLDOWN);
    s_bits = (up ? 1 : 0) | (down ? 2 : 0);
    s_detected = (up && !down) ? BoardModel::QUAD_V1 : BoardModel::QUAD_RC_V2;
    s_model = s_detected;
}

void resolve(uint8_t configured) {
    s_model = (configured == (uint8_t)BoardModel::QUAD_RC_V2) ? BoardModel::QUAD_RC_V2
            : (configured == (uint8_t)BoardModel::QUAD_V1)    ? BoardModel::QUAD_V1
                                                               : s_detected;
}

BoardModel detected() { return s_detected; }
BoardModel model()    { return s_model; }
uint8_t    probeBits() { return s_bits; }

const char* modelName(BoardModel m) {
    switch (m) {
        case BoardModel::QUAD_RC_V2: return "Quad RC V2";
        case BoardModel::QUAD_V1:    return "Quad V1";
        default:                     return "auto";
    }
}

} // namespace Board
