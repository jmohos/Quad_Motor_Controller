#include "EstopOutput.h"
#include "../board/Board.h"

volatile bool EstopOutput::_halted = true;

bool EstopOutput::_begun = false;

// Only a Quad RC V2 board has the line (on the Quad V1, GPIO28 is not connected).
// Elsewhere the pin is left as the board probe left it, an input, and halt /
// permit just track the state so the rest of the firmware is unchanged.
void EstopOutput::begin() {
    if (Board::detected() == Board::BoardModel::QUAD_RC_V2) {
        pinMode(Board::ESTOP_OUT, OUTPUT);
        _begun = true;
    }
    haltMotion();
}

void EstopOutput::haltMotion() {
    if (_begun) digitalWrite(Board::ESTOP_OUT, Board::ESTOP_HALT_LEVEL);
    _halted = true;
}

void EstopOutput::permitMotion() {
    if (_begun) digitalWrite(Board::ESTOP_OUT, !Board::ESTOP_HALT_LEVEL);
    _halted = false;
}
