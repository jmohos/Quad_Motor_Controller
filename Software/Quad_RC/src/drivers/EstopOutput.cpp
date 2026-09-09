#include "EstopOutput.h"
#include "../board/Board.h"

volatile bool EstopOutput::_halted = true;

void EstopOutput::begin() {
    pinMode(Board::ESTOP_OUT, OUTPUT);
    haltMotion();
}

void EstopOutput::haltMotion() {
    digitalWrite(Board::ESTOP_OUT, Board::ESTOP_HALT_LEVEL);
    _halted = true;
}

void EstopOutput::permitMotion() {
    digitalWrite(Board::ESTOP_OUT, !Board::ESTOP_HALT_LEVEL);
    _halted = false;
}
