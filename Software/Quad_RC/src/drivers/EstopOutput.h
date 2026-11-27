#pragma once
// =============================================================================
//  EstopOutput.h - Roboclaw E-stop line (Board::ESTOP_OUT)
//
//  Boots HALTED and stays that way until something explicitly permits motion.
//  Ownership: only system/StateMachine may call permitMotion()/haltMotion()
//  in normal operation (the console's "estop" command is a bench-test aid).
// =============================================================================
#include <Arduino.h>

class EstopOutput {
public:
    static void begin();          // configure pin, drive halt level
    static void haltMotion();
    static void permitMotion();
    static bool halted() { return _halted; }
    static bool fitted() { return _begun; }   // false on a board with no Roboclaw

private:
    static volatile bool _halted;
    static bool _begun;
};
