#pragma once
// =============================================================================
//  DataLogger.h — Circular buffer data logger for Quad-RC PID tuning
//
//  Records one entry per control loop cycle for motor 0.
//  Capacity: ~10 seconds of history at the configured loop rate.
//
//  CSV columns:
//    time_ms, setpoint_dps, velocity_dps, error_dps, pid_out, enc_counts, rc_qpps
// =============================================================================
#include "Config.h"
#include <Arduino.h>

class DataLogger {
public:
    struct Record {
        uint32_t timeMs;
        float    setpoint;    // velocity setpoint (deg/s)
        float    velocity;    // measured velocity from RoboClaw (deg/s)
        float    error;       // setpoint − velocity (deg/s)
        float    pidOutput;   // position PID output (deg/s velocity cmd) or 0 in velocity mode
        int32_t  encCounts;   // RoboClaw encoder count at sample time
        int32_t  rcQPPS;      // actual QPPS reported by RoboClaw
    };

    static constexpr uint16_t CAPACITY = 10000 / CTRL_LOOP_PERIOD_MS;

    static void begin();

    static void record(uint32_t timeMs,
                       float setpoint, float velocity, float error,
                       float pidOutput, int32_t encCounts, int32_t rcQPPS);

    static void freeze();
    static void dump();
    static void resume();

    static bool     isFrozen() { return _frozen; }
    static uint16_t count()    { return _count; }

private:
    static Record   _buf[CAPACITY];
    static uint16_t _head;
    static uint16_t _count;
    static bool     _frozen;
};
