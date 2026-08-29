#include "DataLogger.h"

DataLogger::Record DataLogger::_buf[DataLogger::CAPACITY];
uint16_t DataLogger::_head   = 0;
uint16_t DataLogger::_count  = 0;
bool     DataLogger::_frozen = false;

void DataLogger::begin() {
    _head   = 0;
    _count  = 0;
    _frozen = false;
}

void DataLogger::record(uint32_t timeMs,
                        float setpoint, float velocity, float error,
                        float pidOutput, int32_t encCounts, int32_t rcQPPS) {
    if (_frozen) return;

    Record& r   = _buf[_head];
    r.timeMs    = timeMs;
    r.setpoint  = setpoint;
    r.velocity  = velocity;
    r.error     = error;
    r.pidOutput = pidOutput;
    r.encCounts = encCounts;
    r.rcQPPS    = rcQPPS;

    _head = (_head + 1) % CAPACITY;
    if (_count < CAPACITY) _count++;
}

void DataLogger::freeze() { _frozen = true; }

void DataLogger::resume() {
    _head   = 0;
    _count  = 0;
    _frozen = false;
}

void DataLogger::dump() {
    Serial.println("time_ms,setpoint_dps,velocity_dps,error_dps,pid_out,enc_counts,rc_qpps");

    if (_count == 0) {
        Serial.println("# (no data)");
        return;
    }

    uint16_t start = (_head + CAPACITY - _count) % CAPACITY;
    char line[96];
    for (uint16_t i = 0; i < _count; i++) {
        const Record& r = _buf[(start + i) % CAPACITY];
        snprintf(line, sizeof(line),
                 "%lu,%.2f,%.2f,%.2f,%.2f,%ld,%ld",
                 (unsigned long)r.timeMs,
                 r.setpoint, r.velocity, r.error,
                 r.pidOutput, (long)r.encCounts, (long)r.rcQPPS);
        Serial.println(line);
    }

    Serial.print("# ");
    Serial.print(_count);
    Serial.println(" records");
}
