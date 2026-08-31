#include "Stations.h"

// =============================================================================
//  Station 3 - Generator
//  A stationary-bike prop: both wheels turn continuously at show speed.
//  No position control needed, so this program works with encoder=none too.
// =============================================================================
static const AnimStep kGeneratorSteps[] = {
    {   // single looping step - continuous rotation
        {AnimAct::VELOCITY, AnimAct::VELOCITY},
        {60.0f, 60.0f},              // deg/s at 100 % intensity
        {0.0f, 0.0f},
        {false, false}, {0.0f, 0.0f},
        0xFFFFFFFF                   // never advances
    },
};

// =============================================================================
//  Station 6 - Robot
//  Head (M1) and arms (M2) sweep between the ends of their travel in sync,
//  pausing at each extreme. Servos mirror the swing around centre.
//  (Ported from the pre-rewrite station handler, now expressed as data.)
// =============================================================================
static const AnimStep kRobotSteps[] = {
    {   // sweep to the far end
        {AnimAct::POSITION, AnimAct::POSITION},
        {1.0f, 1.0f},
        {180.0f, 180.0f},
        {true, true}, {135.0f, 135.0f},
        0                            // until both arrive
    },
    {   // hold
        {AnimAct::STOP, AnimAct::STOP},
        {0.0f, 0.0f}, {0.0f, 0.0f},
        {false, false}, {0.0f, 0.0f},
        1000
    },
    {   // sweep back to the home end
        {AnimAct::POSITION, AnimAct::POSITION},
        {0.0f, 0.0f},
        {180.0f, 180.0f},
        {true, true}, {45.0f, 45.0f},
        0
    },
    {   // hold
        {AnimAct::STOP, AnimAct::STOP},
        {0.0f, 0.0f}, {0.0f, 0.0f},
        {false, false}, {0.0f, 0.0f},
        1000
    },
};

// =============================================================================
//  Station 7 - Meter
//  A large analogue gauge: the needle (M1) sweeps up, holds, and falls back.
//  M2 is unused and follows the idle policy.
// =============================================================================
static const AnimStep kMeterSteps[] = {
    {   {AnimAct::POSITION, AnimAct::NONE}, {1.0f, 0.0f}, {90.0f, 0.0f},
        {false, false}, {0.0f, 0.0f}, 0 },
    {   {AnimAct::STOP,     AnimAct::NONE}, {0.0f, 0.0f}, {0.0f, 0.0f},
        {false, false}, {0.0f, 0.0f}, 2000 },
    {   {AnimAct::POSITION, AnimAct::NONE}, {0.0f, 0.0f}, {45.0f, 0.0f},
        {false, false}, {0.0f, 0.0f}, 0 },
    {   {AnimAct::STOP,     AnimAct::NONE}, {0.0f, 0.0f}, {0.0f, 0.0f},
        {false, false}, {0.0f, 0.0f}, 1500 },
};

// =============================================================================
//  Registry - add a station by adding a row here.
// =============================================================================
static const StationProgram kPrograms[] = {
    {3, "Generator", 100, kGeneratorSteps, (uint8_t)(sizeof(kGeneratorSteps) / sizeof(AnimStep))},
    {6, "Robot",     100, kRobotSteps,     (uint8_t)(sizeof(kRobotSteps)     / sizeof(AnimStep))},
    {7, "Meter",     100, kMeterSteps,     (uint8_t)(sizeof(kMeterSteps)     / sizeof(AnimStep))},
};

const StationProgram* stations_find(uint8_t stationId) {
    for (const StationProgram& p : kPrograms) {
        if (p.stationId == stationId) return &p;
    }
    return nullptr;
}

uint8_t stations_count() {
    return (uint8_t)(sizeof(kPrograms) / sizeof(kPrograms[0]));
}

const StationProgram* stations_at(uint8_t index) {
    return (index < stations_count()) ? &kPrograms[index] : nullptr;
}
