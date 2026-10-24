#include "Stations.h"

// =============================================================================
//  Editing guide
//
//  Each step names its fields, so a table reads as choreography. All four
//  channels appear in every step, and each array is indexed by channel:
//  [0] and [1] are motors 1/2, servo arrays are servos 3/4.
//
//      .act        motor 1/2: POSITION, VELOCITY, DUTY, STOP, or NONE (leave
//                  it alone - it follows its idle policy and goes limp)
//      .deg        POSITION: absolute output-shaft DEGREES (clamped to the
//                  motor's travelmin..travelmax)
//                  VELOCITY: deg/s
//                  DUTY: open-loop percent, -100..+100 - no encoder needed,
//                  and never waited on, so time the step (see Lion, below)
//      .speed      POSITION only: traverse rate in deg/s at 100 % intensity.
//                  0 = use that motor's configured traversevel
//      .servoAct   servo 3/4: MOVE, or NONE to leave it holding its angle
//      .servoDeg   absolute degrees, clamped to that servo's min/max
//      .servoSpeed slew rate in deg/s at 100 % intensity; 0 = configured slew
//      .durationMs how long this step lasts:
//                     0             = until every commanded channel arrives,
//                                     servos included
//                     n             = hold for n milliseconds
//                     ANIM_FOREVER  = never advance (continuous motion)
//
//  Optional - leave out of a step unless needed:
//
//      .label      short step name (first, if used) - shown by 'anim', the
//                  'anim trace on' log and the Home screen
//      .fixedSpeed motor 1/2: true = .speed ignores show intensity
//      .passMotor  1 or 2: an arrival step ends as soon as that motor
//      .passDeg    passes passDeg heading for its target (see Lion, below)
//
//  Channels are independent WITHIN a step and synchronised BY the step: the
//  program does not move to the next beat until this one's end condition is
//  met, so writing different targets per channel gives counter-motion that
//  still lands together.
//
//  Angles are what a figure actually does; the installer's travel limits act
//  as the safety clamp. Show intensity scales speeds, never targets.
// =============================================================================

// =============================================================================
//  Station 3 - Generator
//  A stationary-bike prop: both wheels turn continuously at show speed.
//  Velocity only, so this works with encoder = none as well.
// =============================================================================
static const AnimStep kGeneratorSteps[] = {
    {   .act        = {AnimAct::VELOCITY, AnimAct::VELOCITY},
        .deg        = {180.0f, 180.0f},        // deg/s at 100 % intensity
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = ANIM_FOREVER },
};

// =============================================================================
//  Station 4 - Magnet Crane
//  M1 is the winch inside the crane magnet (BTS7960, AS5600): its drum
//  raises and lowers the cables to the anvil. Home is the anvil fully up -
//  M1 homes in the lifting direction until the switch sees the anvil's
//  magnet, so 0 deg is "anvil on the magnet" and positive degrees pay out
//  cable. Set m1.homedir to the lifting direction, and m1.travelmax to at
//  least kAnvilDownDeg.
//
//  S3 drives the penguin's knife switch. It is a 270 deg servo, and the
//  firmware's servo angle spans 0..180 across the same 1000..2000 us, so
//  real degrees are scaled by 180/270 below. 330 deg is past that servo's
//  travel, so ON uses its full 270 deg.
//
//  M2 (BTS7960, no encoder) is the same knife switch for a linear actuator
//  build: it follows S3 step for step, full forward while the switch is ON
//  and full reverse while it is OFF, open loop like the Lion's tilter. Wire
//  whichever is fitted - the servo to S3 or the actuator to M2 - and both
//  act together. If the actuator throws the wrong way, flip m2.invert. S4
//  is unused.
//
//  The program opens by lowering the anvil, so after homing (anvil up) it
//  drops to the ground before the first 10 s rest - and that same step is
//  the drop at the end of each cycle.
// =============================================================================
static constexpr float kAnvilUpDeg   = 0.0f;              // on the magnet (home)
static constexpr float kAnvilDownDeg = 3.0f * 360.0f;     // on the ground

static constexpr float kKnifeServoScale = 180.0f / 270.0f;      // real deg -> servo units
static constexpr float kKnifeOff = 30.0f  * kKnifeServoScale;   // 30 deg real
static constexpr float kKnifeOn  = 270.0f * kKnifeServoScale;   // full travel (330 unreachable)

static constexpr float kKnifeDutyOn  = 100.0f;            // % duty, actuator extends
static constexpr float kKnifeDutyOff = -100.0f;           // % duty, actuator retracts

static const AnimStep kCraneSteps[] = {
    // Magnet off: the anvil drops to the ground, the switch is open.
    {   .label      = "anvil lowering",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kAnvilDownDeg, kKnifeDutyOff},
        .speed      = {0.0f, 0.0f},          // m1.traversevel
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kKnifeOff, 0.0f},
        .servoSpeed = {0.0f, 0.0f},          // s3.slew
        .durationMs = 0,                     // until the anvil lands
        .fixedSpeed = {false, true} },

    {   .label      = "rest",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kAnvilDownDeg, kKnifeDutyOff},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kKnifeOff, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 5000,
        .fixedSpeed = {false, true} },

    // The penguin throws the knife switch on.
    {   .label      = "switch on",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kAnvilDownDeg, kKnifeDutyOn},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kKnifeOn, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 5000,
        .fixedSpeed = {false, true} },

    // Magnet energised: the anvil rises to the magnet.
    {   .label      = "anvil lifting",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kAnvilUpDeg, kKnifeDutyOn},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kKnifeOn, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 0,                     // until it reaches the magnet
        .fixedSpeed = {false, true} },

    {   .label      = "anvil held",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kAnvilUpDeg, kKnifeDutyOn},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kKnifeOn, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 5000,
        .fixedSpeed = {false, true} },

    // The penguin opens the switch; the drop follows in step 1.
    {   .label      = "switch off",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kAnvilUpDeg, kKnifeDutyOff},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kKnifeOff, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 5000,
        .fixedSpeed = {false, true} },
};

// =============================================================================
//  Station 5 - Plant
//  A plant growth experiment. M1 (BTS7960) slides a grow light along a
//  track; S3 turns the potted plant side to side to follow it. Each end of
//  the track has the light and plant facing each other: the light moves
//  first, and the plant turns after it once it has arrived.
//
//  M1's encoder and endstop are still to be chosen, so the track end is a
//  placeholder: TUNE kLightRightDeg to the real travel (output-shaft
//  degrees from the left end), and keep m1.travelmax at or above it. The
//  slide is paced to take kLightSlideMs at 100 % intensity.
//
//  The plant swings kPlantSwingDeg either side of centre. If it turns away
//  from the light, swap kPlantLeft and kPlantRight. M2 and S4 are unused.
// =============================================================================
static constexpr float    kLightLeftDeg  = 0.0f;               // start end
static constexpr float    kLightRightDeg = 1800.0f;            // TUNE: far end
static constexpr uint32_t kLightSlideMs  = 10000;              // one end to the other
static constexpr float    kLightDps      = (kLightRightDeg - kLightLeftDeg) /
                                           (kLightSlideMs / 1000.0f);

static constexpr float kPlantCentre   = 90.0f;
static constexpr float kPlantSwingDeg = 45.0f;
static constexpr float kPlantLeft     = kPlantCentre - kPlantSwingDeg;
static constexpr float kPlantRight    = kPlantCentre + kPlantSwingDeg;
static constexpr float kPlantDps      = 30.0f;                 // a slow turn, deg/s @100 %

static const AnimStep kPlantSteps[] = {
    // Both to the left end. On a repeat they are already there.
    {   .label      = "to start",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightLeftDeg, 0.0f},
        .speed      = {kLightDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantLeft, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 0 },

    // Light and plant face each other at the left.
    {   .label      = "facing left",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightLeftDeg, 0.0f},
        .speed      = {kLightDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantLeft, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 5000 },

    // The light slides to the right end; the plant stays put.
    {   .label      = "light right",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightRightDeg, 0.0f},
        .speed      = {kLightDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantLeft, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 0 },                   // until the light arrives

    // The plant turns to follow it.
    {   .label      = "plant right",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightRightDeg, 0.0f},
        .speed      = {kLightDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantRight, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 0 },                   // until the plant arrives

    {   .label      = "facing right",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightRightDeg, 0.0f},
        .speed      = {kLightDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantRight, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 10000 },

    // The light returns to the left end.
    {   .label      = "light left",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightLeftDeg, 0.0f},
        .speed      = {kLightDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantRight, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 0 },

    // The plant turns back toward it; step 1 then finds both in place.
    {   .label      = "plant left",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightLeftDeg, 0.0f},
        .speed      = {kLightDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantLeft, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 0 },
};

// =============================================================================
//  Station 6 - Robot
//  Head (M1) and arms (M2) counter-rotate: one sweeps out while the other
//  returns, and each servo follows its own motor. Every channel is
//  independent within a beat, and the beat waits for all four.
// =============================================================================
static const AnimStep kRobotSteps[] = {
    // Beat 1: arms out, head home; servos follow their own motor.
    {   .act        = {AnimAct::POSITION, AnimAct::POSITION},
        .deg        = {0.0f,   120.0f},      // head home, arms out
        .speed      = {45.0f,  45.0f},       // deg/s at 100 % intensity
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {45.0f,  135.0f},      // servo 3 with head, 4 with arms
        .servoSpeed = {60.0f,  60.0f},       // deg/s at 100 % intensity
        .durationMs = 0 },                   // until all four arrive

    {   .act        = {AnimAct::STOP, AnimAct::STOP},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},   // hold where they are
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 1000 },                // hold 1 s

    // Beat 3: the mirror image.
    {   .act        = {AnimAct::POSITION, AnimAct::POSITION},
        .deg        = {120.0f, 0.0f},        // head out, arms home
        .speed      = {45.0f,  45.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {135.0f, 45.0f},
        .servoSpeed = {60.0f,  60.0f},
        .durationMs = 0 },

    {   .act        = {AnimAct::STOP, AnimAct::STOP},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 1000 },
};

// =============================================================================
//  Station 7 - Meter
//  A large analogue gauge: the needle (M1) sweeps up, holds, and falls back.
//  M2 is unused and follows its idle policy.
// =============================================================================
static const AnimStep kMeterSteps[] = {
    {   .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {180.0f, 0.0f},        // needle to full scale
        .speed      = {90.0f, 0.0f},         // fast deflection
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 0 },

    {   .act        = {AnimAct::STOP, AnimAct::NONE},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 2000 },                // hold at full scale

    {   .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {0.0f, 0.0f},          // fall back to zero
        .speed      = {45.0f, 0.0f},         // slower return
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 0 },

    {   .act        = {AnimAct::STOP, AnimAct::NONE},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 1500 },
};

// =============================================================================
//  Station 8 - Lion Tesla Coil (Roboclaw)
//  M1 coil lifter (wheelchair motor, quad encoder), homed to its limit
//  switch at startup. M2 lion tilter is a linear actuator with NO encoder:
//  it is driven open loop, full forward to lift and full reverse to lower,
//  and cuts itself off at each end of travel - so its moves are timed, not
//  measured. Servos 3 and 4 feed RC-receiver-style switches: ON (1900 us)
//  during lion lift and hold, OFF (1250 us) in every other step. While homing
//  or stopped they sit at their startup angle instead, so set s3.startup and
//  s4.startup to 45 (OFF) on this station.
//
//  The coil runs at kCoilDps in both directions, scaled by show intensity -
//  the crowd drives it - and capped by m1.maxvel. The actuator always runs
//  at full duty, whatever the intensity.
//
//  The program opens with the 10 s rest, so at power-up the actuator gets a
//  full retract before anything moves - that is the tilter's "home".
//
//  TUNE on the figure: the coil height (output-shaft degrees from home) and
//  the actuator's full-stroke time, with margin.
// =============================================================================
static constexpr float    kCoilTopDeg  = 2800.0f;             // coil raised
static constexpr float    kCoilCueDeg  = kCoilTopDeg * 0.8f;  // lowering cue
static constexpr float    kCoilDps     = 180.0f;              // deg/s @100 %, up and down
static constexpr float    kTiltUp      = 100.0f;              // % duty, extend
static constexpr float    kTiltDown    = -100.0f;             // % duty, retract
static constexpr uint32_t kTiltTravelMs = 10000;              // full stroke + margin

// Servo angle maps 0..180 deg onto 1000..2000 us (us = 1000 + deg * 1000/180),
// and is written in whole degrees, so pick angles that land on the pulse
// wanted. The slew is fast enough to step straight between them rather than
// sweep through the receiver's switching threshold.
static constexpr float    kSwitchOff   = 45.0f;               // 1250 us
static constexpr float    kSwitchOn    = 162.0f;              // 1900 us
static constexpr float    kSwitchSlew  = 9000.0f;             // deg/s @100 %

static const AnimStep kLionSteps[] = {
    // Rest at home 10 s, actuator retracting (power-up: this homes it).
    {   .label      = "rest",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {0.0f, kTiltDown},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 10000,
        .fixedSpeed = {false, true} },

    // Activation: raise the coil; the lion stays down.
    {   .label      = "coil rising",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kCoilTopDeg, kTiltDown},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 0,                     // until the coil arrives
        .fixedSpeed = {false, true} },

    // Coil up: tilt the lion.
    {   .label      = "lion lifting",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kCoilTopDeg, kTiltUp},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOn, kSwitchOn},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = kTiltTravelMs,         // time for a full extend
        .fixedSpeed = {false, true} },

    // Lion fully tilted: both RC switches on, and the peak holds for 10 s.
    {   .label      = "peak hold",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kCoilTopDeg, kTiltUp},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOn, kSwitchOn},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 10000,
        .fixedSpeed = {false, true} },

    // Deactivation: lower the coil; this step ends as it passes 80 % height.
    {   .label      = "coil lowering",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {0.0f, kTiltUp},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 0,
        .fixedSpeed = {false, true},
        .passMotor  = 1,
        .passDeg    = kCoilCueDeg },

    // Below 80 %: the coil keeps going without a stop; the lion retracts
    // for a full stroke.
    {   .label      = "lion lowering",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {0.0f, kTiltDown},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = kTiltTravelMs,         // time for a full retract
        .fixedSpeed = {false, true} },

    // If the coil is still descending, wait for it; then the rest (step 1)
    // starts with both at home.
    {   .label      = "coil homing",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {0.0f, kTiltDown},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 0,                     // until the coil arrives
        .fixedSpeed = {false, true} },
};

// =============================================================================
//  Registry - add a station by adding a row here.
// =============================================================================
static const StationProgram kPrograms[] = {
    {3, "Generator", 100, kGeneratorSteps, (uint8_t)(sizeof(kGeneratorSteps) / sizeof(AnimStep))},
    {4, "Crane",     100, kCraneSteps,     (uint8_t)(sizeof(kCraneSteps)     / sizeof(AnimStep))},
    {5, "Plant",     100, kPlantSteps,     (uint8_t)(sizeof(kPlantSteps)     / sizeof(AnimStep))},
    {6, "Robot",     100, kRobotSteps,     (uint8_t)(sizeof(kRobotSteps)     / sizeof(AnimStep))},
    {7, "Meter",     100, kMeterSteps,     (uint8_t)(sizeof(kMeterSteps)     / sizeof(AnimStep))},
    {8, "Lion",      100, kLionSteps,      (uint8_t)(sizeof(kLionSteps)      / sizeof(AnimStep))},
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
