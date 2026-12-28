#include "Stations.h"
#include "../comms/AnimComProtocol.h"   // ANIMCOM_EVENT_*

// =============================================================================
//  Editing guide
//
//  Each step names its fields, so a table reads as choreography. All four
//  channels appear in every step, and each array is indexed by channel:
//  [0] and [1] are motors 1/2, servo arrays are servos 3/4.
//
//      .act        motor 1/2: POSITION, VELOCITY, DUTY, GAUGE, STOP, or NONE
//                  (leave it alone - it follows its idle policy and goes limp)
//                  GAUGE: point to .deg x show intensity (0-100 %) - the
//                  intensity is the value shown, not a speed (see Meter)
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
//      .wobbleDeg  GAUGE only: +- sine added to the needle target, with
//      .wobbleMs   period wobbleMs, for a "live" reading (see Meter)
//      .reportEvent  tell the animation controller when this step begins,
//                  so it can start or stop a sound (last in the step; see Lion)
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
static constexpr float kAnvilDownDeg = 4.4f * 360.0f;     // on the ground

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
        .durationMs = 3000,
        .fixedSpeed = {false, true} },

    // The penguin throws the knife switch on.
    {   .label      = "switch on",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kAnvilDownDeg, kKnifeDutyOn},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kKnifeOn, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 1000,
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
        .durationMs = 3000,
        .fixedSpeed = {false, true} },

    // The penguin opens the switch; the drop follows in step 1.
    {   .label      = "switch off",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kAnvilUpDeg, kKnifeDutyOff},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kKnifeOff, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = 1000,
        .fixedSpeed = {false, true} },
};

// =============================================================================
//  Station 5 - Plant
//  A plant growth experiment. M1 (BTS7960) slides a grow light along a
//  track; S3 turns the potted plant side to side to chase it. The light
//  always leads: it gets a head start, then the plant turns after it, and
//  both settle facing each other at that end before the light sets off back.
//
//  The steps follow the light, not a clock, so any track length and any
//  show intensity works: the light's head start ends once it has covered
//  kHeadStart of the track (a pass point), the chase step then waits until
//  light and plant have both arrived, and only the aligned steps dwell for a
//  fixed kBeatMs. A channel keeps its command until a step changes it, so
//  the light's move carries on through the chase step without stopping.
//
//  M1 carries the light on a garage door opener track (BTS7960, AS5600 on
//  the motor output shaft) and is position-commanded between kLightLeft and
//  kLightRight - motor-shaft degrees from home, where 0 is the point
//  homing backs off to (m1.homeoffset past the switch). Positions mean
//  nothing until the axis has homed, so this station needs
//  m1.homeonstart on. The light moves at m1.traversevel, scaled by show
//  intensity. m1.travelmax must be at least kLightRight, or the move is
//  clamped short (and the light never arrives - the step's arrival
//  timeout then moves the show on).
//
//  The plant swings kPlantSwingDeg either side of centre at kPlantDps. If it
//  turns away from the light, swap kPlantLeft and kPlantRight. M2 and S4 are
//  unused.
// =============================================================================
static constexpr float    kLightLeft  = 0.0f;                  // M1 deg from home: left end (the homed position)
// TUNE kLightRight once the track is bolted down: the goal is about 5 ft of
// travel. Measured on the bench, 2000 deg moved the carriage 28 in, so
// ~71.4 deg/in and 5 ft (60 in) is ~4290 deg. Going that far also needs:
//   - m1.travelmax above the new value (now 4000);
//   - m1.homedist above the full track length (now 4000), and
//     m1.hometimeout > homedist / homespeed.
static constexpr float    kLightRight = 3400.0f;               // M1 deg from home: right end (~53 in)
static constexpr uint32_t kBeatMs     = 3000;                  // aligned dwell at each end
static constexpr float    kHeadStart  = 0.25f;                 // track fraction the light leads by
static constexpr float    kPassRight  = kLightLeft  + kHeadStart * (kLightRight - kLightLeft);
static constexpr float    kPassLeft   = kLightRight - kHeadStart * (kLightRight - kLightLeft);

static constexpr float kPlantCentre   = 90.0f;
static constexpr float kPlantSwingDeg = 60.0f;
// Swapped 2026-11-21: on the built figure the plant faced away from the light.
static constexpr float kPlantLeft     = kPlantCentre + kPlantSwingDeg;
static constexpr float kPlantRight    = kPlantCentre - kPlantSwingDeg;
static constexpr float kPlantDps      = 17.5f;                 // a slow turn, deg/s @100 % (halved 2026-11-21)

static const AnimStep kPlantSteps[] = {
    // 1. Light and plant both at the far left, facing each other.
    {   .label      = "left aligned",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightLeft, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantLeft, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = kBeatMs },

    // 2. The light sets off to the right; the plant stays put until the
    //    light passes kPassRight - a head start.
    {   .label      = "light right",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightRight, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantLeft, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 0,
        .passMotor  = 1,
        .passDeg    = kPassRight },

    // 3. The plant turns right to chase it; waits until both have arrived.
    {   .label      = "plant chase R",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightRight, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantRight, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 0 },

    // 4. Both at the far right, facing each other.
    {   .label      = "right aligned",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightRight, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantRight, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = kBeatMs },

    // 5. The light sets off to the left; the plant stays put until the
    //    light passes kPassLeft - a head start.
    {   .label      = "light left",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightLeft, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::NONE},
        .servoDeg   = {kPlantRight, 0.0f},
        .servoSpeed = {kPlantDps, 0.0f},
        .durationMs = 0,
        .passMotor  = 1,
        .passDeg    = kPassLeft },

    // 6. The plant turns left to chase it; waits until both have arrived,
    //    then step 1 follows.
    {   .label      = "plant chase L",
        .act        = {AnimAct::POSITION, AnimAct::NONE},
        .deg        = {kLightLeft, 0.0f},
        .speed      = {0.0f, 0.0f},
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
//
//  Endpoints are output-shaft degrees for the motors and servo degrees for
//  S3/S4. Adjust them here; keep each motor's travelmin..travelmax wide
//  enough to include its endpoints, or the move is clamped short.
// =============================================================================
// 0 deg is the centre of each linkage, set with 'zero m1' / 'zero m2' (the
// AS5600 angle is stored, so it survives a power cycle). TUNE the strokes
// here; each motor's travelmin/max must stay wider than its endpoints, or
// the move is clamped short of them (m1 travel is -100..100, m2 -70..70).
static constexpr float kHeadLeftDeg  = -30.0f;    // M1 head, left end
static constexpr float kHeadRightDeg =  30.0f;    // M1 head, right end
static constexpr float kArmsDownDeg  = -60.0f;    // M2 arms, down
static constexpr float kArmsUpDeg    =  60.0f;    // M2 arms, up

static constexpr float kHeadServoLeft  = 45.0f;   // S3 follows the head
static constexpr float kHeadServoRight = 135.0f;
static constexpr float kArmsServoDown  = 45.0f;   // S4 follows the arms
static constexpr float kArmsServoUp    = 135.0f;

// The arms set the pace; every other channel's speed is derived from it so
// all four cover their stroke in the same time and reach their ends
// together. Show intensity scales them all alike, so they stay in step at
// any intensity. Changing a stroke above re-derives the speeds by itself.
static constexpr float kRobotArmsDps = 45.0f;     // deg/s at 100 % intensity
static constexpr float kRobotMoveS   = (kArmsUpDeg - kArmsDownDeg) / kRobotArmsDps;
// The arms' last few degrees creep in under load, so they land ~0.5 s after
// their nominal stroke time; the head, on its tuned gains, does not. TUNE
// kHeadSyncTrim (measured 2026-11-14: 1.0 = head 0.5 s early) so both arrive
// together - below 1 slows the head.
static constexpr float kHeadSyncTrim = 0.82f;
static constexpr float kRobotHeadDps = kHeadSyncTrim * (kHeadRightDeg - kHeadLeftDeg) / kRobotMoveS;
static constexpr float kHeadServoDps = (kHeadServoRight - kHeadServoLeft) / kRobotMoveS;
static constexpr float kArmsServoDps = (kArmsServoUp - kArmsServoDown) / kRobotMoveS;
static constexpr uint32_t kRobotHoldMs = 1000;    // pause at each end

static const AnimStep kRobotSteps[] = {
    // Beat 1: arms up, head right (away from the rising arms); servos
    // follow their own motor.
    {   .act        = {AnimAct::POSITION, AnimAct::POSITION},
        .deg        = {kHeadRightDeg, kArmsUpDeg},
        .speed      = {kRobotHeadDps, kRobotArmsDps},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kHeadServoRight, kArmsServoUp},
        .servoSpeed = {kHeadServoDps, kArmsServoDps},
        .durationMs = 0 },                   // until all four arrive

    {   .act        = {AnimAct::STOP, AnimAct::STOP},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},   // hold where they are
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = kRobotHoldMs },

    // Beat 3: the mirror image - head left, arms down.
    {   .act        = {AnimAct::POSITION, AnimAct::POSITION},
        .deg        = {kHeadLeftDeg, kArmsDownDeg},
        .speed      = {kRobotHeadDps, kRobotArmsDps},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kHeadServoLeft, kArmsServoDown},
        .servoSpeed = {kHeadServoDps, kArmsServoDps},
        .durationMs = 0 },

    {   .act        = {AnimAct::STOP, AnimAct::STOP},
        .deg        = {0.0f, 0.0f},
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = kRobotHoldMs },
};

// =============================================================================
//  Station 7 - Crowd Cheer Meter
//  A large analogue gauge. The needle (M1, BTS7960 + AS5600, position mode)
//  points to the value the animation controller sends: show intensity 25 %
//  (kMeterFromPct) is the bottom of the scale and anything lower reads as
//  the bottom, 100 % the top (kMeterFullDeg); anything past 100 % reads as
//  full scale. A +-15 deg live wobble keeps it looking like
//  a real measurement (from the original Wiper_Servo_Motor meter); at the
//  ends it stays inside the scale and keeps moving (100 %: 118..133 deg,
//  25 % and below: 0..15 deg). With no
//  controller on the bus (link timed out, autorun on) it plays a demo
//  instead: sweep 0 -> 100 % in ~3 s, rest 1 s, back to 0 in ~3 s, rest 1 s,
//  repeat (kCheerMeterOffline). As soon as the controller talks again the
//  needle follows its value.
//
//  The needle angle is absolute: zero the AS5600 with the needle on the
//  0 % mark ('zero m1', then 'cfg save') - no homing switch needed. Set
//  m1.travelmin/max to 0..kMeterFullDeg as the hard stops.
//
//  The motor drives the needle through a crank hidden in the box: the
//  needle's far left and far right are the crank's two dead centres, 180
//  deg of motor apart, and past either one the needle turns back. Zero
//  sits on the far-left dead centre. Near the far-right dead centre the
//  needle hardly moves (from ~133 to 180 deg it stays on 100, so a wobble
//  up there never showed), so full scale is 133 deg - where the needle,
//  rising, first reaches the 100 mark (checked 2026-12-27). The scale is
//  left linear - no crank correction.
//
//  Every change of reading is one planned S-curve move - eased start, eased
//  landing, then a still hold - and the wobble is small moves of the same
//  kind every ~2.5 s, not a slow sine. This gearmotor cannot crawl smoothly
//  below ~20 deg/s (it stick-slips), so nothing here ever crawls.
//  m1.friction cancels its breakaway so the short slow bits stay clean.
//
//  TUNE: kMeterFullDeg (scale span), kMeterWobbleDeg/Ms, kMeterNeedleDps
//  (top speed), kMeterMoveMs (shortest move - longer = heavier needle).
//  (Program name is "Cheer Meter" so it fits the 21-column screen.)
// =============================================================================
static constexpr float    kMeterFullDeg   = 133.0f;   // motor angle at 100 %: where the
                                                      // needle first reaches 100 (2026-12-27)
static constexpr uint8_t  kMeterFromPct   = 25;       // value at the bottom of the scale
static constexpr float    kMeterWobbleDeg = 15.0f;    // +- live wobble
static constexpr uint32_t kMeterWobbleMs  = 2500;     // ~time between wobble moves
// Full-scale move time = 1.875 x span / top speed: 133 deg at 83.1 = 3.0 s.
static constexpr float    kMeterNeedleDps = 83.1f;    // needle top speed, unscaled
static constexpr uint32_t kMeterMoveMs    = 800;      // shortest needle move

static const AnimStep kCheerMeterSteps[] = {
    {   .label      = "reading",
        .act        = {AnimAct::GAUGE, AnimAct::NONE},
        .deg        = {kMeterFullDeg, 0.0f},   // full scale; value 25-100 % spans it
        .speed      = {kMeterNeedleDps, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = ANIM_FOREVER,
        .wobbleDeg  = {kMeterWobbleDeg, 0.0f},
        .wobbleMs   = kMeterWobbleMs,
        .smoothMs   = kMeterMoveMs,
        .gaugeFromPct = kMeterFromPct },
};

// Offline demo: each beat is the ~3 s sweep plus a 1 s rest at the stop.
static constexpr uint32_t kMeterDemoBeatMs = 4000;
static const OfflineBeat kCheerMeterOffline[] = {
    {100, kMeterDemoBeatMs},
    {  0, kMeterDemoBeatMs},
};

// =============================================================================
//  Station 8 - Lion Tesla Coil (BTS7960 x2)
//  M1 coil lifter is a garage door opener track (BTS7960, AS5600 encoder),
//  homed to its limit switch at startup. M2 lion tilter is a linear
//  actuator (BTS7960) with NO encoder: it is driven open loop, full forward
//  to lift and full reverse to lower, so its moves are timed, not measured.
//  Servos 3 and 4 feed RC-receiver-style switches: ON (1900 us)
//  during lion lift and hold, OFF (1250 us) in every other step. While homing
//  or stopped they sit at their startup angle instead, so set s3.startup and
//  s4.startup to 45 (OFF) on this station.
//
//  The coil runs at kCoilDps in both directions, scaled by show intensity -
//  the crowd drives it - and capped by m1.maxvel. The actuator always runs
//  at full duty, whatever the intensity.
//
//  The tilter is powered ONLY while it moves: full duty for the timed lift
//  and lower, 0 % (no power) in every other step. Its own end-of-travel
//  cutoff can't be trusted - against resistance at the end of the stroke it
//  keeps drawing current - so nothing drives it while it should be still.
//
//  The program opens with "tilt homing", a full retract with the coil
//  homing, which runs once each time the show starts (power-up, show
//  restart, recovery from a fault) - that is the tilter's "home". The show
//  then loops from "coil rising" on and never repeats it: the retract in
//  "lion lowering" already brings the lion home each cycle.
//
//  TUNE on the figure: the coil height (output-shaft degrees from home) and
//  the actuator's full-stroke time, with margin. The shorter that margin, the
//  less time the actuator pushes against its end stop.
// =============================================================================
static constexpr float    kCoilTopDeg  = 3200.0f;             // coil raised, ~44.6 in
                                                              // (2800 deg measured 39 in);
                                                              // = m1.travelmax on the unit
static constexpr float    kCoilCueDeg  = kCoilTopDeg * 0.8f;  // lowering cue
static constexpr float    kCoilDps     = 216.0f;              // deg/s @100 %, up and down
                                                              // (180 + 20 %; lift drive was
                                                              // ~69 % at 180)
static constexpr float    kTiltUp      = 100.0f;              // % duty, extend
static constexpr float    kTiltDown    = -100.0f;             // % duty, retract
static constexpr float    kTiltOff     = 0.0f;                // % duty, no power
static constexpr uint32_t kTiltTravelMs = 4000;               // full stroke (3 s fell short);
                                                              // longer overheats the actuator

// Servo angle maps 0..180 deg onto 1000..2000 us (us = 1000 + deg * 1000/180),
// and is written in whole degrees, so pick angles that land on the pulse
// wanted. The slew is fast enough to step straight between them rather than
// sweep through the receiver's switching threshold.
static constexpr float    kSwitchOff   = 45.0f;               // 1250 us
static constexpr float    kSwitchOn    = 162.0f;              // 1900 us
static constexpr float    kSwitchSlew  = 9000.0f;             // deg/s @100 %

static const AnimStep kLionSteps[] = {
    // Show start only: retract the lion fully (and home the coil, should a
    // restart catch it raised). This also serves as the first rest.
    {   .label      = "tilt homing",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {0.0f, kTiltDown},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = kTiltTravelMs,         // time for a full retract
        .fixedSpeed = {false, true} },

    // ---- the loop starts here (kLionLoopStep) ----------------------------

    // Activation: raise the coil; the lion stays down, unpowered.
    {   .label      = "coil rising",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kCoilTopDeg, kTiltOff},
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
        .fixedSpeed = {false, true},
        .reportEvent = ANIMCOM_EVENT_LION_LIFT },   // crackle starts

    // Lion fully tilted: both RC switches on, and the peak holds for 10 s.
    // The actuator holds its place unpowered.
    {   .label      = "peak hold",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {kCoilTopDeg, kTiltOff},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOn, kSwitchOn},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 10000,
        .fixedSpeed = {false, true} },

    // Deactivation: lower the coil; this step ends as it passes 80 % height.
    {   .label      = "coil lowering",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {0.0f, kTiltOff},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 0,
        .fixedSpeed = {false, true},
        .passMotor  = 1,
        .passDeg    = kCoilCueDeg,
        .reportEvent = ANIMCOM_EVENT_LION_END },    // crackle stops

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

    // If the coil is still descending, wait for it.
    {   .label      = "coil homing",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {0.0f, kTiltOff},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 0,                     // until the coil arrives
        .fixedSpeed = {false, true} },

    // Rest 5 s with both at home and the lion unpowered; then the loop
    // returns to "coil rising".
    {   .label      = "rest",
        .act        = {AnimAct::POSITION, AnimAct::DUTY},
        .deg        = {0.0f, kTiltOff},
        .speed      = {kCoilDps, 0.0f},
        .servoAct   = {ServoAct::MOVE, ServoAct::MOVE},
        .servoDeg   = {kSwitchOff, kSwitchOff},
        .servoSpeed = {kSwitchSlew, kSwitchSlew},
        .durationMs = 5000,                  // time at the bottom
        .fixedSpeed = {false, true} },
};
static constexpr uint8_t kLionLoopStep = 1;   // "coil rising"

// =============================================================================
//  Station 9 - Sign Flipper
//  A figure holding a sign that urges the crowd to cheer. M1 (BTS7960 +
//  AS5600) drives the sign through a crank arm, so it turns continuously -
//  a clone of the cheer meter: speed follows show intensity, capped by
//  m1.maxvel. Velocity only, no homing or zero. M2 and the servos are not
//  fitted.
//
//  TUNE: kSignDps is the 100 % crank speed (one flip cycle per 360 deg).
// =============================================================================
static constexpr float kSignDps = 90.0f;    // deg/s at 100 % intensity

static const AnimStep kSignFlipperSteps[] = {
    {   .act        = {AnimAct::VELOCITY, AnimAct::NONE},
        .deg        = {kSignDps, 0.0f},      // deg/s, scaled by intensity
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = ANIM_FOREVER },
};

// =============================================================================
//  Station 20 - Volcano (stand-alone satellite)
//  A bird flies continuously over a volcano pouring in vinegar and baking
//  soda. M1 is a Roboclaw motor with a quadrature encoder, velocity only, no
//  endstop or homing; M2 and the servos are not fitted.
//
//  This vehicle is not on the main float's bus: it ignores the master and
//  runs from its own knob on a single screen (LocalSpeed). Click = run /
//  stop, turn = speed, 1-10 RPM in 0.5 RPM detents, 3 RPM at power-up.
//  Starts and stops ramp gently at m1.accel (set low), and m1.idle hold
//  makes a stop a ramp down rather than a coast.
//
//  TUNE: kVolcanoSpeed (range / default / knob step); m1.accel (ramp).
// =============================================================================
static constexpr LocalSpeed kVolcanoSpeed = {
    .minRpm = 1.0f, .maxRpm = 10.0f, .defaultRpm = 3.0f, .stepRpm = 0.5f };

static const AnimStep kVolcanoSteps[] = {
    {   .label      = "flying",
        .act        = {AnimAct::VELOCITY, AnimAct::NONE},
        .deg        = {kVolcanoSpeed.maxRpm * 6.0f, 0.0f},   // deg/s at max rpm
        .speed      = {0.0f, 0.0f},
        .servoAct   = {ServoAct::NONE, ServoAct::NONE},
        .servoDeg   = {0.0f, 0.0f},
        .servoSpeed = {0.0f, 0.0f},
        .durationMs = ANIM_FOREVER },
};

// =============================================================================
//  Registry - add a station by adding a row here.
// =============================================================================
static const StationProgram kPrograms[] = {
    {3, "Generator", 100, kGeneratorSteps, (uint8_t)(sizeof(kGeneratorSteps) / sizeof(AnimStep))},
    {4, "Crane",     100, kCraneSteps,     (uint8_t)(sizeof(kCraneSteps)     / sizeof(AnimStep))},
    {5, "Plant",     100, kPlantSteps,     (uint8_t)(sizeof(kPlantSteps)     / sizeof(AnimStep)),
        nullptr, 0, nullptr, 0, 0,
        2},     // two loops in a row that only got round on timeouts: restart and re-home
    {6, "Robot",     100, kRobotSteps,     (uint8_t)(sizeof(kRobotSteps)     / sizeof(AnimStep))},
    {7, "Cheer Meter",  50, kCheerMeterSteps, (uint8_t)(sizeof(kCheerMeterSteps) / sizeof(AnimStep)),
        kCheerMeterOffline, (uint8_t)(sizeof(kCheerMeterOffline) / sizeof(OfflineBeat))},
    {8, "Lion",      100, kLionSteps,      (uint8_t)(sizeof(kLionSteps)      / sizeof(AnimStep)),
        nullptr, 0, nullptr, kLionLoopStep,
        50},    // master 0-100 % plays as 50-100 %: slower risks a coil stall
    {9, "Sign Flipper", 100, kSignFlipperSteps, (uint8_t)(sizeof(kSignFlipperSteps) / sizeof(AnimStep))},
    {20, "Volcano",  50, kVolcanoSteps,    (uint8_t)(sizeof(kVolcanoSteps)    / sizeof(AnimStep)),
        nullptr, 0, &kVolcanoSpeed},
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
