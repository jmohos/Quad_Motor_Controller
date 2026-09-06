#pragma once
// =============================================================================
//  MotorProfiles.h - complete per-motor configurations for known hardware
//
//  A profile is every setting for one motor channel, captured as code so a
//  board can be configured with one console command instead of a page of
//  cfg set lines:
//
//      preset                       list profiles
//      preset rc-wheelchair m1      load that profile into motor 1
//      cfg save                     persist it
//
//  Loading a profile only fills RAM; nothing is written to flash until
//  cfg save, so a wrong choice costs nothing. Station identity (station,
//  rcaddr, autorun) and servo settings are untouched - a profile describes
//  a motor, not a station.
//
//  Adding hardware means adding a row here, so the values that took a bench
//  session to establish live in the repository rather than in someone's
//  notes.
// =============================================================================
#include <Arduino.h>
#include "Settings.h"

struct MotorProfile {
    const char*   name;          // console key, lowercase, no spaces
    const char*   summary;       // one line shown by 'preset'
    MotorSettings settings;
};

uint8_t             motorProfiles_count();
const MotorProfile* motorProfiles_at(uint8_t index);
const MotorProfile* motorProfiles_find(const char* name);
