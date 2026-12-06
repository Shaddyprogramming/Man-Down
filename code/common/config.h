// =============================================================================
//  config.h  -  Single entry point for every tunable of the man-down demo
// -----------------------------------------------------------------------------
//  Rule from the brief: no magic numbers in code. Every pin, threshold, timer
//  and name lives here. To keep the file readable it is split by area; include
//  only this header, never the section files directly.
//
//    config/cfg_network.h   radio channel, MAC addresses, QoS, liveness
//    config/cfg_roster.h    tags on shift: id, MAC, name, zone
//    config/cfg_tag.h       bracelet (ESP32-C3): pins, IMU, decision, FSM, LED
//    config/cfg_central.h   central (ESP32 DevKit): pins, risk, SD, tasks
//    config/cfg_receiver.h  receiver (ESP8266): pins, LCD, buzzer, LEDs
//    config/cfg_zones.h     store zones, zone anchors, zone tracker tuning
//    config/cfg_anchor.h    zone anchor firmware
//
//  Platform-neutral: compiles on ESP32, ESP8266 and the host (unit tests).
//  Change pins only when the hardware team announces it.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "blink_pattern.h"

#include "config/cfg_network.h"
#include "config/cfg_roster.h"
#include "config/cfg_tag.h"
#include "config/cfg_central.h"
#include "config/cfg_receiver.h"
#include "config/cfg_zones.h"
#include "config/cfg_anchor.h"
