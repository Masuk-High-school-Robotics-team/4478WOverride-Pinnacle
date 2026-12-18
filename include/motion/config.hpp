#pragma once
#include "motion/control.hpp"

namespace motion::config {
constexpr int imuPort = 14;
constexpr double wheelDiameter = 3.25;
constexpr double wheelRpm = 450;
constexpr double trackWidth = 13.0625;
constexpr std::uint32_t loopMs = 10;
constexpr std::uint32_t telemetryMs = 100;

// Map encoder distance and PID output so positive targets mean physical forward travel.
// Motor direction definitions remain unchanged.
constexpr double distanceMeasurementSign = -1;
constexpr double distanceOutputSign = -1;
// The logged drive test showed heading correction increasing heading error.
constexpr double headingHoldOutputSign = 1;

// Positive left and negative right voltage increase the measured heading.
constexpr double clockwiseOutputSign = 1;

// Same order and gain scale as LemLib. Angular gains still need robot tuning.

// Lateral controller
inline constexpr PIDProfile distance{
    5.871, // proportional gain (kP)
    0.10, // integral gain (kI)
    20, // derivative gain (kD)
    3, // anti windup
    1, // small error range, in inches
    100, // small error range timeout, in milliseconds
    0, // large error range, disabled
    0, // large error range timeout, in milliseconds
    20, // maximum acceleration (slew)
    1000, // integral contribution limit, mV
    0.030 // derivative filter time constant, seconds
};

// Angular correction while driving
inline constexpr PIDProfile headingHold{
    0.846666666667, // proportional gain (kP)
    0, // integral gain (kI)
    8.466666666667, // derivative gain (kD)
    5, // anti windup
    4, // small error range, in degrees
    200, // small error range timeout, in milliseconds
    0, // large error range, in degrees
    0, // large error range timeout, in milliseconds
    0 // maximum acceleration (slew)
};

// Angular controller for turns
inline constexpr PIDProfile turn{
    3, // proportional gain (kP)
    0.065, // integral gain (kI)
    17, // derivative gain (kD)
    5, // anti windup
    1, // small error range, in degrees
    200, // small error range timeout, in milliseconds
    0, // large error range, in degrees
    0, // large error range timeout, in milliseconds
    0, // maximum acceleration (slew)
    2000, // integral contribution limit, mV
    0.030 // derivative filter time constant, seconds
};
constexpr double motorMaxVoltage = 12000; // mV
constexpr double distanceMaxVoltage = 11000; // mV
constexpr double distanceAcceleration = 48000; // mV per second
constexpr double turnMaxVoltage = 6000; // mV
constexpr double turnAcceleration = 60000; // mV per second
constexpr double turnMinVoltage = 2600; // mV to overcome friction near the target
constexpr double turnMinVoltageRange = 5; // degrees from target
constexpr double turnMinVoltageSpeed = 8; // degrees per second
constexpr double pointTolerance = 2; // inches

static_assert(distanceMaxVoltage > 0 && distanceMaxVoltage <= motorMaxVoltage);
static_assert(turnMaxVoltage > 0 && turnMaxVoltage <= motorMaxVoltage);
static_assert(distanceAcceleration > 0 && turnAcceleration > 0);
} // namespace motion::config
