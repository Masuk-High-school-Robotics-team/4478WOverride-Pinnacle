#pragma once
#include "motion/config.hpp"
#include "lemlib/pose.hpp"
#include <optional>

namespace motion {
enum class Result { settled, timedOut, cancelled, sensorFault, positionNotReached, invalidOptions };
const char* resultName(Result result);
struct Options {
    explicit Options(std::uint32_t timeoutMs) : timeoutMs(timeoutMs) {}
    std::uint32_t timeoutMs;
    PIDProfile distance = config::distance;
    PIDProfile headingHold = config::headingHold;
    PIDProfile turn = config::turn;
    // Overrides apply to every stage of a command. Empty values use each stage's defaults.
    std::optional<double> maxVoltage;
    std::optional<double> acceleration;
    double pointTolerance = config::pointTolerance;
    bool telemetry = true;
};
bool initialize();
// Give motion commands drivetrain access for a route. The optional callback
// must be safe to poll during a command and returns true to cancel the route.
void beginAutonomous(bool (*cancelRequested)() = nullptr);
void endAutonomous();
void driverTakeover();
void tank(int left, int right);
void stop();
bool setPose(double x, double y, double heading);
lemlib::Pose getPose();
const char* status();
Result driveDistance(double inches, const Options& options);
Result turnToHeading(double degrees, const Options& options);
Result turnBy(double degrees, const Options& options);
Result moveToPoint(double x, double y, const Options& options);
Result moveToPose(double x, double y, double heading, const Options& options);
} // namespace motion
