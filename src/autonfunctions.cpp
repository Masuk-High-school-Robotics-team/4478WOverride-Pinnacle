#include "autonfunctions.hpp"
#include "autons.hpp"
#include "motion/motion.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <utility>

namespace {

constexpr std::uint32_t distanceTimeoutMs = 5000;
constexpr std::uint32_t turnTimeoutMs = 3500;

pros::Mutex actionMutex;
std::function<void()> backgroundAction;
pros::task_t backgroundTask = nullptr;
std::atomic<bool> backgroundFinished{false};
std::uint32_t actionId = 0;

void clearBackgroundTask() {
    if (backgroundTask) {
        pros::c::task_delete(backgroundTask);
        backgroundTask = nullptr;
    }
    backgroundAction = nullptr;
}

void runBackgroundAction(void*) {
    // Wait for the caller to store our handle before starting the action.
    if (!pros::c::task_notify_take(true, 1000)) return;
    backgroundAction();
    backgroundFinished = true;
    // Keep the task handle valid until the caller or competition callback reaps it.
    pros::c::task_suspend(nullptr);
}

void waitDriveMotors() {
    auton_delay(50); // Let the motors register the command before polling velocity.
    while (!auton_cancel_requested() &&
           (std::abs(left_mg.get_actual_velocity()) > 1 || std::abs(right_mg.get_actual_velocity()) > 1)) {
        auton_delay(20);
    }
}

void moveCascade(double degrees, int velocity) {
    constexpr int maxRpm = 200; // Green motor cartridges.
    const int rpm = std::abs(std::clamp(velocity, -maxRpm, maxRpm));
    if (!std::isfinite(degrees) || degrees == 0 || rpm == 0 || auton_cancel_requested()) return;

    auto targets = lift.get_position_all();
    if (targets.empty()) return;
    for (double& target : targets) {
        target += degrees;
        if (!std::isfinite(target)) return;
    }
    if (lift.move_relative(degrees, rpm) == PROS_ERR) {
        cascadeStop();
        return;
    }

    const double tolerance = std::min(5.0, std::abs(degrees) / 2);
    const double travelMs = 1000 * std::abs(degrees) / (6 * rpm);
    const double timeoutMs = 1500 + 2 * travelMs;
    const auto started = pros::millis();
    while (!auton_cancel_requested() && pros::millis() - started < timeoutMs) {
        const auto positions = lift.get_position_all();
        if (positions.size() != targets.size()) break;
        const bool reached = std::equal(positions.begin(), positions.end(), targets.begin(),
                                       [tolerance](double position, double target) {
                                           return std::abs(position - target) <= tolerance;
                                       });
        if (reached) break;
        auton_delay(20);
    }
    cascadeStop();
}

} // namespace

bool runTogether(std::function<void()> background, const std::function<void()>& foreground) {
    if (!background || !foreground || auton_cancel_requested()) return false;

    std::uint32_t startedAction;
    {
        const std::lock_guard lock(actionMutex);
        if (backgroundTask || auton_cancel_requested()) return false;
        backgroundAction = std::move(background);
        backgroundFinished = false;
        backgroundTask = pros::c::task_create(runBackgroundAction, nullptr, TASK_PRIORITY_DEFAULT - 1,
                                              TASK_STACK_DEPTH_DEFAULT, "Auton parallel action");
        if (!backgroundTask) {
            clearBackgroundTask();
            return false;
        }
        startedAction = ++actionId;
        pros::c::task_notify(backgroundTask);
    }

    foreground();
    for (;;) {
        {
            const std::lock_guard lock(actionMutex);
            if (actionId != startedAction || !backgroundTask) return false;
            const bool cancelled = auton_cancel_requested();
            if (backgroundFinished || cancelled) {
                clearBackgroundTask();
                if (cancelled) cascadeStop();
                return !cancelled;
            }
        }
        auton_delay(5);
    }
}

void stopAutonActions() {
    const std::lock_guard lock(actionMutex);
    clearBackgroundTask();
    cascadeStop();
}

void drivePID(double target) {
    driveInch(motion::motorRotationsToInches(target / 360, motion::config::wheelDiameter,
                                            motion::config::wheelRpm));
}

void turnPID(double target) {
    motion::turnBy(target, motion::Options(turnTimeoutMs));
}

void turntoPID(double targetHeading) {
    motion::turnToHeading(targetHeading, motion::Options(turnTimeoutMs));
}

void driveInch(double inches) {
    motion::driveDistance(inches, motion::Options(distanceTimeoutMs));
}

void driveBackward(double degrees, int velocity) {
    if (auton_cancel_requested()) return;
    left_mg.move_relative(std::abs(degrees), std::abs(velocity));
    right_mg.move_relative(std::abs(degrees), std::abs(velocity));
    waitDriveMotors();
}


void driveForward(double degrees, int velocity) {
    if (auton_cancel_requested()) return;
    left_mg.move_relative(-std::abs(degrees), std::abs(velocity));
    right_mg.move_relative(-std::abs(degrees), std::abs(velocity));
    //waitDriveMotors();
}


void turnLeft(double degrees, int velocity) {
    if (auton_cancel_requested()) return;
    left_mg.move_relative(-std::abs(degrees), std::abs(velocity));
    right_mg.move_relative(std::abs(degrees), std::abs(velocity));
    waitDriveMotors();
}


void turnRight(double degrees, int velocity) {
    if (auton_cancel_requested()) return;
    left_mg.move_relative(std::abs(degrees), std::abs(velocity));
    right_mg.move_relative(-std::abs(degrees), std::abs(velocity));
    waitDriveMotors();
}


void driveTime(int timeMs, int velocity) {
    if (auton_cancel_requested()) return;
    left_mg.move(velocity);
    right_mg.move(velocity);
    auton_delay(timeMs);
    driveStop(pros::E_MOTOR_BRAKE_COAST);
}


void turnTime(int timeMs, int velocity) {
    if (auton_cancel_requested()) return;
    left_mg.move(velocity);
    right_mg.move(-velocity);
    auton_delay(timeMs);
    driveStop(pros::E_MOTOR_BRAKE_COAST);
}


void driveStop(pros::motor_brake_mode_e brakeMode) {
    left_mg.set_brake_mode(brakeMode);
    right_mg.set_brake_mode(brakeMode);
    left_mg.brake();
    right_mg.brake();
}



void clawOpen() {
    if (auton_cancel_requested()) return;
    //claw.set_value(false);
    claw.extend();
}

void clawClose() {
    if (auton_cancel_requested()) return;
    claw.set_value(true);
}

void clawToggle() {
    if (auton_cancel_requested()) return;
    claw.toggle();
}

void cascadeUp(double degrees, int velocity) {
    // The autons lift uses negative encoder travel to go up.
    moveCascade(-std::abs(degrees), velocity);
}

void cascadeDown(double degrees, int velocity) {
    if (auton_cancel_requested() || !std::isfinite(degrees)) return;
    const double position = lift.get_position();
    if (!std::isfinite(position)) return;
    const double available = std::max(0.0, -position);
    moveCascade(std::min(std::abs(degrees), available), velocity);
}

void cascadeTime(int timeMs, int velocity) {
    if (timeMs <= 0 || auton_cancel_requested()) return;
    lift.move(velocity);
    auton_delay(timeMs);
    cascadeStop();
}

void cascadeStop() {
    lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.brake();
}
