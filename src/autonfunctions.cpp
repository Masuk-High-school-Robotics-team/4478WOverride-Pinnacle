#include "autonfunctions.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <utility>

namespace {
    std::function<void()> backgroundAction;
    pros::task_t backgroundTask = nullptr;
    std::atomic<bool> backgroundFinished{false};

    void clearBackgroundTask() {
        if (backgroundTask) {
            pros::c::task_delete(backgroundTask);
            backgroundTask = nullptr;
        }
        backgroundAction = nullptr;
    }

    void runBackgroundAction(void*) {
        // Wait until the autonomous task has stored our handle for cleanup.
        if (!pros::c::task_notify_take(true, 1000)) return;
        backgroundAction();
        backgroundFinished = true;
        // Keep the handle valid until the caller or competition callback reaps it.
        pros::c::task_suspend(nullptr);
    }

    void moveCascade(double degrees, int velocity) {
        constexpr int maxRpm = 200; // Green motor cartridges.
        const int rpm = std::abs(std::clamp(velocity, -maxRpm, maxRpm));
        if (!std::isfinite(degrees) || degrees == 0 || rpm == 0 ||
            pros::competition::is_disabled()) return;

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
        while (!pros::competition::is_disabled() && pros::millis() - started < timeoutMs) {
            const auto positions = lift.get_position_all();
            if (positions.size() != targets.size()) break;
            const bool reached = std::equal(positions.begin(), positions.end(), targets.begin(),
                                            [tolerance](double position, double target) {
                                                return std::abs(position - target) <= tolerance;
                                            });
            if (reached) break;
            pros::delay(20);
        }
        cascadeStop();
    }
}

bool runTogether(std::function<void()> background, const std::function<void()>& foreground) {
    if (!background || !foreground || backgroundTask || pros::competition::is_disabled()) return false;

    backgroundAction = std::move(background);
    backgroundFinished = false;
    backgroundTask = pros::c::task_create(runBackgroundAction, nullptr, TASK_PRIORITY_DEFAULT - 1,
                                          TASK_STACK_DEPTH_DEFAULT, "Auton parallel action");
    if (!backgroundTask) {
        clearBackgroundTask();
        return false;
    }
    pros::c::task_notify(backgroundTask);

    foreground();
    while (!backgroundFinished) pros::delay(5);
    clearBackgroundTask();
    return true;
}

void stopAutonActions() {
    clearBackgroundTask();
    cascadeStop();
}


void clawOpen() { 

    claw.extend(); 

}
void clawClose() { 

    claw.set_value(true); 

}
void clawToggle() { 

    claw.toggle(); 

}


void cascadeUp(double degrees, int velocity) {
    moveCascade(std::abs(degrees), velocity);
}


void cascadeDown(double degrees, int velocity) {
    moveCascade(-std::abs(degrees), velocity);
}


void cascadeTime(int timeMs, int velocity) {
    lift.move(velocity);
    pros::delay(timeMs);
    cascadeStop();
}


void cascadeStop() {
    lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.brake();
}
