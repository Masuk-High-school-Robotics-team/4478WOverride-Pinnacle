#include "main.h"
#include "autonfunctions.hpp"
#include "autons.hpp"
#include "devices.hpp"
#include "menu.hpp"

#include <algorithm>

namespace {

constexpr std::uint32_t stop_margin_ms = 50;
std::uint32_t launch_time;
bool started = false;

std::uint32_t time_remaining() {
    const auto active_duration = auton_route.duration_ms - stop_margin_ms;
    const auto elapsed = pros::millis() - launch_time;
    return elapsed < active_duration ? active_duration - elapsed : 0;
}

void stop_auton() {
    if (chassis.isInMotion()) chassis.cancelAllMotions();
    driveStop();
    cascadeStop();
    toggle.brake();
}

void run_auton_once() {
    if (started || pros::competition::is_disabled()) return;

    started = true;
    set_brain_status("Auton running");
    auton_route.run();
    stop_auton();
    set_brain_status(time_remaining() > 0 ? "Auton complete" : "Auton time limit reached");
}

} // namespace

bool auton_active() {
    return started && time_remaining() > 0 && !pros::competition::is_disabled();
}

void auton_delay(std::uint32_t duration_ms) {
    const auto wait = std::min(duration_ms, time_remaining());
    if (wait > 0) pros::delay(wait);
}

void initialize() {
    // Timed Run starts this program after the controller countdown. Calibration
    // uses part of the same match period as the route.
    launch_time = pros::millis();
    init_brain_menu(auton_route.name, true);
    chassis.calibrate();
    set_brain_status("Auton ready");
}

void competition_initialize() {}

void disabled() {
    if (started) {
        stop_auton();
        set_brain_status("Auton disabled");
    }
}

void autonomous() {
    run_auton_once();
}

void opcontrol() {
    // A standalone program enters opcontrol when there is no competition signal.
    if (!pros::competition::is_connected()) run_auton_once();
}
