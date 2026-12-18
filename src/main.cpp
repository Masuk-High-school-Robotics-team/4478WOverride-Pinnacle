#include "main.h"
#include "autonfunctions.hpp"
#include "autons.hpp"
#include "devices.hpp"
#include "menu.hpp"
#include "motion/motion.hpp"

#include <algorithm>
#include <atomic>

namespace {

constexpr std::uint32_t poll_interval_ms = 10;
constexpr std::uint32_t countdown_ms = 10;
constexpr char ready_status[] = "Left: Left   Up: Skills   Right: Right   Down: Stop";
std::atomic<bool> cancelled{false};

struct Selection {
    pros::controller_digital_e_t button;
    const char* countdown_status;
    const char* running_status;
    motion::Result (*run)();
};

constexpr Selection selections[] = {
    {pros::E_CONTROLLER_DIGITAL_LEFT, "Left starts in 3s", "Left running", run_left_route},
    {pros::E_CONTROLLER_DIGITAL_UP, "Skills starts in 3s", "Skills running", run_skills_route},
    {pros::E_CONTROLLER_DIGITAL_RIGHT, "Right starts in 3s", "Right running", run_right_route},
};

void stop_motors() {
    motion::endAutonomous();
    stopAutonActions();
    toggle.brake();
}

unsigned read_selection_buttons() {
    unsigned buttons = 0;
    for (unsigned i = 0; i < sizeof(selections) / sizeof(selections[0]); ++i) {
        if (controller1.get_digital(selections[i].button) == 1) buttons |= 1U << i;
    }
    return buttons;
}

void run_selection(const Selection& selection) {
    cancelled = false;
    set_brain_status(selection.countdown_status);
    auton_delay(countdown_ms);
    auto result = motion::Result::cancelled;
    if (!auton_cancel_requested()) {
        set_brain_status(selection.running_status);
        motion::beginAutonomous(auton_cancel_requested);
        result = selection.run();
    }

    if (auton_cancel_requested() || result == motion::Result::cancelled) {
        stop_motors();
        set_brain_status("Auton stopped");
    } else {
        motion::endAutonomous();
        stopAutonActions();
        set_brain_status(result == motion::Result::settled ? "Auton complete"
                                                          : motion::resultName(result));
    }
}

} // namespace

bool auton_cancel_requested() {
    if (!cancelled && (controller1.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN) == 1 ||
                       controller1.is_connected() == 0 || pros::competition::is_disabled()))
        cancelled = true;
    return cancelled;
}

void auton_delay(std::uint32_t duration_ms) {
    const auto started_at = pros::millis();
    while (!auton_cancel_requested()) {
        const auto elapsed = pros::millis() - started_at;
        if (elapsed >= duration_ms) break;
        pros::delay(std::min(poll_interval_ms, duration_ms - elapsed));
    }
}

void initialize() {
    init_brain_menu("4478W Autons", true);
    motion::initialize();
    lift.tare_position_all();
    set_brain_status(ready_status);
}

void competition_initialize() {}

void disabled() {
    stop_motors();
    set_brain_status("Auton disabled");
}

void autonomous() {}

void opcontrol() {
    set_brain_status(ready_status);
    unsigned previous = read_selection_buttons();
    while (true) {
        const unsigned buttons = read_selection_buttons();
        const unsigned pressed = buttons & ~previous;
        previous = buttons;
        for (unsigned i = 0; i < sizeof(selections) / sizeof(selections[0]); ++i) {
            if (pressed == (1U << i)) {
                run_selection(selections[i]);
                previous = read_selection_buttons();
                break;
            }
        }
        pros::delay(poll_interval_ms);
    }
}
