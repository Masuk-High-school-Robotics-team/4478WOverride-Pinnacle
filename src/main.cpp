#include "main.h"
#include "autons.hpp"
#include "devices.hpp"
#include "menu.hpp"

void initialize() {
    init_brain_menu(auton_route.name, true);
    chassis.calibrate();
    set_brain_status("Auton ready");
}

void competition_initialize() {}

void disabled() {}

void autonomous() {
    set_brain_status("Auton running");
    auton_route.run();
    set_brain_status("Auton complete");
}

void opcontrol() {
    // PROS uses opcontrol for standalone runs without competition control.
    if (!pros::competition::is_connected()) autonomous();
}
