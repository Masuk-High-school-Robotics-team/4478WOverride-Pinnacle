#include "main.h"
#include "devices.hpp"
#include "menu.hpp"

using namespace pros;

namespace {

void stop_drive() {
    chassis.tank(0, 0);
    lift.set_brake_mode(E_MOTOR_BRAKE_HOLD);
    lift.brake();
    toggle.set_brake_mode(E_MOTOR_BRAKE_COAST);
    toggle.brake();
}

} // namespace

void initialize() {
    init_brain_menu("4478W Drive", false);
    chassis.calibrate();
    set_brain_status("Drive ready");
}

void competition_initialize() {}

void autonomous() {}

void disabled() {
    stop_drive();
    set_brain_status("Drive disabled");
}

void opcontrol() {
    lift.tare_position();

    while (true) {
        if (controller1.is_connected() != 1) {
            stop_drive();
            set_brain_status("Controller disconnected");
            delay(25);
            continue;
        }

        set_brain_status("Driver control");
        const int leftY = controller1.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
        const int rightY = controller1.get_analog(E_CONTROLLER_ANALOG_RIGHT_Y);
        chassis.tank(leftY, rightY);

        if (controller1.get_digital_new_press(E_CONTROLLER_DIGITAL_R1)) {
            claw.toggle();
        }

        if (controller1.get_digital(E_CONTROLLER_DIGITAL_L1)) {
            if (lift.get_position() < 0) {
                lift.move(127);
            } else {
                lift.brake();
            }
        } else if (controller1.get_digital(E_CONTROLLER_DIGITAL_L2)) {
            lift.move(-127);
        } else {
            lift.set_brake_mode(E_MOTOR_BRAKE_HOLD);
            lift.brake();
        }

        if (controller1.get_digital(E_CONTROLLER_DIGITAL_R2)) {
            toggle.move(32);
        } else {
            toggle.set_brake_mode(E_MOTOR_BRAKE_COAST);
            toggle.brake();
        }

        delay(25);
    }
}
