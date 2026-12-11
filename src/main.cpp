#include "main.h"
#include "autons.hpp"
#include "menu.hpp"
#include "devices.hpp"
#include "motion/motion.hpp"
#include <cstdio>

using namespace pros;

void initialize() {
    // LVGL menu owns the brain screen; do not initialize LLEMU over it.
    init_brain_menu();
    motion::initialize();
    lift.tare_position_all();

}


void disabled() { 

    motion::endAutonomous(); 

}




void competition_initialize() {

}


void autonomous() {

    motion::Options options(5000);
    options.turn.kP = 1.6;
    // The final turn sets the ending heading after the position check.
    options.headingHold.tolerance = 10;

    std::printf("COORDINATE-POSE-TEST target=(17,17,-45) turnP=%.1f driveHeadingTol=%.0f "
                "clockwiseSign=%.0f built=%s %s\n",
                options.turn.kP, options.headingHold.tolerance,
                motion::config::clockwiseOutputSign, __DATE__, __TIME__);
    motion::beginAutonomous();
    // run_selected_auton();

    if (!motion::setPose(0, 0, 0)) {
        motion::endAutonomous();
        std::printf("COORDINATE-POSE-TEST aborted: pose reset failed\n");
        return;
    }

    // Turn right about 45 degrees, drive about 24 inches, then turn left about 90 degrees.
    const auto result = motion::moveToPose(17, 17, -45, options);
    motion::endAutonomous();

    const auto pose = motion::getPose();
    std::printf("COORDINATE-POSE-TEST result=%s pose=(%.2f,%.2f,%.2f)\n",
                motion::resultName(result), pose.x, pose.y, pose.theta);


}



void opcontrol() {


    motion::driverTakeover();


    while (true) {

        int leftY = controller1.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller1.get_analog(E_CONTROLLER_ANALOG_RIGHT_Y);
        motion::tank(-leftY, -rightY);

        if (controller1.get_digital_new_press(E_CONTROLLER_DIGITAL_R1)) claw.toggle();
        if (controller1.get_digital(E_CONTROLLER_DIGITAL_L1)) {
            lift.move(127);
        } else if (controller1.get_digital(E_CONTROLLER_DIGITAL_L2)) {
            lift.move(-127);
        } else {
            lift.set_brake_mode(E_MOTOR_BRAKE_HOLD);
            lift.brake();
        }
        if (controller1.get_digital(E_CONTROLLER_DIGITAL_R2)) {
            toggle.move(25);
        } else {
            toggle.set_brake_mode(E_MOTOR_BRAKE_COAST);
            toggle.brake();
        }
        delay(25);
    }
}
