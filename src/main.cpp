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
    constexpr double testDistanceInches = 24;
    motion::Options options(7000);
    options.maxVoltage = 4500;
    options.distance.largeTolerance = 0;

    std::printf("LATERAL-TEST distance=%.1f in measurementSign=%.0f outputSign=%.0f "
                "kP=%.3f kI=%.3f kD=%.3f tolerance=%.1f maxVoltage=%.0f timeout=%lu "
                "built=%s %s\n",
                testDistanceInches, motion::config::distanceMeasurementSign,
                motion::config::distanceOutputSign,
                options.distance.kP, options.distance.kI, options.distance.kD,
                options.distance.tolerance, options.maxVoltage,
                static_cast<unsigned long>(options.timeoutMs),
                __DATE__, __TIME__);
    motion::beginAutonomous();
    // run_selected_auton();

    if (!motion::setPose(0, 0, 0)) {
        motion::endAutonomous();
        std::printf("LATERAL-TEST aborted: pose reset failed\n");
        return;
    }

    // Drive forward and back to exercise the lateral distance controller.
    const auto forwardResult = motion::driveDistance(testDistanceInches, options);
    motion::Result returnResult = motion::Result::cancelled;
    if (forwardResult == motion::Result::settled) {
        returnResult = motion::driveDistance(-testDistanceInches, options);
    }
    motion::endAutonomous();

    const auto pose = motion::getPose();
    std::printf("LATERAL-TEST forward=%s return=%s pose=(%.2f,%.2f,%.2f)\n",
                motion::resultName(forwardResult), motion::resultName(returnResult),
                pose.x, pose.y, pose.theta);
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
