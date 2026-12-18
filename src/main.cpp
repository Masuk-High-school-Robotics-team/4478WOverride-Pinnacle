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
    stopAutonActions();

}




void competition_initialize() {
    disabled();
}


void autonomous() {
    constexpr double testHeading = 90;
    const motion::Options options(3500);

    std::printf("ANGULAR-TEST target=%.1f deg outputSign=%.0f "
                "kP=%.3f kI=%.3f kD=%.3f dFilterMs=%.0f tolerance=%.1f settleMs=%lu "
                "iLimit=%.0f minTurnVoltage=%.0f maxVoltage=%.0f acceleration=%.0f "
                "timeout=%lu built=%s %s\n",
                testHeading, motion::config::clockwiseOutputSign,
                options.turn.kP, options.turn.kI, options.turn.kD,
                1000 * options.turn.derivativeFilter, options.turn.tolerance,
                static_cast<unsigned long>(options.turn.settleMs),
                options.turn.integralLimit, motion::config::turnMinVoltage,
                motion::config::turnMaxVoltage,
                motion::config::turnAcceleration,
                static_cast<unsigned long>(options.timeoutMs),
                __DATE__, __TIME__);
    motion::beginAutonomous();
    stopAutonActions();
    // run_selected_auton();

    if (!motion::setPose(0, 0, 0)) {
        motion::endAutonomous();
        std::printf("ANGULAR-TEST aborted: pose reset failed\n");
        return;
    }

    const auto result = motion::turnToHeading(testHeading, options);
    motion::endAutonomous();
    std::printf("ANGULAR-TEST result=%s finalHeading=%.2f\n",
                motion::resultName(result), static_cast<double>(motion::getPose().theta));
}



void opcontrol() {


    motion::driverTakeover();
    stopAutonActions();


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
