#include "autons.hpp"
#include "autonfunctions.hpp"

namespace {

void run_left_route() {
    // RECF Match Slot 1 from main.
    cascadeUp(100);
    driveInch(14.5);
    turntoPID(89);
    cascadeUp(800);
    driveInch(26.5);
    cascadeDown(800);
    clawToggle();
    pros::delay(650);
    driveInch(-27.5);
    cascadeDown(100);
    turntoPID(177);

    driveInch(16.25);
    pros::delay(100);
    clawToggle();
    pros::delay(100);
    cascadeUp(250);
    driveInch(-16.5);

    turntoPID(88);
    cascadeUp(1450);
    pros::delay(250);
    driveInch(26.6);
    pros::delay(1000);
    cascadeDown(770);
    clawToggle();
    driveInch(-7.6);
}

} // namespace

const AutonRoute auton_route{"4478W Left Auton", run_left_route};
