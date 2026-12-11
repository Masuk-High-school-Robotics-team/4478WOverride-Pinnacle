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
    auton_delay(650);
    driveInch(-27.5);
    cascadeDown(100);
    turntoPID(177);

    driveInch(16.25);
    auton_delay(100);
    clawToggle();
    auton_delay(100);
    cascadeUp(250);
    driveInch(-16.5);

    turntoPID(88);
    cascadeUp(1450);
    auton_delay(250);
    driveInch(26.6);
    auton_delay(1000);
    cascadeDown(770);
    clawToggle();
    driveInch(-7.6);
}

} // namespace

const AutonRoute auton_route{"4478W Left Auton", 15000, run_left_route};
