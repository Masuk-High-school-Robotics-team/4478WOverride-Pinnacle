#include "autons.hpp"
#include "autonfunctions.hpp"

void run_left_route() {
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

void run_right_route() {
    turntoPID(90);
}

void run_skills_route() {
    // RECF Skills Slot 1 from main.
    driveForward(5, 100);
    cascadeUp(600);
    auton_delay(2000);
    clawOpen();
    auton_delay(2000);
    driveBackward(5, 100);
}
