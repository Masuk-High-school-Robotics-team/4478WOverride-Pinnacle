#include "autons.hpp"
#include "autonfunctions.hpp"

void run_left_route() {
    cascadeUp(600);
    driveInch(17.25);
    turntoPID(86.5);
    cascadeUp(1200);
    driveInch(22);
    cascadeDown(3400);
    clawToggle(); //preload pin
    auton_delay(250);
    driveInch(-28.3);
    cascadeDown(400);
    turntoPID(180); //set up for match load

    //matchload 1
    driveInch(12);
    auton_delay(100);
    clawToggle();
    auton_delay(100);
    cascadeUp(600);
    driveInch(-13);

    turntoPID(90);
    cascadeUp(1600);
    auton_delay(250);
    driveInch(27);
    auton_delay(1000);
    cascadeDown(1000);
    clawToggle();
    driveInch(-14);

    //matchload 2
    driveInch(12);
    auton_delay(100);
    clawToggle();
    auton_delay(100);
    cascadeUp(600);
    driveInch(-14);

    turntoPID(90);
    cascadeUp(1600);
    auton_delay(250);
    driveInch(27);
    auton_delay(1000);
    cascadeDown(1000);
    clawToggle();
    driveInch(-14);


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
