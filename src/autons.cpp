#include "autons.hpp"
#include "autonfunctions.hpp"

namespace {

void run_skills_route() {
    // RECF Skills Slot 1 from main.
    driveForward(5, 100);
    cascadeUp(600);
    pros::delay(2000);
    clawOpen();
    pros::delay(2000);
    driveBackward(5, 100);
}

} // namespace

const AutonRoute auton_route{"4478W Skills Auton", run_skills_route};
