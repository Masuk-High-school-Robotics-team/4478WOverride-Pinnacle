#include "autons.hpp"
#include "autonfunctions.hpp"

namespace {

void run_right_route() {
    // RECF Match Slot 2 from main currently runs a single turn test.
    turntoPID(90);
}

} // namespace

const AutonRoute auton_route{"4478W Right Auton", run_right_route};
