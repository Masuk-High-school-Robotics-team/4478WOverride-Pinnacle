#include "autons.hpp"
#include "autonfunctions.hpp"

motion::Result run_left_route() {
    /*
    cascadeUp(600);
    driveInch(17.25);
    turntoPID(86.5);
    cascadeUp(1200);
    driveInch(22);
    cascadeDown(3000);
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
    driveInch(29);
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
    */

    //new pid code for auton
    if (!motion::setPose(0, 0, 0)) return motion::Result::sensorFault;
    auto result = motion::Result::cancelled;

    
    const bool preLoadScore = runTogether(
        [] { cascadeUp(600); },
        [&result] {
            
            result = motion::moveToPose(0, 17.25, 92, motion::Options{5000});
            //if (result != motion::Result::settled) return;

            //result = motion::moveToPose(18, 17.25, 90, motion::Options{5000});
            driveDistance(18, motion::Options{5000});
            cascadeDown(600);
            clawToggle();//open
            
        }
    );
    /*
    if (!preLoadScore) return motion::Result::cancelled;
    if (result != motion::Result::settled) return result;
    */

    motion::driveDistance(-23.75, motion::Options{5000});
    motion::turnBy(92, motion::Options{5000});

    motion::driveDistance(14, motion::Options{1000});
    clawToggle();//close
    cascadeUp(250);
    motion::driveDistance(-12.5, motion::Options{1000});
    motion::turnBy(-92, motion::Options{5000});

    
    const bool backToMatchLoad = runTogether(
        [] { cascadeUp(700); },
        [&result] {
            result = motion::driveDistance(24, motion::Options{3000});
            //if (result != motion::Result::settled) return;

            //result = motion::moveToPose(-2, 0, 0, motion::Options{5000});
            
        }
    );

    cascadeDown(500);
    clawToggle();
    auton_delay(100);
    motion::driveDistance(-10, motion::Options{2000});
    cascadeDown(1200);

    /*
    if (!backToMatchLoad) return motion::Result::cancelled;
    if (result != motion::Result::settled) return result;
    */
    /*
    motion::driveDistance(-19.5, motion::Options{5000});
    motion::turnBy(92, motion::Options{5000});

    motion::driveDistance(17.25, motion::Options{5000});
    clawClose();
    motion::driveDistance(-17.25, motion::Options{5000});
    motion::turnBy(-92, motion::Options{5000});
    */


    return result;
}

motion::Result run_right_route() {
    return motion::turnToHeading(90, motion::Options{3500});
}

motion::Result run_skills_route() {
    // RECF Skills Slot 1 from main.
    driveForward(5, 100);
    cascadeUp(600);
    auton_delay(2000);
    clawOpen();
    auton_delay(2000);
    driveBackward(5, 100);
    return motion::Result::settled;
}
