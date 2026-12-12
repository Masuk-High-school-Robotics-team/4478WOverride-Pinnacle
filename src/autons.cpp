#include "autons.hpp"
#include "autonfunctions.hpp"
#include "devices.hpp"




//initizale default
mode current_mode = VEX_OVERRIDE;
type current_type = MATCH;
int current_slot = 0; // default to slot 0

// auton route def

//vex override match
void vex_match_slot1() { 
    //put auton code here in future
    pros::lcd::set_text(1, "Running: VEX Match Slot 1"); 

}

void vex_match_slot2() { 

    pros::lcd::set_text(1, "Running: VEX Match Slot 2"); 

}

void vex_match_slot3() { 

    pros::lcd::set_text(1, "Running: VEX Match Slot 3"); 

}

void vex_match_slot4() { 

    pros::lcd::set_text(1, "Running: VEX Match Slot 4"); 

}


//vex overrides skills
void vex_skills_slot1() { 

    pros::lcd::set_text(1, "Running: VEX Skills Slot 1"); 

}

void vex_skills_slot2() { 
    
    pros::lcd::set_text(1, "Running: VEX Skills Slot 2"); 
}

void vex_skills_slot3() { 
    
    pros::lcd::set_text(1, "Running: VEX Skills Slot 3"); 
}

void vex_skills_slot4() { 
    
    pros::lcd::set_text(1, "Running: VEX Skills Slot 4"); 
}


//RECF pinnacle match
void recf_match_slot1() { 
    
    pros::lcd::set_text(1, "Running: RECF Match Slot 1"); 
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

void recf_match_slot2() { 
    
    pros::lcd::set_text(1, "Running: RECF Match Slot 2"); 
    //chassis.moveToPoint(0, 48, 10000);
    turntoPID( 90);
}
void recf_match_slot3() { 
    
    pros::lcd::set_text(1, "Running: RECF Match Slot 3"); 

}

void recf_match_slot4() { 
    
    pros::lcd::set_text(1, "Running: RECF Match Slot 4"); 

}


//RECF pinnacle skills
void recf_skills_slot1() {
    
    pros::lcd::set_text(1, "Running: RECF Skills Slot 1"); 

    driveForward(5, 100);
    cascadeUp(600);
    pros::delay(2000);
    clawOpen();
    pros::delay(2000);
    driveBackward(5, 100);
    

    

}

void recf_skills_slot2() {
    
    pros::lcd::set_text(1, "Running: RECF Skills Slot 2"); 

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

void recf_skills_slot3() {
    
    pros::lcd::set_text(1, "Running: RECF Skills Slot 3"); 

}

void recf_skills_slot4() {

     pros::lcd::set_text(1, "Running: RECF Skills Slot 4"); 

}


//16 slot matrix
//Leave unused slots with "" and nullptr
autonSlot autons[2][2][4] = {
    // mode 0: VEX_OVERRIDE
    {
        // type 0: MATCH
        {
            {"VEX Match Slot 1", vex_match_slot1},
            {"VEX Match Slot 2", vex_match_slot2},
            {"VEX Match Slot 3", vex_match_slot3},
            {"VEX Match Slot 4", vex_match_slot4},
        },
        // type 1: SKILLS
        {
            {"VEX Skills Slot 1", vex_skills_slot1},
            {"VEX Skills Slot 2", vex_skills_slot2},
            {"", nullptr}, //empty slot 3
            {"", nullptr}  //empty slot 4
        }
    },
    // mode 1: RECF_PINNACLE
    {
        // type 0: MATCH
        {
            {"RECF Match Slot 1", recf_match_slot1},
            {"RECF Match Slot 2", recf_match_slot2},
            {"", nullptr},
            {"", nullptr}
        },
        // type 1: SKILLS
        {
            {"RECF Skills Slot 1", recf_skills_slot1},
            {"", nullptr},
            {"", nullptr},
            {"", nullptr}
        }
    }
};


//auton execution

void run_selected_auton() {
    //fetch slot
    autonSlot selected = autons[current_mode][current_type][current_slot];

    // saftey thing so it only excetues if the function pointer is not null
    if (selected.auton_fn != nullptr) {
        selected.auton_fn();
    } else {
        pros::lcd::set_text(1, "WARNING: Selected slot is empty!");
    }
}