#pragma once

#include "devices.hpp"
#include <functional>

// Run both actions in parallel and wait for them to finish. Capture local
// values by value in the background action, which runs on a separate task.
bool runTogether(std::function<void()> background, const std::function<void()>& foreground);
void stopAutonActions();

// Existing route helpers that use the controllers in motion/motion.hpp.
void drivePID(double target);          // motor degrees, positive = forward
void turnPID(double target);           // relative degrees, positive = right
void turntoPID(double targetHeading);  // absolute heading, 0-360
void driveInch(double inches);         // inches, positive = forward

// Simple Drivetrain Functions (Motor degrees or time)
void driveForward(double degrees, int velocity = 100);
void driveBackward(double degrees, int velocity = 100);
void turnLeft(double degrees, int velocity = 100);
void turnRight(double degrees, int velocity = 100);

void driveTime(int timeMs, int velocity = 100);
void turnTime(int timeMs, int velocity = 100);
void driveStop(pros::motor_brake_mode_e brakeMode);

// Simple Pneumatic Claw Functions
void clawOpen();
void clawClose();
void clawToggle();

// Cascade lift functions (motor degrees or time)
void cascadeUp(double degrees, int velocity = 200);
void cascadeDown(double degrees, int velocity = 200);
void cascadeTime(int timeMs, int velocity = 100);
void cascadeStop();
