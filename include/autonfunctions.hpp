#pragma once
#include "devices.hpp"
#include <functional>

// Call from autonomous to run two blocks side by side and wait for both to return.
// Capture local values by value in the first block, which runs on a separate task.
// A false return means the pair could not be started.
bool runTogether(std::function<void()> background, const std::function<void()>& foreground);
// Competition callbacks call this after revoking autonomous drive ownership.
void stopAutonActions();

// Mechanism helpers; drivetrain movement is in motion/motion.hpp.
void clawOpen();
void clawClose();
void clawToggle();
void cascadeUp(double degrees, int velocity = 100);
void cascadeDown(double degrees, int velocity = 100);
void cascadeTime(int timeMs, int velocity = 100);
void cascadeStop();
