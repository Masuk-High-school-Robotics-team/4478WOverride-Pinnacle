#pragma once

#include "motion/motion.hpp"
#include <cstdint>

motion::Result run_left_route();
motion::Result run_right_route();
motion::Result run_skills_route();

bool auton_cancel_requested();
void auton_delay(std::uint32_t duration_ms);
