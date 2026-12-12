#pragma once

#include <cstdint>

void run_left_route();
void run_right_route();
void run_skills_route();

bool auton_cancel_requested();
void auton_delay(std::uint32_t duration_ms);
