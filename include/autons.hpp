#pragma once

#include <cstdint>

struct AutonRoute {
    const char* name;
    std::uint32_t duration_ms;
    void (*run)();
};

extern const AutonRoute auton_route;

bool auton_active();
void auton_delay(std::uint32_t duration_ms);
