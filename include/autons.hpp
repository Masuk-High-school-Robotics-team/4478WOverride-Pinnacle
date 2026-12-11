#pragma once

struct AutonRoute {
    const char* name;
    void (*run)();
};

extern const AutonRoute auton_route;
