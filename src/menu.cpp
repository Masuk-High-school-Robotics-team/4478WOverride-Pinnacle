#include "menu.hpp"
#include "devices.hpp"
#include "liblvgl/lvgl.h"
#include "motion/motion.hpp"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

struct ExpectedDevice {
    const char* name;
    pros::c::v5_device_e_t type;
};

constexpr int port_count = 21;
ExpectedDevice expected_hardware[port_count + 1]{};
std::atomic<const char*> program_status{"Calibrating IMU"};
lv_obj_t* status_label;
lv_obj_t* battery_label;
lv_obj_t* pose_label;
lv_obj_t* hardware_label;
lv_obj_t* list_container;
lv_obj_t* debug_row_labels[port_count];

struct MenuOptions {
    const char* program_name;
    bool show_diagnostics;
};

void expect_motors(const pros::MotorGroup& motors, const char* name) {
    for (const auto configured_port : motors.get_port_all()) {
        const int port = std::abs(configured_port);
        if (port >= 1 && port <= port_count) {
            expected_hardware[port] = {name, pros::c::E_DEVICE_MOTOR};
        }
    }
}

const char* device_name(pros::c::v5_device_e_t type) {
    switch (type) {
        case pros::c::E_DEVICE_MOTOR: return "Motor";
        case pros::c::E_DEVICE_RADIO: return "VEX radio";
        case pros::c::E_DEVICE_IMU: return "Inertial sensor";
        case pros::c::E_DEVICE_ROTATION: return "Rotation sensor";
        default: return "Device";
    }
}

void format_value(char (&buffer)[16], double value, int precision) {
    if (std::isfinite(value)) {
        std::snprintf(buffer, sizeof(buffer), "%.*f", precision, value);
    } else {
        std::snprintf(buffer, sizeof(buffer), "--");
    }
}

void update_debug_hardware() {
    const bool show_rows = !lv_obj_has_flag(list_container, LV_OBJ_FLAG_HIDDEN);
    int problems = 0;
    int y = 0;
    for (int port = 1; port <= port_count; ++port) {
        const auto type = pros::c::get_plugged_type(port);
        const auto& expected = expected_hardware[port];
        const bool wrong_type = expected.name && type != expected.type;
        problems += wrong_type;
        if (!show_rows) continue;

        auto* row = debug_row_labels[port - 1];
        if (!expected.name && type == pros::c::E_DEVICE_NONE) {
            lv_obj_add_flag(row, LV_OBJ_FLAG_HIDDEN);
            continue;
        }

        const char* name = expected.name ? expected.name : device_name(type);
        char text[96];
        if (wrong_type) {
            const char* problem = type == pros::c::E_DEVICE_NONE ? "Disconnected" : "Wrong device";
            std::snprintf(text, sizeof(text), "Port %d  %s  |  %s", port, name, problem);
        } else if (type == pros::c::E_DEVICE_MOTOR) {
            char temperature[16];
            char position[16];
            format_value(temperature, pros::c::motor_get_temperature(port), 0);
            format_value(position, pros::c::motor_get_position(port), 2);
            std::snprintf(text, sizeof(text), "Port %d  %s  |  %s C  |  Pos %s", port, name,
                          temperature, position);
        } else {
            std::snprintf(text, sizeof(text), "Port %d  %s", port, name);
        }

        lv_obj_remove_flag(row, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(row, 0, y);
        lv_label_set_text(row, text);
        y += 24;
    }

    if (problems == 0) {
        lv_label_set_text(hardware_label, "Hardware: all expected devices connected");
    } else {
        lv_label_set_text_fmt(hardware_label, "Hardware: check %d expected port(s)", problems);
    }
}

void refresh_telemetry(lv_timer_t*) {
    lv_label_set_text_static(status_label, program_status.load());

    char battery[16];
    char x[16];
    char y[16];
    char heading[16];
    char imu_heading[16];
    char text[112];
    const auto pose = motion::getPose();
    format_value(battery, pros::battery::get_capacity(), 0);
    format_value(x, pose.x, 1);
    format_value(y, pose.y, 1);
    format_value(heading, pose.theta, 1);
    format_value(imu_heading, imu.get_heading(), 1);

    std::snprintf(text, sizeof(text), "Bat: %s%%", battery);
    lv_label_set_text(battery_label, text);
    std::snprintf(text, sizeof(text), "X %s in    Y %s in    Heading %s deg    IMU %s deg", x, y, heading,
                  imu_heading);
    lv_label_set_text(pose_label, text);
    update_debug_hardware();
}

void toggle_diagnostics(lv_event_t* event) {
    auto* label = static_cast<lv_obj_t*>(lv_event_get_user_data(event));
    if (lv_obj_has_flag(list_container, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_remove_flag(list_container, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text_static(label, "< Back");
        update_debug_hardware();
    } else {
        lv_obj_add_flag(list_container, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text_static(label, "DEBUG");
    }
}

void create_screen(lv_timer_t* timer) {
    const auto& options = *static_cast<MenuOptions*>(lv_timer_get_user_data(timer));
    expect_motors(left_mg, "Left drive");
    expect_motors(right_mg, "Right drive");
    expect_motors(lift, "Cascade lift");
    expect_motors(toggle, "Toggle");
    expected_hardware[imu.get_port()] = {"Inertial sensor", pros::c::E_DEVICE_IMU};

    auto* screen = lv_obj_create(nullptr);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    auto* title = lv_label_create(screen);
    lv_label_set_text_static(title, options.program_name);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 15, 12);

    battery_label = lv_label_create(screen);
    lv_obj_align(battery_label, LV_ALIGN_TOP_RIGHT, options.show_diagnostics ? -15 : -112, 12);

    if (!options.show_diagnostics) {
        auto* debug_button = lv_button_create(screen);
        lv_obj_set_size(debug_button, 90, 34);
        lv_obj_align(debug_button, LV_ALIGN_TOP_RIGHT, -10, 5);
        auto* debug_label = lv_label_create(debug_button);
        lv_label_set_text_static(debug_label, "DEBUG");
        lv_obj_center(debug_label);
        lv_obj_add_event_cb(debug_button, toggle_diagnostics, LV_EVENT_CLICKED, debug_label);
    }

    auto* line = lv_obj_create(screen);
    lv_obj_set_size(line, 480, 2);
    lv_obj_set_pos(line, 0, 42);

    status_label = lv_label_create(screen);
    lv_obj_set_pos(status_label, 15, 49);
    pose_label = lv_label_create(screen);
    lv_obj_set_pos(pose_label, 15, 72);
    hardware_label = lv_label_create(screen);
    lv_obj_set_pos(hardware_label, 15, 95);

    list_container = lv_obj_create(screen);
    lv_obj_set_size(list_container, 450, 111);
    lv_obj_align(list_container, LV_ALIGN_BOTTOM_MID, 0, -6);
    lv_obj_set_scroll_dir(list_container, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(list_container, LV_SCROLLBAR_MODE_AUTO);

    for (auto*& row : debug_row_labels) {
        row = lv_label_create(list_container);
        lv_obj_remove_flag(row, LV_OBJ_FLAG_CLICKABLE);
    }
    if (!options.show_diagnostics) lv_obj_add_flag(list_container, LV_OBJ_FLAG_HIDDEN);

    refresh_telemetry(timer);
    lv_screen_load(screen);
    lv_timer_set_cb(timer, refresh_telemetry);
}

} // namespace

void init_brain_menu(const char* program_name, bool show_diagnostics) {
    // Build and update widgets on the LVGL task, alongside touch handling.
    static MenuOptions options{program_name, show_diagnostics};
    lv_timer_create(create_screen, 300, &options);
}

void set_brain_status(const char* status) {
    program_status.store(status);
}
