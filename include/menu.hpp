#pragma once

void init_brain_menu(const char* program_name, bool show_diagnostics);

// Pass a string literal so LVGL can read it after the caller returns.
void set_brain_status(const char* status);
