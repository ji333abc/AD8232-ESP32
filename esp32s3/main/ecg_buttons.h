#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool scroll;
    bool paused;
    bool inverted;
} ecg_view_t;

typedef struct {
    bool raw_pressed;
    bool stable_pressed;
    int64_t raw_since_us;
    int64_t pressed_since_us;
} ecg_button_t;

typedef struct {
    ecg_button_t pause;
    ecg_button_t mode;
    ecg_view_t view;
} ecg_buttons_t;

void ecg_buttons_init(ecg_buttons_t *buttons, bool pause_pressed, bool mode_pressed);
// Returns true when a debounced release changes the requested LCD view.
bool ecg_buttons_scan(ecg_buttons_t *buttons, bool pause_pressed, bool mode_pressed, int64_t now_us);
