#include "ecg_buttons.h"
#include "board_config.h"

static ecg_button_t initial_button(bool pressed)
{
    // A key already down must be released before its first usable press.
    return (ecg_button_t){.raw_pressed = pressed, .stable_pressed = pressed};
}

void ecg_buttons_init(ecg_buttons_t *buttons, bool pause_pressed, bool mode_pressed)
{
    *buttons = (ecg_buttons_t){
        .pause = initial_button(pause_pressed),
        .mode = initial_button(mode_pressed),
    };
}

typedef enum { PRESS_NONE, PRESS_SHORT, PRESS_LONG } press_t;

static press_t released(ecg_button_t *button, bool pressed, int64_t now_us)
{
    if (pressed != button->raw_pressed) {
        button->raw_pressed = pressed;
        button->raw_since_us = now_us;
    }
    if (pressed == button->stable_pressed ||
        now_us - button->raw_since_us < ECG_BUTTON_DEBOUNCE_MS * 1000) {
        return PRESS_NONE;
    }
    button->stable_pressed = pressed;
    if (pressed) {
        button->pressed_since_us = now_us;
        return PRESS_NONE;
    }
    if (!button->pressed_since_us) {
        return PRESS_NONE;
    }
    const int64_t duration = now_us - button->pressed_since_us;
    if (duration <= ECG_BUTTON_SHORT_PRESS_MAX_MS * 1000) {
        return PRESS_SHORT;
    }
    return duration >= ECG_BUTTON_INVERT_MS * 1000 ? PRESS_LONG : PRESS_NONE;
}

bool ecg_buttons_scan(ecg_buttons_t *buttons, bool pause_pressed, bool mode_pressed, int64_t now_us)
{
    if (released(&buttons->pause, pause_pressed, now_us) == PRESS_SHORT) {
        buttons->view.paused = !buttons->view.paused;
        // Pause wins simultaneous releases. Never replay a mode press across a pause.
        buttons->mode = initial_button(mode_pressed);
        return true;
    }
    if (buttons->view.paused) {
        return false;
    }
    const press_t mode = released(&buttons->mode, mode_pressed, now_us);
    if (mode == PRESS_LONG) {
        buttons->view.inverted = !buttons->view.inverted;
        return true;
    }
    if (mode == PRESS_SHORT) {
        buttons->view.scroll = !buttons->view.scroll;
        return true;
    }
    return false;
}
