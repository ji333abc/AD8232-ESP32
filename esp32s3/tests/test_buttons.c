#include <assert.h>

#include "board_config.h"
#include "ecg_buttons.h"

#ifdef NDEBUG
#error "Run button tests with assertions enabled"
#endif

static ecg_buttons_t buttons;
static int64_t now_us;

static unsigned hold(bool pause, bool mode, unsigned ms)
{
    unsigned changes = 0;
    for (unsigned t = 0; t < ms; t += ECG_BUTTON_SCAN_MS) {
        changes += ecg_buttons_scan(&buttons, pause, mode, now_us);
        now_us += ECG_BUTTON_SCAN_MS * 1000;
    }
    return changes;
}

static void test_debounce(void)
{
    ecg_buttons_init(&buttons, true, true);
    assert(hold(true, true, 60) == 0);
    assert(hold(false, false, 60) == 0);
    assert(!buttons.view.scroll && !buttons.view.paused);

    // Contact bounce on both edges must generate exactly one release.
    assert(hold(false, true, 20) == 0);
    assert(hold(false, false, 50) == 0);
    assert(hold(false, true, 80) == 0);
    assert(hold(false, false, 20) == 0);
    assert(hold(false, true, 10) == 0);
    assert(hold(false, false, 30) == 0);
    assert(hold(false, false, 100) == 1);
    assert(buttons.view.scroll && !buttons.view.paused);

    assert(hold(false, true, 800) == 0);
    assert(hold(false, false, 40) == 1);
    assert(!buttons.view.scroll);
    assert(hold(false, true, 810) == 0);
    assert(hold(false, false, 40) == 0);
    assert(hold(true, false, 1000) == 0);
    assert(hold(false, false, 40) == 0);
    assert(!buttons.view.scroll && !buttons.view.paused);
}

static void test_pause(bool scroll)
{
    ecg_buttons_init(&buttons, false, false);
    if (scroll) {
        assert(hold(false, true, 50) == 0);
        assert(hold(false, false, 50) == 1);
    }
    assert(hold(true, false, 50) == 0);
    assert(hold(false, false, 50) == 1);
    assert(buttons.view.paused && buttons.view.scroll == scroll);
    assert(hold(false, true, 50) == 0);
    assert(hold(false, false, 50) == 0);

    // Holding SW3 through resume must not switch modes on the later release.
    assert(hold(true, true, 50) == 0);
    assert(hold(false, true, 50) == 1);
    assert(hold(false, false, 50) == 0);
    assert(!buttons.view.paused && buttons.view.scroll == scroll);

    assert(hold(true, true, 50) == 0);
    assert(hold(false, false, 50) == 1);
    assert(buttons.view.paused && buttons.view.scroll == scroll);
    assert(hold(true, false, 50) == 0);
    assert(hold(false, false, 50) == 1);
    assert(hold(false, true, 50) == 0);
    assert(hold(false, false, 50) == 1);
    assert(!buttons.view.paused && buttons.view.scroll != scroll);
}

static void test_invert(void)
{
    ecg_buttons_init(&buttons, false, true);
    assert(hold(false, true, 1500) == 0);
    assert(hold(false, false, 60) == 0);
    assert(!buttons.view.inverted);
    assert(hold(false, true, 990) == 0);
    assert(hold(false, false, 60) == 0);
    assert(hold(false, true, 1000) == 0);
    assert(hold(false, false, 60) == 1);
    assert(buttons.view.inverted && !buttons.view.scroll);

    assert(hold(false, true, 100) == 0);
    assert(hold(false, false, 60) == 1);
    assert(buttons.view.inverted && buttons.view.scroll);
    assert(hold(true, false, 100) == 0);
    assert(hold(false, false, 60) == 1);
    assert(hold(false, true, 1500) == 0);
    assert(hold(false, false, 60) == 0);
    assert(buttons.view.paused && buttons.view.inverted);
    assert(hold(true, false, 100) == 0);
    assert(hold(false, false, 60) == 1);
    assert(buttons.view.inverted && !buttons.view.paused);
    assert(hold(false, true, 2500) == 0);
    assert(hold(false, false, 60) == 1);
    assert(!buttons.view.inverted && buttons.view.scroll);
}

int main(void)
{
    test_debounce();
    test_invert();
    test_pause(false);
    test_pause(true);
    return 0;
}
