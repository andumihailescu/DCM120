#include "app/app.h"
#include "config/dcm120_config.h"

#include "hardware/watchdog.h"
#include "pico/stdlib.h"

int main()
{
    stdio_init_all();

    App app;

    if (!app.init())
    {
        // App::init() leaves throttle neutral whenever initialization fails.
        while (true)
        {
            tight_loop_contents();
        }
    }

    // Backstop the cooperative CAN throttle timeout. A stalled main loop
    // resets the PWM peripheral instead of holding the last commands forever.
    watchdog_enable(DCM120Config::Safety::WatchdogTimeoutMs, true);

    while (true)
    {
        app.update();
        if (app.hardResetReady())
        {
            watchdog_reboot(0u, 0u, 0u);
            while (true)
            {
                tight_loop_contents();
            }
        }
        watchdog_update();
        // Keep foreground CAN and throttle service responsive.
        sleep_us(100);
    }
}
