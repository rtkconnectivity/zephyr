.. zephyr:code-sample:: bee-pm-timer
   :name: Bee PM timer
   :relevant-api: pm_state_interface kernel_timer_apis

   Measure the average power of an idle Bee SoC woken by a periodic timer.

Overview
********

The sample starts a periodic kernel timer (1 s by default) and lets the
system go idle. Between expiries the idle thread enters the low power state,
so the average current is the sleep current plus one wakeup per period.

On RTL87x2J the schedule plan wakes the CPU. To see how often it was armed and
how late the CPU was, build with ``-DCONFIG_PM_DEBUG_SNAPSHOT=y``,
``-DCONFIG_PM_DEBUG_SNAPSHOT_ACTIVE_IPS=n`` and ``-DCONFIG_LOG=y``. The
snapshot timer wakes the system every 8 s, so leave it off when measuring.

Console output is limited to a single line at boot, because a UART wakeup on
every expiry would dominate the measurement. Set
``CONFIG_APP_PRINT_EACH_TICK=y`` to see each expiry while debugging, and
``CONFIG_APP_TIMER_PERIOD_MS`` to change the period.

Building
********

.. zephyr-app-commands::
   :zephyr-app: samples/boards/realtek/bee/pm_timer
   :board: rtl87x2j_evb/rtl8762jth
   :goals: build flash
