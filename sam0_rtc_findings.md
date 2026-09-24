<!--
SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
SPDX-License-Identifier: Apache-2.0
-->

# Hardware test: samd20_xpro, 8470ebf957a

## Setup

- Overlay: `&systick { status = "disabled"; };`
  `&rtc { status = "okay"; systimer; };`
- `CONFIG_SOC_ATMEL_SAMD_32768HZ_RTC_PRESCALER=1`,
  `CONFIG_SYS_CLOCK_TICKS_PER_SEC=1024`,
  `CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=32768`
- Clock faults below patched locally for the runs up to the fix; the
  same changes now form the branch commits 60640b021ac..3fa76c17f4e.

## Branch commits

| Commit | Content |
|---|---|
| 8470ebf957a | PR: sam0_rtc on the generic timer core |
| bcb16defff5 | core: COMPARE_EXACT retry on the tick grid |
| 60640b021ac | samd2x: GCLK4 for the RTC timer; prescaler default 1 |
| 72f46f87428 | sam0: SYS_CLOCK_TICKS_PER_SEC default 1024 for the RTC timer |
| 3fa76c17f4e | sam0_rtc: D2x RTC rate = 32768 / prescaler |
| f7251e5e766 | sam0_rtc: COUNTSYNC compare lead 4 cycles |
| 5512b828d16 | sam0_rtc: COUNTSYNC ISR waits for the matched count |
| 950a9168281 | samd5x: HCLK from the devicetree, not the timer rate |

## Pre-existing on main

- D2x RTC rate taken as GCLK0 (48 MHz); RTC runs from GCLK4
  (XOSC32K / prescaler). Fixed by 3fa76c17f4e.
- `gclk_rtc_configure()` compiled out without `CONFIG_RTC_ATMEL_SAM0`;
  GCLK4 keeps the state left by a previous image, off after power-on.
  Fixed by 60640b021ac.
- Default 10000 ticks/s on a 32768 Hz counter: 3.2768 cycles per tick.
  Fixed by 72f46f87428.
- `atmel,sam0-rtc` binding example omits disabling `systick`: link fails
  on duplicate `sys_clock_set_timeout`. Open.
- `k_cycle_get_32()` returns RTC counts;
  `CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC` stays the CPU clock (48 MHz):
  `k_busy_wait()` runs 1464x long. Open; test builds override to 32768.
  D5x and C2x use the symbol as the CPU clock.

## Regression: timer_behavior

| | main | PR |
|---|---|---|
| jitter_drift min period | 47 cyc | 6 cyc (FAIL) |
| tick_train busy loops | 39 | 1 (FAIL) |
| tick_train late callbacks | 0 | 853 |

Cause, `timer_core_set_compare()`:

- D20: COMP write + SYNCBUSY wait + READREQ read-back ≈ 10 RTC cycles;
  single SYNCBUSY bit.
- Retry target `now + bump`, bump 1, 2, 4, 8 misses; 16 lands.
- Retried compare fires off the tick grid; next tick-aligned target
  lands < 10 cycles ahead.

| | lead 1 | lead 8 |
|---|---|---|
| arms entering retry | 3414 / 7487 (46%) | 4937 / 9003 (55%) |
| retries | 17070 | 14811 |
| max chain | 5 | 3 |
| max compare past target | 93 cyc | 88 cyc |

## Proposed fix

bcb16defff5 ("drivers: timer: keep the COMPARE_EXACT retry on the tick
grid")

- Retry target: first tick boundary past the counter, plus a doubling
  slack.
- samd20_xpro: 8 retries / 14307 arms; jitter_drift PASS (min 32 cyc);
  tick_train PASS 2 of 3 runs.
- Open: 1 tick_train run with busy_loops 0, main thread never scheduled;
  retry counters rule out the arm path.
- qemu_x86 (HPET): timer_api, timeout_churn, timer_behavior, tickless:
  211/211.

## Results, samd20_xpro

| Test | Mode | Result |
|---|---|---|
| timer_api | tickless | PASS |
| timer_api | ticked | PASS |
| timer_api | sloppy idle | PASS |
| timer_api | 128 Hz | 17/19; same 2 fail on native_sim at 128 Hz |
| timeout_churn | tickless | PASS |
| timer_behavior | tickless | see above |
| timer_error_case | tickless, fix | PASS |
| tickless_concept | tickless, fix | FAIL; main FAIL (+ sysclock); T0 create→start 104 ticks on both |
| sleep | tickless, fix | PASS |
| sleep | ticked, fix | PASS |

## Second samd20_xpro (EDBG ATML1873051800003752)

Build: 3fa76c17f4e (tested as a7cb5645aba, same code), overlay, defaults,
`CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=32768`.

| Test | Run | Result |
|---|---|---|
| timer_api | 1, cold power-on | PASS |
| timer_behavior | 1 | FAIL, suite not recorded |
| timer_behavior | 2 | PASS |
| timer_behavior | 3 | jitter_drift FAIL, min 31 cyc; tick_train PASS, 38 loops; ramp PASS |
| timer_behavior, image of bcb16defff5 + local clock patch | 1 | tick_train FAIL, busy_loops 0; jitter_drift, ramp PASS |
| timer_behavior, image of bcb16defff5 + local clock patch | 2 | jitter_drift period FAIL, total drift -1007 us; tick_train cut by reflash |

Control: main d825025a060 + the clock changes as a local patch, same
Kconfig values.

| Run | jitter_drift | tick_train |
|---|---|---|
| 1 | PASS, min 47 cyc | cut by reset at 1921 callbacks, 30 loops |
| 2 | PASS, min 47 cyc | PASS, 39 loops |

main: 0 failures in 3 complete runs, both boards. PR + fix: failures in
about half the runs.

## Open: intermittent timer_behavior

tick_train, busy_loops 0:

- Seen on bcb16defff5 on both boards; excludes 60640b021ac..3fa76c17f4e.
- Bimodal: 0 or 38 busy loops, train 10000 ms, 0 late callbacks.
- busy_loops counts 250 ms wall-clock waits: 0 means the main thread
  never scheduled for 10 s.
- Hypothesis, unconfirmed: CMP0 re-flags while COUNT == COMP0 (one RTC
  cycle) after `rtc_isr()` clears it; the ISR re-enters, announces 0
  ticks and re-arms the same target.

jitter_drift, confirmed:

- `periodic_data` dumped over SWD, 4 runs of 3fa76c17f4e: the only
  period other than 64 cycles is index 0, 32 cycles, in every run; sum
  127968 = 2000 * 64 - 32.
- Callback 0 (`K_NO_WAIT` after `k_sleep(K_TICKS(1))`) runs one tick
  late; later callbacks run on time. No early expiry.
- Wake-to-arm path on D20: ISR COUNT read and re-arm, then
  `sys_clock_elapsed()` read and arm in the thread. The cost exceeds the
  ~22 cycles of slack before the next tick boundary; the verify misses
  and the retry moves the target one tick.
- 32 cycles = 976.56 us against the 977 us limit: PASS by 0.44 us. A
  31-cycle read in the callback fails the test.
- Arm cost: main 1 COUNT read + unsynced write, ~3 RTC cycles. Core: write
  + SYNCBUSY wait + read-back, ~9-10 RTC cycles; one SYNCBUSY bit
  serializes write and read.
- Pre-fix PR: the same miss, min 6 cycles.
- Direction, not implemented: COUNT read before the write; plain write
  when the target is far enough ahead; verify loop only for close
  targets.

## samr21_xpro (EDBG ATML2127031800002690)

Build: 2b9118f2030 (code of 3fa76c17f4e), overlay, defaults,
`CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=32768`. SAMR21: `soc_samd2x.c`,
`samd21.dtsi`, RTC on GCLK4; all commits exercised.

| # | Test | Result |
|---|---|---|
| 1 | timer_api, tickless | PASS 19/19 |
| 2 | timer_api, ticked | PASS |
| 3 | timer_api, sloppy idle | PASS |
| 4 | timeout_churn | PASS |
| 5 | timer_behavior, 4 complete runs | PASS 4/4; jitter min 32/32 cyc, tick_train 38 loops, each run |
| 6 | timer_error_case | PASS; 8 SKIP (userspace) |
| 7 | tickless_concept, 1024 Hz | PASS |
| 8 | sleep, tickless | PASS |
| 9 | sleep, ticked | PASS |

- timer_behavior: identical output per run, start cycles 1097 and
  140201; short jitter period 32 cycles, same mechanism as samd20.
- tickless_concept: default Kconfig 100 Hz (`default 128 if
  NRF_RTC_TIMER` only); 32768 / 100 not integral. Built at 1024 Hz.
  `SAM0_RTC_TIMER` needs the same default as `NRF_RTC_TIMER`.
- samd20 intermittents (tick_train busy_loops 0, jitter min 31 cyc):
  not reproduced on samr21 in 4 runs.

## same54_xpro (EDBG ATML2748101800008738)

Build: f82c0b538af, overlay, defaults,
`CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=32768`. SAM E54: MCLK SoC, RTC on
OSCULP32K, COUNTSYNC, no READREQ; 60640b021ac and 3fa76c17f4e not
exercised.

Committed as 950a9168281: `soc_samd5x.c` DPLL setup and
`same54/soc.h` HCLK take `ATMEL_SAM0_DT_CPU_CLK_FREQ_HZ` (120 MHz)
instead of `CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC`. Without it the 32768
override sets the CPU clock. `SYSTEM_CLOCK_HW_CYCLES_PER_SEC_RUNTIME_UPDATE`
rejected: timer_api static initializers need a constant rate.

| # | Test | Result |
|---|---|---|
| 1 | timer_api, tickless | 18/19; test_timer_remaining FAIL |
| 2 | timer_api, ticked | 18/19; test_timer_remaining FAIL |
| 3 | timer_api, sloppy idle | 18/19; test_timer_remaining FAIL |
| 4 | timeout_churn | PASS; hang before f7251e5e766 |
| 5 | timer_behavior | PASS 5/5 before 5512b828d16; PASS on f82c0b538af |
| 6 | timer_error_case | PASS |
| 7 | tickless_concept, 1024 Hz | PASS; FAIL before 5512b828d16 |
| 8 | sleep, tickless | PASS; FAIL before 5512b828d16 |
| 9 | sleep, ticked | PASS |

Fault: COUNTSYNC read lag, fixed by f7251e5e766:

- timeout_churn near_tick_arms hang: COMP0 0x400 (tick 32), COUNT far
  past, `timer_core_last_tick` 30, `timer_core_last_elapsed` 1; CPU in
  `arch_cpu_idle()`.
- COUNT read returns the last synchronized value, 3 RTC cycles behind
  the counter; the verify loop at lead 1 accepted a reached target.
- Lead 1: hang 4/4. Lead 2: hang. Lead 3: hang. Lead 4: PASS 6/6.

Fault: announce one tick short, fixed by 5512b828d16:

- `rtc_isr()` entry, sleep expiries: COMP0 - COUNT = 3, 2/2 samples.
- `timer_core_announce()` counted the tick just started as unreached;
  the kernel re-armed for the next tick.
- k_sleep(K_SECONDS(1)): PR 1026 ticks (1002 ms), main 1025 ticks
  (1001 ms), fix 1025 ticks (1001 ms), 2/2 runs each.

test_timer_remaining, not a regression:

- `ZTEST_USER`; the M4 MPU enables userspace on this board.
- SWD, PR and main, instrumented with `k_uptime_ticks()`: expiry -
  start 104 ticks, busy-wait 51 ticks, rem_ticks 53, rem_ms 52 > 51,
  every run of both builds.
- Tolerance 1 tick; rem covers the +1 guard tick and the partial start
  tick: FAIL for a start in the first ~80% of a tick.
- main uninstrumented PASS; the start phase differs per image.
- Unchanged by 5512b828d16.

timer_behavior on f82c0b538af: jitter_drift min = max = 64 cycles,
stddev 0, 10000 samples, total drift 0 us; tick_train 40 loops, max
delta 128 cycles; timer_ramp exact to 1024 ticks. No index-0 late
callback: the COUNTSYNC wake-to-arm path fits inside a tick.

tickless_concept before 5512b828d16: PR first slice 104; main 103, 102,
204 and test_tickless_sysclock FAIL.

## Next HW test plan

Overlay (`sam0_rtc_systimer.overlay`):

    &systick { status = "disabled"; };
    &rtc { status = "okay"; systimer; };

Build, per test:

    west build -p -b <board> <test> -- \
            -DEXTRA_DTC_OVERLAY_FILE=<abs>/sam0_rtc_systimer.overlay \
            -DCONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=32768

Flash: `west flash` fails on main (`board_names` unset in
`scripts/west_commands/run_common.py`, e620c22bf7f); OpenOCD direct:

    openocd -f boards/atmel/sam0/<board>/support/openocd.cfg \
            -c init -c "reset halt" \
            -c "program build/zephyr/zephyr.elf verify reset exit"

Boards:

| Board | SoC | Commits exercised |
|---|---|---|
| samd21_xpro | D21 | all |
| samr21_xpro | R21 (D21 core) | all; done, see above |
| saml21_xpro | L21 (MCLK) | 8470ebf957a, bcb16defff5, 72f46f87428, f7251e5e766, 5512b828d16 |
| samc21n_xpro | C21 (MCLK) | 8470ebf957a, bcb16defff5, 72f46f87428, f7251e5e766, 5512b828d16 |
| same54_xpro | D5x (MCLK) | 8470ebf957a, bcb16defff5, 72f46f87428, f7251e5e766, 5512b828d16; done, see above |

Tests, per board:

| # | Test | Extra config |
|---|---|---|
| 1 | tests/kernel/timer/timer_api | none |
| 2 | tests/kernel/timer/timer_api | `CONFIG_TICKLESS_KERNEL=n` |
| 3 | tests/kernel/timer/timer_api | `CONFIG_SYSTEM_CLOCK_SLOPPY_IDLE=y` |
| 4 | tests/kernel/timer/timeout_churn | none |
| 5 | tests/kernel/timer/timer_behavior | none, 5 runs |
| 6 | tests/kernel/timer/timer_error_case | none |
| 7 | tests/kernel/tickless/tickless_concept | none |
| 8 | tests/kernel/sleep | none |
| 9 | tests/kernel/sleep | `CONFIG_TICKLESS_KERNEL=n` |

Checks:

- Cold power-on before test 1: GCLK4 set by the image, not by a
  previous one.
- `.config`: `CONFIG_SAM0_RTC_TIMER=y`, no `CONFIG_CORTEX_M_SYSTICK`,
  `CONFIG_SYS_CLOCK_TICKS_PER_SEC=1024`; D2x also
  `CONFIG_SOC_ATMEL_SAMD_32768HZ_RTC_PRESCALER=1`.
- Test 5: record busy_loops and jitter min per run.
- Test 5 control: main + clock commits, 5 runs.
- Test 7: main fails too; compare T0 create-to-start ticks only.
