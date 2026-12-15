# FDCAN1 internal-loopback bring-up on the bare NUCLEO-G474RE (T13 hal/can)

Checks the G474 CAN port (`cubemx/User/can_port_g4.c`, the board implementation of `src/hal/can.h`) without a transceiver. The controller runs in internal loopback: it acknowledges its own frames and the FDCAN1 TX pin (PA12) stays recessive, so nothing reaches a bus.

The TX elements run as a Tx queue (the port sets it; lowest ID first). The test drives the real port API (`hal_can_init`, `hal_can_send`, `hal_can_poll`, `hal_can_rx_lost`, `hal_can_bus_off_count`) with the generated platform IDs, so it exercises the filter plan, the two RX classes, the stale-frame cancel and the blocking FIFOs on silicon. It is the safety-node counterpart of `vehicle-rt-core/tests/bench/fdcan_loopback.md`.

## Build

```sh
cd cubemx
cmake -S . -B build/Loopback -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Debug -DSAFETY_FDCAN_LOOPBACK_TEST=ON
cmake --build build/Loopback
```

The default presets leave the option off; the test is not in a normal image. It cannot be combined with `SAFETY_BOOT_START_FDCAN` (compile error).

## Flash

Check the ST-LINK sticker (MB1367) and that the option bytes of `cubemx/README.md` are applied. With more than one ST-LINK connected, add `sn=<serial>` from `STM32_Programmer_CLI -l st-link`.

```sh
STM32_Programmer_CLI -c port=SWD -w build/Loopback/safety-node.elf -v -rst
```

## Read back

The test runs once in `main()` USER CODE 2, before the super loop (about 0.4 s, most of it the two restart backoffs of step 8; the IWDG is refreshed between steps and inside the waits), and leaves `can_selftest_result`. Read it without halting the core:

```sh
ADDR=$(arm-none-eabi-nm build/Loopback/safety-node.elf | awk '/ can_selftest_result$/ {print "0x"$1}')
STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -r32 $ADDR 48
```

Twelve words, in order: `magic`, `state`, `passed`, `tx_accepted`, `tx_cancelled`, `tx_refused_full`, `rx_safety`, `rx_qm`, `rx_lost_safety`, `bus_off`, `max_send_cycles`, `restart_cycles` (`cubemx/User/can_selftest.h`).

## Expected result

| Word | Pass value |
|---|---|
| `magic` | `0xfdc40001` |
| `state` | `0xfdc400d1` (run finished) |
| `passed` | `0x000001ff` (all nine steps) |
| `tx_accepted` | 22 (frames queued by the port in steps 1-6 and 8) |
| `tx_cancelled` | 1 (step 4) |
| `tx_refused_full` | 1 (step 5) |
| `rx_safety` | 11; `rx_qm` 1 |
| `rx_lost_safety` | 1 or more (step 6: a lost flag, not a frame count) |
| `bus_off` | 2 (the two forced stops of step 8) |
| `max_send_cycles` | worst `hal_can_send()` in DWT cycles (170 = 1 us); record it against the super-loop WCET budget |
| `restart_cycles` | worst `hal_can_poll()` that ran a restart (RCC reset, init, filters, checked start); the WCET of the step that finds a restart due |

The first zero bit of `passed` is the failed step:

| Bit | Step |
|---|---|
| 0 | start: internal loopback, `hal_can_init()`, `TEST.LBCK` and `CCCR.MON` set, no `boot_can_fault()` (kernel clock and NBTP check) |
| 1 | 0x020 received through the safety class (FIFO 0) with its data, QM class empty |
| 2 | 0x120 received through the QM class (FIFO 1), safety class empty |
| 3 | own TX IDs 0x023/0x082 and an extended and a remote frame of 0x020 are rejected in hardware; the port refuses extended, remote and FD frames |
| 4 | a cancel request on the idle TX elements first (it must not stay latched and kill a later frame), then 0x081 and 0x020 twice: the older 0x020 is cancelled, only 0x081 and the newer 0x020 arrive |
| 5 | three pending frames fill the TX elements, a fourth is refused with `HAL_CAN_SEND_FIFO_FULL` |
| 6 | four frames into FIFO 0 without polling: the three oldest kept in order, the newest lost and counted |
| 7 | no bus-off, no restart, nothing lost in the QM class, no CAN fault |
| 8 | `CCCR.INIT` set behind the port (what a bus-off does): three frames queued just before the stop never arrive; reported off at once, restarted after at least 100 ms; a second stop within 2 s waits at least 200 ms (D-139 backoff); after each restart the controller is back in loopback, nothing pending, FIFOs empty, and step 1 passes again |

Afterwards the controller keeps running in internal loopback (`CCCR` reads 0x10A0: TEST, MON, INIT clear). Record the twelve words with the commit hash; do not edit them.

## Not covered

Electrical behaviour, a real bus-off (error counters), the backoff past the second step (host-tested in `tests/host/test_can_recovery.c`), missing ACK (error-passive retries with the Tx queue cancel) and real-bus timing need a second node: runbook section 5 (`vehicle-defs/docs/two-board-bringup-runbook.md`) and HIL.
