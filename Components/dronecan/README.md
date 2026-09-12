# Components/dronecan

Reusable DroneCAN (UAVCAN v0) node stack built on [libcanard](https://github.com/dronecan/libcanard).
Started for the IAS sensor node, intended as the base for other sensor firmwares.

## Layout

| Path                               | Purpose                                                             |
| ---------------------------------- | ------------------------------------------------------------------- |
| `include/dronecan.h`               | Public API: init, spin, broadcast, respond, CAN FD switch, stats    |
| `include/dronecan_config.h`        | Per firmware config (node id, name, pool, ring, deadlines, periods) |
| `include/dronecan_port.h`          | The only hardware contract: init, tx, micros, reset, uid, watchdog  |
| `include/dronecan_handlers.h`      | Handler registry types                                              |
| `src/dronecan.c`                   | Transport pump, RX ring, scheduler, TX defaults, restart            |
| `src/dronecan_handlers.c`          | The support matrix: one sorted row per supported message            |
| `src/msgs/msg_*.c`                 | One module per message (state + publish + on_request)               |
| `port/dronecan_port_stm32_fdcan.c` | The only file touching the HAL (FDCAN1 + IRQ + IWDG)                |
| `port/dronecan_iwdg.h`             | HAL free IWDG timing math, pinned by the host tests                 |
| `tests/`                           | Host tests (Unity + fake port + in-memory bus)                      |

The core is HAL free so it can be compiled and tested on the host.

## Adding a message

1. Add the DSDL name to `DRONECAN_MESSAGES` in `cmake/dronecan_messages.cmake`.
2. Regenerate: `cmake --build --preset Debug --target dronecan_regen`.
3. Add `src/msgs/msg_<name>.c` (+ header in `include/msgs/`).
4. Add one `case` (carrying its own `DroneCanHandlerEntry`) to `dronecan_handler_lookup`
   in `src/dronecan_handlers.c`.
5. Add `src/msgs/msg_<name>.c` to `dronecan_sources.cmake`.

Periodic messages get one entry in the `s_tasks` table in `src/dronecan.c`.

## Build and test

Firmware (arm-none-eabi):

```
cmake --preset Debug
cmake --build --preset Debug
```

Host tests (no toolchain, no python needed):

```
cmake -S Components/dronecan/tests -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

Regenerating the DSDL code needs `python3` with `dronecan` and `empy`, plus the
`Thirdparty/DSDL` and `Thirdparty/dronecan_dsdlc` submodules. Normal builds only
use the committed output in `Thirdparty/dronecan_msgs`.

## Behaviour notes

- **CAN FD is a runtime switch.** `dronecan_set_canfd(bool)` affects transfers the
  node initiates (broadcasts, requests). Responses mirror the transport of the
  incoming request, so a classic-only requester always gets classic frames.
  FDCAN1 is permanently configured as `FDCAN_FRAME_FD_NO_BRS`, toggling needs no
  peripheral re-init. FD needs an FD capable transceiver.
- **TAO must match the transport.** TAO (tail array optimization) drops the length prefix
  of a trailing dynamic array, which is what classic frames use. Every payload must be
  encoded with `DRONECAN_ENCODE_TAO(...)`: broadcasts with `!dronecan_canfd_enabled()`,
  responses with `transfer->tao`. Mixing them corrupts any message whose last field is an
  array or a String, e.g. `GetNodeInfo.name` (the decoder reads the length from the wrong
  bit offset and the payload shifts by one byte).
- **Deadlines are mandatory.** `CANARD_ENABLE_DEADLINE=1` is what lets
  `canardCleanupStaleTransfers()` drop queued frames whose deadline expired. Without
  it a bus with no ACKer stalls the TX queue for ever. `dronecan_broadcast()` /
  `dronecan_respond()` set `now + DRONECAN_TX_DEADLINE_US` automatically; cleanup
  runs every `DRONECAN_CLEANUP_INTERVAL_US`.
- **Work is burst limited.** `DRONECAN_RX_BURST` / `DRONECAN_TX_BURST` bound one
  `dronecan_spin_once()` call, so a large multi frame response is spread over
  several iterations of the main loop. Call it as often as possible.
- **`dronecan_rx_push_from_isr()` is the only ISR safe entry point.** It copies a
  frame into a lock free SPSC ring; all libcanard calls happen in the main loop.
- **Responses are queued, then the restart happens.** `uavcan.protocol.RestartNode`
  answers first and resets after `DRONECAN_RESTART_DELAY_US`.

## STM32G0B1 specifics

- Nominal 1 Mbit/s: kernel clock 64 MHz / (prescaler 4 \* (1 + 13 + 2)) = 1 Mbit/s,
  sample point 87.5 %. Data phase is unused (`FD_NO_BRS`).
- The FDCAN message RAM holds only 3 RX and 3 TX elements, each 64 bytes (CAN FD).
  Keep the main loop free of long blocking calls or RX frames will be lost. The two
  loss paths are counted separately: `rx_overflow` is the software ring filling up (the
  main loop is too slow) and `rx_lost` is the controller dropping a frame because its RX
  FIFO was full (`FDCAN_IT_RX_FIFO0_MESSAGE_LOST`, i.e. the ISR was kept out too long).
  Both reach `can_iface_stats[0].errors` in GetTransportStats.
- On STM32G0 the FDCAN1 interrupt is `TIM16_FDCAN_IT0_IRQn` with handler
  `TIM16_FDCAN_IT0_IRQHandler()`, both shared with TIM16. The port defines it, so
  CubeMX does not need to know about the interrupt.
- `MX_FDCAN1_Init()` only configures the peripheral. Filters, notification, NVIC
  and `HAL_FDCAN_Start()` are done by the port from `dronecan_init()`.
- **An FDCAN init failure is not silent.** `port_init()` checks every HAL call. On failure
  it stops configuring and reports `NodeStatus.health = CRITICAL` with the failing source
  line in `vendor_specific_status_code` (bits 11..0; bits 15..12 carry the reset reason,
  see the Watchdog section), so the node shows up as faulty in the GUI instead of looking
  alive but deaf. Set a breakpoint on `port_init_failed()` to see the same line in the
  debugger.

## Watchdog

- **The IWDG is the first thing `main()` does, before `SystemClock_Config()`.** It counts
  the LSI, so it keeps running through a dead HSE/PLL, and `Error_Handler()` is an infinite
  loop: without a running watchdog a failed clock or peripheral init is a dead node instead
  of a reset loop. Because it runs before `dronecan_init()`,
  `dronecan_watchdog_start(&port, ms)` takes the port explicitly. Everything between it and
  the main loop has to stay far below `DRONECAN_WATCHDOG_TIMEOUT_MS`.
- **Kicked only from the main loop**, at the end of every iteration, never from an ISR: a
  stalled loop must not be kept alive. The timeout has to cover a legitimate stall
  (blocking sensor transfer, flash erase), not one `dronecan_spin_once()` pass.
- **The timeout is computed, not hardcoded.** `port/dronecan_iwdg.h` maps ms to
  (prescaler, reload): the divider is rounded up to the next achievable step and the
  counter up to a whole tick. A reload that did not fit in the 12 bit RLR would wrap into a
  _shorter_ period, i.e. a reset loop instead of a protection. The math is HAL free and
  pinned by `tests/test_iwdg.c` on the host, including the 12 bit limit and the clamp.
- **The arming order follows RM0444: enable (`0xCCCC`) first**, then unlock (`0x5555`), the
  `PR`/`RLR` writes, the `SR` wait and the reload. `PR`/`RLR` written before the enable key
  are dropped and the counter silently runs on divider 4 / reload `0xFFF`, i.e. 512 ms
  instead of the requested period. The port reads both registers back and reports health
  CRITICAL with the failing line if they do not match, because the `SR` wait cannot detect
  a dropped write (the update flags never assert).
- **The period is 4 s** (`DRONECAN_WATCHDOG_TIMEOUT_MS`), an exact divider step, chosen to
  cover a ~1.7 s bank erase with room for the LSI spread. Detection latency for a hung loop
  is that 4 s, still short enough for a node that broadcasts NodeStatus once per second.
- **The reset cause reaches the bus**, in `NodeStatus.vendor_specific_status_code`:
  bits 15..12 reason, bits 11..0 failing `port_init()` line. 0 = nothing recorded,
  1 = power/brown-out, 2 = NRST pin, 3 = software reset (`RestartNode`, OTA), **4 = IWDG**,
  5 = WWDG, 6 = low power, 7 = option byte loader. The reason is captured once per boot,
  while the `RCC_CSR` flags are still sticky.
- **A warm reboot hands a running watchdog to the next image** (only a power-on reset
  clears the IWDG), so a bootloader has to arm and kick a period of its own; it cannot count
  on the value the application chose. Its 4 s happens to cover a 64 KB bank erase (~1.7 s),
  but that must not be the bootloader's only margin.
- The watchdog covers hangs, not wrong behaviour. A loop that keeps iterating but stops
  doing useful work (deaf FDCAN, a task that never completes) still kicks it; that class of
  bug has to show up in the stats and deadlines instead.
