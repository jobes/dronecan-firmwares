# Components/dronecan

Reusable DroneCAN (UAVCAN v0) node stack built on [libcanard](https://github.com/dronecan/libcanard).
Started for the IAS sensor node, intended as the base for other sensor firmwares.

## Layout

| Path                               | Purpose                                                             |
| ---------------------------------- | ------------------------------------------------------------------- |
| `include/dronecan.h`               | Public API: init, spin, broadcast, respond, CAN FD switch, stats    |
| `include/dronecan_config.h`        | Per firmware config (node id, name, pool, ring, deadlines, periods) |
| `include/dronecan_port.h`          | The only hardware contract: init, tx, micros, reset, unique id      |
| `include/dronecan_handlers.h`      | Handler registry types                                              |
| `src/dronecan.c`                   | Transport pump, RX ring, scheduler, TX defaults, restart            |
| `src/dronecan_handlers.c`          | The support matrix: one sorted row per supported message            |
| `src/msgs/msg_*.c`                 | One module per message (state + publish + on_request)               |
| `port/dronecan_port_stm32_fdcan.c` | The only file touching the HAL (FDCAN1 + IRQ)                       |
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
  Keep the main loop free of long blocking calls or RX frames will be lost
  (`rx_overflow` counts them).
- On STM32G0 the FDCAN1 interrupt is `TIM16_FDCAN_IT0_IRQn` with handler
  `TIM16_FDCAN_IT0_IRQHandler()`, both shared with TIM16. The port defines it, so
  CubeMX does not need to know about the interrupt.
- `MX_FDCAN1_Init()` only configures the peripheral. Filters, notification, NVIC
  and `HAL_FDCAN_Start()` are done by the port from `dronecan_init()`.
- **An FDCAN init failure is not silent.** `port_init()` checks every HAL call. On failure
  it stops configuring, keeps the failing source line in `s_init_failed_line`, and reports
  `NodeStatus.health = CRITICAL` with that line as `vendor_specific_status_code` — the node
  then shows up as faulty in the GUI instead of looking alive but deaf.
