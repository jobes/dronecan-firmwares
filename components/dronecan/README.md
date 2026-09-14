# components/dronecan

Reusable DroneCAN (UAVCAN v0) node stack built on [libcanard](https://github.com/dronecan/libcanard).
Started for the IAS sensor node, now shared by every firmware in the monorepo. This directory
is not a project on its own: a firmware adds it and provides its configuration and application
code. See `../../README.md` for the repository layout.

## Layout

| Path                               | Purpose                                                                            |
| ---------------------------------- | ---------------------------------------------------------------------------------- |
| `include/dronecan.h`               | Public API: init, spin, broadcast, respond, CAN FD switch, stats                   |
| `include/dronecan_config.h`        | Defaults only; a firmware overrides them via `DRONECAN_CONFIG_HEADER`              |
| `include/dronecan_port.h`          | The only hardware contract: init, tx, tx completions, micros, reset, uid, watchdog |
| `include/dronecan_handlers.h`      | Handler registry types                                                             |
| `src/dronecan.c`                   | Transport pump, RX ring, scheduler, TX defaults, restart                           |
| `src/dronecan_handlers.c`          | The core support matrix plus the per firmware fallback hook                        |
| `src/msgs/msg_*.c`                 | One module per message (state + publish + on_request)                              |
| `cmake/dronecan_deps.cmake`        | Builds `canard` + `dronecan_msgs`, owns the ABI relevant libcanard options         |
| `cmake/dronecan_regen.cmake`       | Opt-in `dronecan_regen` target, driven by the firmware's message whitelist         |
| `port/dronecan_port_stm32_fdcan.c` | The only file touching the HAL (FDCAN1 + IRQ + IWDG)                               |
| `port/dronecan_iwdg.h`             | HAL free IWDG timing math, pinned by the host tests                                |
| `tests/`                           | Host tests (Unity + fake port + in-memory bus)                                     |

The core is HAL free so it can be compiled and tested on the host.

## Adding a message

A message the core owns (the standard set) is added here:

1. Add the DSDL name to `DRONECAN_MESSAGES` in `thirdparty/dronecan_messages.cmake` (the
   union of every message the firmwares use; it starts from `DRONECAN_CORE_MESSAGES`, the
   messages the core implements itself).
2. Regenerate from any firmware: `cmake --build --preset Debug --target dronecan_regen`.
3. Add `src/msgs/msg_<name>.c` (+ header in `include/msgs/`).
4. Add one `case` (carrying its own `DroneCanHandlerEntry`) to `dronecan_handler_lookup`
   in `src/dronecan_handlers.c`.
5. Add `src/msgs/msg_<name>.c` to `dronecan_sources.cmake`.

A message a single firmware owns needs no edit here: publish it with the generated encoder and
`dronecan_broadcast()` from the firmware (see
`firmware/dronecan_stm32_ias/App/Src/msg_indicated_airspeed.c`),
and register a handler via `dronecan_set_app_handler_lookup()` if that firmware also receives
it. Unused messages cost no flash - `dronecan_msgs` is a static library, one object per message.

## Extension points

Both are firmware side; the core only calls them.

- `dronecan_set_app_handler_lookup(lookup)` - messages the core does not handle. Consulted
  only on a core miss, so the standard messages keep their jump table.
- `dronecan_add_task(period_us, run)` - periodic work such as a sensor read plus publish, up
  to `DRONECAN_MAX_APP_TASKS` tasks. `dronecan_init()` resets the table, so register after it.

## Build and test

A firmware adds this directory (see `firmware/dronecan_stm32_ias/CMakeLists.txt`):

```cmake
set(DRONECAN_COMPONENT_DIR ${DRONECAN_ROOT}/components/dronecan)
set(DRONECAN_CONFIG_HEADER ${DRONECAN_APP_DIR}/Inc/fw_config.h)
add_subdirectory(${DRONECAN_COMPONENT_DIR} dronecan)
```

`dronecan_core` is portable and never links a HAL; `dronecan_port_stm32` is built only when
the host provides an `stm32cubemx` target (the board layer does). A classic only controller
needs `-DDRONECAN_CANFD=OFF` (`CANARD_ENABLE_CANFD` is ABI relevant, so the whole build must
agree).

Host tests, from the repository root - no toolchain and no python needed, the dependency paths
default to the shared `thirdparty/`:

```
cmake -S components/dronecan/tests -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

Regenerating the DSDL code needs `python3` with `dronecan` and `empy` (that module is imported
as `em`), plus the `thirdparty/DSDL` and `thirdparty/dronecan_dsdlc` checkouts. Normal builds
only use the committed output in `thirdparty/dronecan_msgs`.

## Behaviour notes

- **A node without a node ID is anonymous, and silent.** `DRONECAN_NODE_ID` may be `0`
  (`-DDRONECAN_NODE_ID=0`) meaning unset: the node then waits for the DNA server and
  `dronecan_set_node_id()` installs the ID it hands out (once - libcanard assigns the local
  node ID exactly once, so a second call is refused). While unset nothing is transmitted:
  the periodic scheduler does not run (no heartbeat, and the schedule is not advanced, so
  the first heartbeat leaves on the first spin after the allocation) and
  `dronecan_broadcast()` returns `-CANARD_ERROR_NODE_ID_NOT_SET` before libcanard could put
  an _anonymous_ transfer on the bus - node ID 0 is reserved for allocator traffic. Of the
  received traffic only the allocator's `Allocation` broadcast is taken: `should_accept()`
  refuses everything else while the local node ID is unset, which is load bearing because 0
  is also the address a broadcast carries, so libcanard's own address filter cannot reject a
  request that was sent to node 0.
- **Dynamic node ID allocation is implemented, allocatee side.** It is compiled in only when
  `DRONECAN_NODE_ID` is unset (`DRONECAN_DNA`, derived from the node ID in
  `dronecan_config.h`), so a fixed ID firmware pays nothing for it - not even the generated
  Allocation codec is linked. `src/msgs/msg_dynamic_node_id_allocation.c` holds the client:
  the request timer of rules A/C, the first stage request with at most
  `MAX_LENGTH_OF_UNIQUE_ID_IN_REQUEST` (6) bytes of the hardware unique id, the follow up of
  rule D and the allocation of rule E, which installs the ID and ends the state machine. The
  requests go out through `dronecan_broadcast_anonymous()`, the only transfer an addressless
  node may send: tail array form, so 1 + 6 bytes at most, i.e. one classic frame. The timing
  constants are the ones the DSDL defines, pulled from the generated header. The allocated ID
  lives in RAM only: the node needs an allocator after every reboot and stays silent without
  one, because persisting the ID would have to go into the flash params area
  (`dronecan_flash_layout.h`), which no firmware implements yet.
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
  runs every `DRONECAN_CLEANUP_INTERVAL_US`. The value is **1 s, the one the transport
  spec recommends** (4.1, Timing: a transfer "should be aborted if it cannot be
  completed in 1 second"), and such an aborted transfer is counted as a transport error
  (`DroneCanStats.tx_aborted`).
- **Work is burst limited.** `DRONECAN_RX_BURST` / `DRONECAN_TX_BURST` bound one
  `dronecan_spin_once()` call, so a large multi frame response is spread over
  several iterations of the main loop. Call it as often as possible.
- **`dronecan_rx_push_from_isr()` is the only ISR safe entry point.** It copies a
  frame into a lock free SPSC ring; all libcanard calls happen in the main loop.
- **Responses are queued, then the restart happens.** `uavcan.protocol.RestartNode`
  answers first and resets after `DRONECAN_RESTART_DELAY_US`.

## Transport statistics and the standard

`uavcan.protocol.GetTransportStats` defines the two error fields for **different
layers**, so they must not be mixed (`src/msgs/msg_get_transport_stats.c`):

| Standard field                  | Layer              | Fed from                                                                                                                                                   |
| ------------------------------- | ------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `transfer_errors`               | UAVCAN transport   | `transport_errors` (RX decode failures, refused builds) + `tx_aborted` (1 s deadline expiry)                                                               |
| `can_iface_stats[0].errors`     | CAN, per interface | `tx_dropped` (frames the controller gave up on) + `tx_error` + `rx_overflow` + `rx_lost` + `bus_off_count` + `error_warning_count` + `error_passive_count` |
| `frames_tx` / `frames_rx`       | CAN                | frames the controller finished transmitting / frames taken out of the RX ring                                                                              |
| `transfers_tx` / `transfers_rx` | UAVCAN transport   | transfers libcanard accepted for TX / transfers received and dispatched                                                                                    |

Limits that must not be misread:

- **Only real transport errors are counted.** libcanard returns a negative code both for a
  broken transfer and for the normal "this node does not subscribe to that data type", so
  `RX_NOT_WANTED`, `RX_WRONG_ADDRESS` (unicast traffic of other nodes) and
  `RX_INCOMPATIBLE_PACKET` (a non DroneCAN frame - spec 4.1 allows sharing the bus with
  other CAN protocols) are filtered out by `is_transport_error()`. Without that filter the
  field would track foreign bus traffic instead of errors.
- **`errors` counts error warning / error passive entries, not individual bus errors.**
  TEC/REC are not exposed by the HAL, so the state transitions reported by
  `HAL_FDCAN_ErrorStatusCallback()` are the proxy. Both interrupts used to be enabled and
  then dropped on the floor; `FDCAN_IT_ERROR_LOGGING_OVERFLOW` is still enabled but
  meaningless, because the error log is not configured.
- **`tx_aborted` is a lower bound.** The expired head is reaped and counted in
  `dronecan_spin_once()` before cleanup sees it, but a frame that expires deeper in the
  priority ordered TX queue is still removed by `canardCleanupStaleTransfers()` silently.
- **A frame waiting for the bus is not an error, a frame the controller gave up on is.**
  Because `frames_tx` counts real transmissions, the three counters give the fourth piece
  of information for free:
  `tx_dropped = frames_tx_queued - frames_tx - tx_pending` (computed in the service, so it
  is consistent at the instant of the request). `tx_pending` is the gauge of frames the
  controller still holds, read as `depth - HAL_FDCAN_GetTxFifoFreeLevel()`; the depth is
  measured at init while the FIFO is empty instead of hard-coded. The identity holds
  whether the controller keeps a stuck frame for later or cancels it, so no assumption
  about its bus off policy is baked in. That is what makes a bus nobody acknowledges show
  up in `errors` as soon as frames are given up on, and not only once the controller goes
  bus off. The gauge is sampled once per main loop pass, so a cancellation is reported from
  the next pass on.
- **`frames_tx` counts transmitted frames, not accepted ones.** Every Tx element is stored
  with `FDCAN_STORE_TX_EVENTS` and `port_tx_status()` drains the Tx Event FIFO once per
  `dronecan_spin_once()`. An event is written only after a frame left the bus, so with
  `AutoRetransmission = ENABLE` a lone node or a wrong bitrate no longer inflates the
  counter, and frames aborted by a bus off are not counted. The G0 message RAM is
  hard-wired (there is no `TXEFC` register on this device) and holds as many Tx event
  elements as Tx FIFO elements, so at most one pass worth of events can be pending and
  none can be lost. A port without the optional `tx_status` hook falls back to counting
  an accepted frame as transmitted, which is right for a port that owns no queue (the host
  test bus).
- **ISR updated counters are 32 bit.** `rx_overflow`, `rx_lost`, `bus_off_count`,
  `error_warning_count` and `error_passive_count` are incremented from interrupt context
  and a 64 bit increment is not atomic on cortex-m0plus. They wrap after 2^32 events, which
  needs a permanently broken bus. Main loop counters are 64 bit, so the 48 bit fields of
  the standard are not needlessly truncated.
- **One CAN interface** (`CANARD_MULTI_IFACE=0`), so `can_iface_stats` carries a single
  entry. A redundant bus would need per interface counters, as the standard requires every
  transfer to be emitted on all interfaces simultaneously.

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
- **The node boots in `INITIALIZATION`**, the mode the standard prescribes for the startup
  phase, and only the application switches it to `OPERATIONAL` (`main()`, after
  `dronecan_init()`, and only while `health` is still `OK` so a failed init is not painted
  over). A node that never finished booting therefore says so on the bus instead of
  claiming to operate. `GetNodeInfo` carries the same struct, so both stay consistent.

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
