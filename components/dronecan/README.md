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
| `include/dronecan_params.h`        | The firmware's parameter table, see Parameters                                     |
| `include/dronecan_flash_layout.h`  | Flash map of the STM32G0B1: OTA slots and the parameter area, the layout default   |
| `include/dronecan_param_store.h`   | Record layout, ring order and the medium contract, HAL free                        |
| `include/dronecan_crc64.h`         | CRC-64-WE, the hash `SoftwareVersion.image_crc` carries                            |
| `src/dronecan.c`                   | Transport pump, RX ring, scheduler, TX defaults, restart                           |
| `src/dronecan_handlers.c`          | The core support matrix plus the per firmware fallback hook                        |
| `src/dronecan_params.c`            | Parameter lookup, range checks, defaults, the persistent blob                      |
| `src/dronecan_param_store.c`       | Record framing, CRC, the ring and the medium calls                                 |
| `src/dronecan_crc64.c`             | Nibble table implementation of the CRC, see Behaviour notes                        |
| `src/msgs/msg_*.c`                 | One module per message (state + publish + on_request)                              |
| `cmake/dronecan_deps.cmake`        | Builds `canard` + `dronecan_msgs`, owns the ABI relevant libcanard options         |
| `cmake/dronecan_regen.cmake`       | Opt-in `dronecan_regen` target, driven by the firmware's message whitelist         |
| `port/dronecan_port_stm32_fdcan.c` | The only file touching the HAL (FDCAN1 + IRQ + IWDG)                               |
| `port/dronecan_iwdg.h`             | HAL free IWDG timing math, pinned by the host tests                                |
| `port/dronecan_iwdg_stm32.h`       | Re-arming the running IWDG, for the flash medium                                   |
| `port/dronecan_port_stm32_flash.c` | The flash medium of the parameter store, see Parameters in flash                   |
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

All of them are firmware side; the core only calls them.

- `dronecan_set_app_handler_lookup(lookup)` - messages the core does not handle. Consulted
  only on a core miss, so the standard messages keep their jump table.
- `dronecan_add_task(period_us, run)` - periodic work such as a sensor read plus publish, up
  to `DRONECAN_MAX_APP_TASKS` tasks. `dronecan_init()` resets the table, so register after it.
  `dronecan_set_task_period(run, period_us)` retunes a registered task, which is what the
  `publish_period_ms` parameter below does.
- `dronecan_params_install(table, count)` - the parameters the node answers for, see below.

## Parameters

`uavcan.protocol.param.GetSet` (the firmware's table) and `uavcan.protocol.param.ExecuteOpcode`
(SAVE, ERASE) are served by the core; the firmware declares a static `DroneCanParamDescriptor`
table and installs it before `dronecan_init()` (`firmware/dronecan_stm32_ias/App/Src/app_params.c`).
A descriptor holds the name, the type (real, int, bool or string, the union `param.Value`
defines), the flags, the default/min/max, a pointer to the firmware's own variable and an
optional `on_change` hook. Reads and writes go straight to that variable, so a parameter is
the firmware's configuration, not a copy of it.

- **Name, then index.** A non empty `name` selects the parameter. An empty one falls back to
  `index`, which the DSDL restricts to enumeration: an indexed request is always answered with
  the current value and never writes.
- **Unknown is an answer, not an error.** An unknown name, an index past the table or an
  uninstalled table (count 0) answer with an empty name and an empty value, which is how the
  DSDL spells "no such parameter".
- **A refused write is visible.** Out of range, read only, a string longer than
  `string_capacity` or a value of a type the parameter does not declare: the write is dropped
  and the response still carries the value in force, which is what the client needs to see.
- **`on_change` runs after a successful write**, and also for each parameter an ERASE resets,
  which is what makes e.g. a runtime CAN FD switch take effect immediately.
- **SAVE is honest about persistence.** `dronecan_params_set_store()` registers the backend;
  without one the parameters are volatile and SAVE answers `ok = false`, so a client learns it
  rather than believing a write survived a reboot. ERASE resets every parameter to its default
  and answers `ok = true` either way. The STM32 medium implements the backend over the reserved
  parameters area, see below.
- **The responses mirror the transport**, like every other answer: `transfer->tao` decides
  whether the trailing name carries its length prefix, so a classic requester and an FD one
  both get a well formed answer. An FD answer leaves `canard` to pad the frame to a valid FD
  length, which is why a decoder must tolerate trailing padding on a non TAO payload.
- **`DRONECAN_PARAMS` (default 1)** compiles the two services, their codecs and the registry
  out. The firmware side of the gate is `app_params_install()`; the two air data firmwares
  cost about 5.5 KB of flash and 1 KB of RAM with two parameters, and nothing at all without
  them.

### Conformance

Point by point against `thirdparty/DSDL/uavcan/protocol/param/*` and the reference parameter
server that ships with libcanard (`thirdparty/libcanard/examples/ServoNode/servo_node.c`, the
same code in BatteryNode, ESCNode and RangeFinder):

- **Service ids and signatures** come from the generated headers, i.e. from the DSDL:
  `param.GetSet` 11 and `param.ExecuteOpcode` 10, request and response sharing the signature.
  The wire form itself is pinned byte for byte by vectors produced with the reference `dronecan`
  python library (`tests/test_params.c`), in both directions and over a real bus.
- **Name is preferred over index**, and index access is enumeration only: a value sent with an
  index and an empty name is not applied, the answer carries the value in force. That is what
  the reference server does too (`p != NULL && req.name.len != 0 && ...`), and why the table
  order is a stable, documented ordering (the DSDL requires one for index access to work).
- **The answer carries the value in force**, which is how a client learns that its write was
  refused: the DSDL asks for "the actual parameter value after the set request was executed".
  A refused value is never silently accepted, and a set of a type the parameter does not declare
  is refused instead of reinterpreted (the reference reads the field the _parameter's_ type
  implies, which turns a client type error into a garbage write).
- **An unknown name or an index past the table answer with an empty name and an empty value**,
  the DSDL's way of saying "no such parameter".
- **`default_value`, `min_value` and `max_value` are optional** and are reported when the
  descriptor declares them; min/max stay empty for bool and string parameters, as the DSDL
  requires, and the reference example does not implement them at all.
- **`ExecuteOpcode` acts on the opcode.** `argument` is reserved for opcodes that do not exist
  yet, so a non zero one does not fail a defined opcode, and the response always carries zero
  (the DSDL wants zero when `ok` is true, and no error code is defined for the false case).
  An unknown opcode answers `ok = false` instead of claiming success, and so does SAVE when no
  store is registered: the DSDL defines `ok` as "the operation has been performed successfully",
  and a node without storage has not performed it (the reference example answers true there,
  with an empty save body).
- **`ERASE` clears the store and puts the defaults back**, taking effect immediately rather than
  after a reboot (the DSDL allows both).
- **The transient model is the DSDL's first option**: "implementors may choose to make parameter
  set operations be immediately persistent, or can choose to make them temporary, requiring a
  ExecuteOpcode with OPCODE_SAVE". SAVE persists the whole table, not just what changed, so a
  configuration written by an older firmware version is complete after one SAVE.

## Parameters in flash

The store is the core's (`src/dronecan_param_store.c`): the record, the CRC, the ring order and
the calls into the hardware are platform independent, and a platform only supplies the medium
(`DroneCanParamMedium`, `include/dronecan_param_store.h`). The STM32 medium is
`port/dronecan_port_stm32_flash.c`, HAL flash for the reserved parameters area (16 KB at
`0x0803C000`, `include/dronecan_flash_layout.h`). The firmware attaches the medium and
registers the store before `dronecan_init()`, and restores right after:

```c
app_params_install();   /* the table, the medium and the store */
dronecan_init(&port);
app_params_load();      /* the values that were saved last */
```

The restore has to happen after `dronecan_init()`: a restored value runs its `on_change()`, and
those callbacks touch state that init resets (the CAN FD flag) or that has to exist already (the
task table), so restoring earlier would silently lose them. The application then registers its
publisher with `app_params_publish_period_us()`, i.e. with the restored period.

- **One record per page, eight of them, written as a ring** (`include/dronecan_param_store.h`
  has the layout: magic, sequence, length, CRC-16 over sequence/length/payload, then the
  payload). A save erases the page the next sequence maps to and programs the record there, so
  the record in force is intact until its successor is complete, and a power loss costs the
  newest change instead of the whole configuration. The previous record is also the fallback
  when the newest page turns out damaged, and an erased page simply fails the magic check: no
  state machine, no "first boot" special case, the firmware's initialized values are the
  defaults.
- **Reading is a memory read.** The STM32 pages are memory mapped, so its medium parses them
  in place and `load()` needs no RAM buffer; only the write path has one (the serialized blob
  and the framed record, ~520 B of `.bss` in the core).
- **The ring is host tested.** `tests/test_param_store.c` runs save, load, erase, the fallback
  after a damaged slot and a save interrupted between erase and program over an in-memory
  medium, i.e. the same calls a real medium gets. Only the medium itself needs a hardware check.
- **The payload is name keyed**, so a table may gain, lose or reorder parameters between
  firmware versions: entries this firmware does not know, entries whose type changed and
  strings that no longer fit are skipped, and the rest still applies. A structurally broken
  blob (wrong format byte, truncation, a trailing byte, an entry that cannot be stepped over)
  is refused as a whole, before anything is written to RAM.
- **A refused value is not a refused blob.** Values are applied through the setters, so a
  stored value outside a range this firmware narrowed stays at its default instead of
  invalidating the rest of the configuration.
- **Write wear.** Each save erases exactly one 2 KB page and moves to the next one, so a
  configuration lifetime spreads over all eight pages instead of hammering one.
- **The watchdog is widened for the operation.** A page erase blocks the main loop in
  `HAL_FLASHEx_Erase()`, which never kicks it, so the medium arms 4 s before the erase
  (`dronecan_iwdg_rearm_ms()`, called from its `begin`/`end` hooks) and the configured period
  again afterwards. ERASE wipes all
  eight pages, i.e. it is the longest operation at roughly a third of a second. The window in
  which a hung node takes longer to reset is bounded by the operation itself, and the
  watchdog has to be running already, which is why the firmware arms it in `app_init_early()`.
- **The page number follows the option bytes.** The HAL takes a bank relative page in dual
  bank mode and an absolute one otherwise (RM0444 PNB/BKER), and the store picks accordingly
  from `FLASH_OPTR`. The parameters live in the second half of the array either way, so the
  same address works on a chip that was never switched to dual bank mode.
- **The blob has a size limit**: `DRONECAN_PARAM_BLOB_MAX` (256 B) holds the name, the type and
  the value of every parameter, which is a lot of room for a sensor node and enough for the two
  air data tables. A firmware with a much larger table raises it; the record still has to fit
  one page, which the static assert in the store checks. A blob that does not fit makes SAVE
  answer `ok = false` instead of writing half of the configuration.
- **The area is reserved at link time too**: `board/stm32g0b1/STM32G0B1xx_FLASH.ld` gives the
  image 240 KB instead of the full 256 KB, so it can never be linked on top of the parameters.

## Porting to another MCU

The core is HAL free, so the protocol side comes along unchanged: GetSet, ExecuteOpcode, the
table, the setters, the blob and the whole record ring. A new platform fills two contracts, both
plain function pointer structs:

- **`DroneCanPort`** (`include/dronecan_port.h`) - the transport: init, tx, free running micros,
  optional reset, unique id, watchdog and TX completion reporting. One file per controller,
  `port/dronecan_port_stm32_fdcan.c` (FDCAN1 + IRQ + IWDG) is the STM32 one.
- **`DroneCanParamMedium`** (`include/dronecan_param_store.h`) - the parameter storage: `read`,
  `erase` and `program` per slot, plus optional `begin`/`end` around an operation, which is where
  a platform widens its watchdog. `port/dronecan_port_stm32_flash.c` is the example, about a
  hundred lines and no ring logic in it.

What a port has to do:

1. Set `DRONECAN_FLASH_LAYOUT_HEADER` to a header of its own, defining `DRONECAN_FLASH_PAGE`,
   `DRONECAN_FLASH_PROGRAM_UNIT`, `DRONECAN_OTA_PARAMS_BASE` and `DRONECAN_OTA_PARAMS_SIZE`
   (`include/dronecan_flash_layout.h` is the STM32G0B1 default). The store checks them at compile
   time, so a missing or wrong one is a build error instead of a write to a bad address.
2. Reserve the area outside the image: a linker script section, or a partition table entry where
   the platform has one.
3. Add a `dronecan_port_<platform>` target guarded by a marker target the SDK provides
   (`components/dronecan/CMakeLists.txt` carries the STM32 and the pattern for a non STM32 host)
   and link that target instead of `dronecan_port_stm32`.
4. Let the board hand the application its hardware. The board exports an include directory with a
   `dronecan_board.h` that names the port and the medium
   (`board/stm32g0b1/board/dronecan_board.h` defines `DRONECAN_BOARD_PORT` and
   `DRONECAN_BOARD_PARAM_MEDIUM`), and the App sources include that header by name and use only
   the two macros: `dronecan_watchdog_start(&DRONECAN_BOARD_PORT, ...)`,
   `dronecan_init(&DRONECAN_BOARD_PORT)`, `dronecan_param_store_attach(&DRONECAN_BOARD_PARAM_MEDIUM)`
   and `dronecan_params_set_store(&dronecan_param_store)`. Nothing under `App/` names the MCU, so
   the same application builds on another board that exports its own `dronecan_board.h`.

Two things no port can avoid:

- **A controller without CAN FD needs `-DDRONECAN_CANFD=OFF`** - `CANARD_ENABLE_CANFD` is ABI
  relevant, so canard, the generated messages and every application file have to agree, and
  `DRONECAN_CANFD_DEFAULT` then has to stay 0. Responses still mirror the transport of the
  request, so a classic node answers a classic requester.
- **The medium widens the watchdog itself.** A flash operation that blocks longer than the
  configured period cannot kick it, and only the platform knows its watchdog (`begin`/`end`).

The ring is host tested (`tests/test_param_store.c`), so a new port only has to get `read`,
`erase` and `program` right - that part needs a hardware check.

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
agree), and a platform that is not the STM32G0B1 sets `DRONECAN_FLASH_LAYOUT_HEADER` as well -
see Porting to another MCU.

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
  (`dronecan_flash_layout.h`), which the parameters use but nothing else does yet.
- **The 128 bit unique id is completed by the port.** `uavcan.protocol.HardwareVersion` wants
  16 bytes and reads an all zero one as "undefined", so a port whose hardware has fewer
  completes it itself: `port_get_unique_id()` copies the 96 bit STM32 UID and calls
  `dronecan_unique_id_complete()` from `port/dronecan_unique_id.h`, which hashes those 12
  bytes into the last 4. The tail follows the hardware only, never the firmware identity:
  `server/Entry` and a GCS key a device on this id, so a version bump must not mint a new node.
  The rule is pinned by `tests/test_services.c`.
- **GetNodeInfo carries the version, the commit and the image hash.**
  `software_version.major/minor` come from `DRONECAN_SW_VERSION_*`, `vcs_commit` is the build
  time `git rev-parse --short` (`DRONECAN_VCS_COMMIT`, `components/dronecan/CMakeLists.txt`,
  overridable for a build without git), and `image_crc` is CRC-64-WE over the image the node
  actually runs. The core reports the CRC only once a platform handed one in
  (`dronecan_fw_info_set_image_crc()`): without a value the `OPTIONAL_FIELD_FLAG_IMAGE_CRC`
  flag stays clear, so a node that cannot hash its own image does not claim a zero hash. On
  this board the board header hashes from the linker script's `_image_start`/`_image_end`,
  i.e. exactly the bytes `objcopy -O binary` writes, so a host reproduces the value with
  `arm-none-eabi-objcopy -O binary <elf> <bin>` plus CRC-64-WE over the whole file
  (`dronecan.dsdl.signature.Signature` in the DSDL tooling is the same hash). Note that
  DroneCAN GUI Tool's "Software version/CRC64" row joins the first box into
  `major.minor.commit` when the commit flag is set, which is why the version there reads
  `0.1.04163394`; the second box is `image_crc` and is empty for a node that does not report
  one.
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
- **The period is 500 ms** (`DRONECAN_WATCHDOG_TIMEOUT_MS`), 4000 ticks at the shortest
  divider step. Nothing blocks for longer than that today: a `dronecan_spin_once()` pass is
  burst limited and the periodic tasks only publish, so the margin is two orders of
  magnitude. Detection latency for a hung loop is that 500 ms, and the window between
  `dronecan_watchdog_start()` and the first kick, where a failed init is supposed to end in
  a reset loop, is short too. Anything that starts blocking for longer has to raise it: a
  64 KB bank erase is ~1.7 s, which is what the previous 4 s value was sized for.
- **The reset cause reaches the bus**, in `NodeStatus.vendor_specific_status_code`:
  bits 15..12 reason, bits 11..0 failing `port_init()` line. 0 = nothing recorded,
  1 = power/brown-out, 2 = NRST pin, 3 = software reset (`RestartNode`, OTA), **4 = IWDG**,
  5 = WWDG, 6 = low power, 7 = option byte loader. The reason is captured once per boot,
  while the `RCC_CSR` flags are still sticky.
- **A warm reboot hands a running watchdog to the next image** (only a power-on reset
  clears the IWDG), so a bootloader has to arm and kick a period of its own; it cannot count
  on the value the application chose. The application's 500 ms would cut a 64 KB bank erase
  (~1.7 s) short mid-flight, which is why any blocking operation has to size the timeout
  rather than inherit it.
- The watchdog covers hangs, not wrong behaviour. A loop that keeps iterating but stops
  doing useful work (deaf FDCAN, a task that never completes) still kicks it; that class of
  bug has to show up in the stats and deadlines instead.
