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
| `include/dronecan_can_params.h`    | The shared CAN transport parameters, see Parameters                                |
| `include/dronecan_can_bitrate.h`   | The arbitration bit rate the node finds for itself, see Arbitration bit rate       |
| `include/dronecan_ota.h`           | The update over DroneCAN: the file.Read client and the target contract             |
| `include/dronecan_ota_record.h`    | The record in the state page, shared with the bootloader, HAL free                 |
| `include/dronecan_param_store.h`   | Record layout, ring order and the medium contract, HAL free                        |
| `include/dronecan_crc64.h`         | CRC-64-WE, the hash `SoftwareVersion.image_crc` carries                            |
| `src/dronecan.c`                   | Transport pump, RX ring, scheduler, TX defaults, restart, client requests          |
| `src/dronecan_handlers.c`          | The core support matrix plus the per firmware fallback hook                        |
| `src/dronecan_params.c`            | Parameter lookup, range checks, defaults, the persistent blob                      |
| `src/dronecan_can_params.c`        | The shared `canfd_enabled` and `canfd_data_bitrate_mbps` parameters                |
| `src/dronecan_can_bitrate.c`       | The sweep for the rate of the bus, the parameter it is remembered in               |
| `src/dronecan_param_store.c`       | Record framing, CRC, the ring and the medium calls                                 |
| `src/dronecan_ota.c`               | The download session, the retry timer and the probation of an installed image      |
| `src/dronecan_ota_record.c`        | Serializing and validating the record                                              |
| `src/dronecan_crc64.c`             | Nibble table implementation of the CRC, see Behaviour notes                        |
| `src/msgs/msg_*.c`                 | One module per message (state + publish + on_request)                              |
| `cmake/dronecan_deps.cmake`        | Builds `canard` + `dronecan_msgs`, owns the ABI relevant libcanard options         |
| `cmake/dronecan_regen.cmake`       | Opt-in `dronecan_regen` target, driven by the firmware's message whitelist         |
| `port/dronecan_port_stm32_fdcan.c` | FDCAN1 + IRQ + IWDG, the transport of this board                                   |
| `port/dronecan_flash_stm32.h`      | The two flash operations the ports share (bank/page lookup, page erase, program)   |
| `port/dronecan_iwdg.h`             | HAL free IWDG timing math, pinned by the host tests                                |
| `port/dronecan_fdcan_timing.h`     | HAL free FDCAN timing math (both phases), pinned by the host tests                 |
| `port/dronecan_iwdg_stm32.h`       | Re-arming the running IWDG, for the flash medium and the update target             |
| `port/dronecan_port_stm32_flash.c` | The flash medium of the parameter store, see Parameters in flash                   |
| `port/dronecan_port_stm32_ota.c`   | The update target: the other bank's app region, see Firmware update                |
| `port/dronecan_port_stm32_i2c.c`   | The board's I2C1 as a `DroneCanI2c`, for an application sensor                     |
| `boot/dronecan_ota_boot.h`         | What a bootloader does before it starts the application                            |
| `boot/dronecan_ota_boot.c`         | The boot decision: check the other bank, prepare it, flip the swap, or nothing     |
| `tests/`                           | Host tests (Unity + fake port + in-memory bus + in-memory flash)                   |

The core is HAL free so it can be compiled and tested on the host. `boot/` is not part of the
core library: only a bootloader compiles it (see `dronecan_sources.cmake`), because its contract
needs the state page and both banks of the flash map, and a board without a mirrored layout has
no such thing.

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
- `dronecan_params_add(table, count)` - the same for a table a shared module brings, so a
  firmware does not have to copy it into its own; see below.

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
- **Shared tables are appended, not merged.** `dronecan_params_install()` clears the list and
  its table owns index 0; `dronecan_params_add()` appends after it (`DRONECAN_PARAM_MAX_TABLES`
  tables in total), which is what lets a module bring its own static descriptors. The CAN
  transport parameters come that way: `include/dronecan_can_params.h` installs `canfd_enabled`
  (bool, default `DRONECAN_CANFD_DEFAULT`, i.e. whether CAN FD frames are sent) and
  `canfd_data_bitrate_mbps` (int, Mbit/s, 0..5, default 0 = the arbitration rate, the _data_
  phase of CAN FD) with one `dronecan_can_params_install()` call per firmware. The arbitration
  phase rate is not a parameter of this kind: a node finds that one itself, see Arbitration bit
  rate. Both take effect on the next transfer: the data phase bit rate is programmed into the
  controller while it runs, and a rate its clock cannot generate is refused, so the answer
  carries the rate in force.
- **Unknown is an answer, not an error.** An unknown name, an index past the table or an
  uninstalled table (count 0) answer with an empty name and an empty value, which is how the
  DSDL spells "no such parameter".
- **A refused write is visible.** Out of range, read only, a string longer than
  `string_capacity` or a value of a type the parameter does not declare: the write is dropped
  and the response still carries the value in force, which is what the client needs to see.
- **`READ_ONLY` is storage the firmware owns, not a hidden parameter.** A client that walks the
  table sees it and can read it; every write is refused and answered with the value in force, so
  a user and the node can never fight over the same value. The answer also reports that value as
  the default, the minimum and the maximum - a value nobody can change has exactly one possible
  value, and a client that sees all three of them equal knows there is nothing to choose. A
  numeric range is deliberately _not_ declared for such a parameter: the store has to be able to
  restore whatever the firmware found, and a declared range would drop a value outside it. The
  store still saves and restores the value, which is what makes the flag usable for a value the
  firmware itself found - the detected CAN bit rate is the first one
  (`can_arbitration_bitrate_kbps`, see below). The flag is checked in the service's write path
  (`dronecan_param_set_*()`), not in the writers the restore uses.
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
  requires, and the reference example does not implement them at all. A read only parameter is
  the one exception: it answers the value in force as all three, so the wire itself says that
  there is nothing to choose (see the READ_ONLY bullet above).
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
`0x0801C000`, in the bank that is running; `board/stm32g0b1/board/dronecan_flash_layout.h`). The
firmware attaches the medium and registers the store before `dronecan_init()`, and restores right
after:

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
  bank mode and an absolute one otherwise (RM0444 PNB/BKER), and `port/dronecan_flash_stm32.h`
  picks between them from `FLASH_OPTR` and the address, so the same helper is right for every
  region and for a chip that was never switched to dual bank mode.
- **The blob has a size limit**: `DRONECAN_PARAM_BLOB_MAX` (256 B) holds the name, the type and
  the value of every parameter, which is a lot of room for a sensor node and enough for the two
  air data tables. A firmware with a much larger table raises it; the record still has to fit
  one page, which the static assert in the store checks. A blob that does not fit makes SAVE
  answer `ok = false` instead of writing half of the configuration.
- **The area is reserved at link time too**: the parameters sit at the top of each bank, outside
  the app region an update writes, and `board/stm32g0b1/STM32G0B1xx_FLASH.ld` links the image into
  its own 96 KB region (leaving room for the 16 KB the parameters take), so it can never grow
  over them.

## Arbitration bit rate

Every node on a bus has to be timed for the same rate, and a node that has no node id yet cannot
be told which one that is: if its controller is initialized with the wrong rate, its allocation
requests are noise to everybody else and their frames are noise to it. It is the only one that
can find out, and it has what it needs for that: its own attempt to be heard.
`include/dronecan_can_bitrate.h` + `src/dronecan_can_bitrate.c` run that search, so a node moved
to a bus that runs at another rate finds it and is allocated anyway.

- **Only for an allocatee.** The module is `#if DRONECAN_DNA`, i.e. it exists for a node whose
  node id is 0. A node with a fixed id is a manual node with a manual rate: it has no allocation
  to prove anything with, so it keeps the timing its FDCAN init programmed - and neither the
  sweep nor the parameter is compiled in. `DRONECAN_CAN_BITRATE_AUTO` (default 1) turns both off
  for an allocatee as well.
- **The sweep** walks `DRONECAN_CAN_BITRATE_CANDIDATES_KBPS` (1 Mbit/s, 500, 250, 125 kbit/s),
  starting with the rate the parameter holds, and programmes each one through the port's
  `set_bitrate()` hook. A candidate gets `DRONECAN_CAN_BITRATE_ATTEMPT_US` (1.2 s), longer than
  the 600..1000 ms request period of the DNA client, so at least one request and its answer fit
  in every window. A rate the controller's clock cannot divide exactly is refused by the port and
  skipped, and after the last candidate the sweep starts over: a node that hears nothing
  anywhere keeps looking, which is how it finds a bus that only comes alive later.
- **Proven means answered.** A candidate is accepted as soon as the transport counters move: a
  frame was received, or one of ours was acknowledged (a frame nobody acknowledges never
  completes - it drives TEC into bus-off instead). The address of a completed allocation counts
  as well and is checked on every pass, because it is the strongest proof there is and it can
  land between two samples of the counters. `DRONECAN_CAN_BITRATE_SAMPLE_US` (20 ms) is how
  often those counters are read; they only grow, so this decides how late an answer is noticed,
  not whether it is.
- **Proven does not mean "has a node id".** Once the bus has answered at a rate, changing it
  could not help: an allocator that stays silent is a different problem, and the DNA client
  keeps retrying on its own. So the sweep stops at the first rate that worked and never starts
  again - a rate is never changed under a running transport.
- **The parameter is read only.** `can_arbitration_bitrate_kbps` (int, kbit/s, default
  `DRONECAN_CAN_BITRATE_DEFAULT_KBPS` = 1000) always holds the rate in force, including the one
  an attempt is being made at, so it is never a "not known yet" placeholder, and a client sees
  which rate the node ended up on. A write is refused, so the value belongs to the bus and not to
  a user, and the response repeats the rate as the default, the minimum and the maximum as well,
  so a client sees at a glance that there is nothing to choose here; ERASE puts the parameter back
  to the default and the next boot starts looking from there.
- **Remembered once.** The rate that worked is written to the store (one save, only when it
  differs from the rate the node booted with, and only when a store is attached), which is what
  makes the next boot fast: the stored value is the first candidate. The write is held back until
  the node has its address, so the page erase that blocks the main loop cannot land in the middle
  of the allocation that proved the rate; `DRONECAN_CAN_BITRATE_SAVE_DELAY_US` (3 s) is the
  deadline for a node that only heard other nodes.
- **Nothing is disturbed.** The node transmits nothing of its own during a sweep - the only frame
  that can leave is a DNA request, which is what an anonymous node sends anyway - and a wrong rate
  is left behind after one window. The one cost is that a controller at the wrong rate ends in
  bus-off (TEC 248), which is why the port's `set_bitrate()` cancels the pending requests and
  leaves INIT: the next attempt has to be able to transmit, otherwise the sweep could never
  succeed.
- **Host tested** (`tests/test_can_bitrate.c`): the boot rate is tried first, a bus at 500 kbit/s
  is found and written down, the second boot needs one attempt and no write, a silent bus keeps
  walking the candidates, a received frame locks the rate, a refused rate is skipped, a node id
  locks and remembers, and a port without the hook is left alone.

## Firmware update

The node updates itself over the bus: an application side `uavcan.protocol.file.Read` client
downloads the image into the **other** bank, and a small bootloader - no DroneCAN stack, no
canard, no HAL outside the flash driver - checks it and flips the hardware bank swap over to it on
the next boot. A freshly installed image is not trusted: it has to prove that it can use the bus,
and if it does not, the bootloader flips back to the bank the previous image is still in. The three
parts are `src/dronecan_ota.c` (the download), `boot/dronecan_ota_boot.c` (the boot decision) and
`port/dronecan_port_stm32_ota.c` (the flash).

### The flow

1. The GUI tool sends `uavcan.protocol.file.BeginFirmwareUpdate` with its own node id and the
   path of the image it will serve. The node answers `ERROR_OK` **before** anything happens
   (the DSDL asks for exactly that) and switches to `MODE_SOFTWARE_UPDATE`.
2. The node asks the requester for the file in 256 byte chunks (`file.Read`, offsets 0, 256,
   512 ...) and writes each chunk into the app region of the **other** bank, erasing a page when
   a chunk starts on one. A short (possibly empty) answer is the end of the file, and a request
   that is not answered within a second is repeated a few times before the session is abandoned.
3. On the last chunk the node computes the CRC of what the download wrote, stores it in the
   record in its own state page - _"install the image in the other bank, this long, this CRC"_ -
   and restarts.
4. The bootloader checks that image (start vector and CRC), copies the boot region and the
   parameters into the other bank, hands it the `UNCONFIRMED` record and flips the bank swap. One
   option byte decides which bank the reset vector runs, so no image is copied and the one the
   update replaces stays untouched in the bank it came from.
5. The application confirms itself as soon as it has proven that it can use the bus: it got its
   node id from the allocator, or it heard a `NodeStatus` of another node. Confirming erases the
   record, i.e. the bank the replaced image sits in may be written over by the next update.
6. An image that never confirms is rolled back: after `DRONECAN_OTA_CONFIRM_TIMEOUT_US` of not
   proving anything (10 s) the application writes a revert request and restarts, and the
   bootloader flips back. An image that keeps resetting before it confirms is rolled back by the
   boot attempt counter instead (below).

The two criteria are the ones the standard leaves room for: a DNA node is only useful once the
allocator has given it an address, which proves that it both transmitted and received, and a
node with a static id shows the same by hearing somebody else. Both are checked once per
received transfer, so the confirmation costs nothing when there is nothing to confirm.

### The flash map

Both banks carry the same map, `DRONECAN_OTA_BANK_OFFSET` (128 KB) apart, so one build runs in
either of them and a flip moves the whole bank at once (`board/stm32g0b1/board/dronecan_flash_layout.h`
has the map and the static asserts that pin it):

```
0x08000000  boot code  14 KB   the bootloader, at the reset vector, never updated over the bus
0x08003800  ota state   2 KB   the record the application and the bootloader exchange
0x08004000  app        96 KB   the image is linked here and executes here
0x0801C000  config     16 KB   parameters, in the bank that is running
0x08020000  the same map again, one bank up: what a download writes into
```

- **One image runs at exactly one address**, so a single build covers the whole update: what
  changes between two updates is which bank the flash base maps to. `DRONECAN_OTA_IMAGE_MAX` is
  what one bank leaves for the image after the boot region and the parameters: 96 KB, against
  around 50 for the Debug build of the air data firmwares and 28 for Release.
- **The running image is never erased and never copied.** A download goes into the other bank, the
  install is an option byte, and the image an update replaces stays where it is - which is also
  the rollback, so it costs no copy either.
- **The boot region and the parameters are copied across before the flip**: the bank that is
  flipped to has to be able to boot on its own and to find the configuration, and the parameters
  are the ones the running image had when it was updated.
- **No region crosses a bank boundary**, so an erase is always a single bank operation. Writing
  the bank the code executes from is allowed (the CPU stalls until the page is done) and happens
  for the parameters. A write into the other bank does not stall anything.
- **An erase takes the physical bank, a read or write the swapped one.** `nSWAP_BANK` exchanges
  which half of the address space a bank is, and the erase is tied to the hardware bank, so the
  two disagree whenever the swap is set. `dronecan_flash_page_of()` in
  `port/dronecan_flash_stm32.h` is where they are put together again, and `test_flash_layout.c`
  pins it.

The record is 28 bytes at the start of the state page: magic, format version, state, `image_len`
(the bytes in the other bank that an install checks and flips to), `attempts` and `crc64` of that
image. The state page sits in the boot region, so a flip carries it along: the record that counts
is the one in the bank the flash base maps to. The application writes its own (`INSTALL`), the
bootloader writes the record of the bank it is about to flip to (`UNCONFIRMED`) and clears the one
it leaves behind, and an installed image asks for the flip back itself with `REVERT`. An erased
page reads 0xFF and fails the magic check, so "no update" and "a damaged record" are the same
harmless answer - the node boots the image it has - and a stale record in the bank that is not
running is never read.

Every step of an install is repeatable: the record stays `INSTALL` until the own page is cleared,
and the flip comes last, once the other bank has its boot region, its parameters and its record. A
power loss before the flip therefore repeats the step or leaves the running image alone, and one
around the flip either keeps this bank running or lands in the other one, whose record was written
before. The single step that cannot be repeated is the option byte write itself (below).

### The boot attempt counter

An unconfirmed image gets `DRONECAN_OTA_BOOT_ATTEMPTS` (3) starts. Each one decrements the
counter in the record; at zero the bootloader clears the record of the other bank and flips back,
so the image that ran before is trusted again (no record) and cannot start a rollback loop. The
counter only moves when the board really restarts, which is why the bootloader arms the watchdog
to 4 s (before it writes anything) and re-arms it before it jumps into the application: an image
that hangs before it arms its own watchdog, or one that faults into the startup file's
`Default_Handler` loop, resets back into the bootloader instead of hanging forever, and that reset
is what makes the rollback happen.

### What is not verified

The download has no checksum of its own: `file.Read` in this DSDL has no `crc64` field and the
transfer CRC of a multi frame transfer covers the bus only. What the bootloader checks is the
CRC-64-WE the application computed over the bytes that really landed in the flash, so a bad flash
write, a half programmed page or a download that was never completed is caught before the flip. A
payload that arrived corrupted _and_ was written correctly is not, and is only caught by the image
not confirming itself - which does catch it, at the price of one rollback.

The option byte write is the one irreversible step: it is programmed with the standard
option-byte sequence (the HAL does the complement and the wait), and the bootloader only touches
the swap bit, so RDP and the boot configuration keep their values. It follows a power loss the way
the option byte area does, and the bank it flips to is only reached when its image, boot region and
parameters are complete.

### Configuration and cost

| Macro                             | Default | What it does                                             |
| --------------------------------- | ------- | -------------------------------------------------------- |
| `DRONECAN_OTA`                    | 1       | Off compiles the service, the client and both codecs out |
| `DRONECAN_OTA_PATH_MAX`           | 200     | Longest `image_file_remote_path` accepted                |
| `DRONECAN_OTA_REQUEST_TIMEOUT_US` | 1 s     | How long a chunk request waits before it is repeated     |
| `DRONECAN_OTA_REQUEST_ATTEMPTS`   | 5       | Requests per chunk before the session is abandoned       |
| `DRONECAN_OTA_CONFIRM_TIMEOUT_US` | 10 s    | How long an installed image may take to prove itself     |
| `DRONECAN_OTA_BOOT_ATTEMPTS`      | 3       | Starts an unconfirmed image gets before a rollback       |

The update costs about 6 KB of flash in a Debug build (53.0 KB against 46.5 KB without it) and
nothing at all with `-DDRONECAN_OTA=0`, which is checked the same way the parameter gate is. The
bootloader is 7.4 KB of its 14 KB region, with the CRC scan and the swap step in it.

### Tests

`test_ota.c` drives the whole session over the fake bus against a fake file server: the wire
format of every message (reference vectors from `dronecan` 1.0.27), the chunking, the end of
file both ways, retries after a lost answer, the refusal of a second request, and the
confirmation and rollback of an installed image. `test_ota_boot.c` runs the boot decision over an
in-memory flash whose banks really swap, so an install, a rollback and the power loss in between
are pinned without a board, and `test_flash_layout.c` pins the map and the bank arithmetic. Only
the flash access of the two ports needs a hardware check. `test_client.c` drives the client
request table: two requests at once, a full table, a retry that updates its slot, a late answer,
an answer from another node and a transfer id wider than the wire carries.

## Porting to another MCU

The core is HAL free, so the protocol side comes along unchanged: GetSet, ExecuteOpcode, the
table, the setters, the blob, the whole record ring and the update session. A new platform fills
three contracts, all plain function pointer structs, plus the optional `DroneCanI2c` if it has
an I2C bus an application wants to read a sensor from:

- **`DroneCanPort`** (`include/dronecan_port.h`) - the transport: init, tx, free running micros,
  optional reset, unique id, watchdog, TX completion reporting and two bit rate hooks: the CAN FD
  data phase (`set_data_bitrate`, which is what `canfd_data_bitrate_mbps` and
  `dronecan_set_canfd_data_bitrate()` go through) and the arbitration phase (`set_bitrate`, which
  the sweep in `dronecan_can_bitrate.c` programmes and which has to leave the controller able to
  transmit at the new rate, i.e. out of bus-off and without the requests of the previous attempt
  pending). `port/dronecan_fdcan_timing.h` has the HAL free bit timing math for both phases of an
  M_CAN/FDCAN. One file per controller, `port/dronecan_port_stm32_fdcan.c` (FDCAN1 + IRQ + IWDG)
  is the STM32 one. A platform without a hook leaves the rates of that phase refused, and without
  `set_bitrate` the node runs at the rate its init programmed.
- **`DroneCanOtaTarget`** (`include/dronecan_ota.h`) - the update storage: `begin`, `write`,
  `commit`, `discard` for the download, and `unconfirmed`, `confirm`, `undo` for the probation of
  an installed image. `port/dronecan_port_stm32_ota.c` is the example: the app region of the
  other bank is erased page by page as the chunks arrive and the state page carries the record.
  A platform without a bootloader leaves the target NULL and the node answers every update
  request with an error.
- **`DroneCanParamMedium`** (`include/dronecan_param_store.h`) - the parameter storage: `read`,
  `erase` and `program` per slot, plus optional `begin`/`end` around an operation, which is where
  a platform widens its watchdog. `port/dronecan_port_stm32_flash.c` is the example, about a
  hundred lines and no ring logic in it.
- **`DroneCanI2c`** (`include/dronecan_i2c.h`) - optional, and not used by the core: a master I2C
  bus, so an application can read a sensor without naming a HAL. `port/dronecan_port_stm32_i2c.c`
  is I2C1 of the STM32G0B1 board over `HAL_I2C_Mem_Read`/`Mem_Write`, and the board header names
  it as `DRONECAN_BOARD_I2C`. A board that has no I2C at all simply does not define the macro,
  and an application that does not use a sensor never refers to it.

What a port has to do:

1. Own the flash map: it is a board property, so the board keeps the header and the firmware
   passes it to this component (`set(DRONECAN_FLASH_LAYOUT_HEADER "dronecan_flash_layout.h")`
   plus `set(DRONECAN_FLASH_LAYOUT_INCLUDE_DIR <board>/board)`, the way the firmwares of this tree
   do it; the STM32G0B1 one is `board/stm32g0b1/board/dronecan_flash_layout.h`). It has to define
   `DRONECAN_FLASH_PAGE`, `DRONECAN_FLASH_PROGRAM_UNIT`, `DRONECAN_OTA_PARAMS_BASE`,
   `DRONECAN_OTA_PARAMS_SIZE` and `DRONECAN_OTA_IMAGE_MAX`; `dronecan_param_store.h` and
   `dronecan_ota_record.h` refuse to compile without them, so a missing or wrong one is a build
   error instead of a write to a bad address. A platform that also has a bootloader of its own
   defines the state page, the boot region and the two banks as well (`DRONECAN_OTA_STATE_BASE`,
   `DRONECAN_OTA_BOOT_BASE`, `DRONECAN_OTA_BOOT_SIZE`, `DRONECAN_OTA_APP_BASE` and the
   `DRONECAN_OTA_OTHER_*` mirrors); `dronecan_ota_boot.h` is the only file that needs them, and
   an application never includes it.
2. Reserve the areas outside the image: a linker script section, or a partition table entry
   where the platform has one. The image has to be linked at `DRONECAN_OTA_APP_BASE` and it has
   to fit `DRONECAN_OTA_IMAGE_MAX`, and the vector table has to be moved there too
   (`VECT_TAB_OFFSET` on this board, asserted in `board/stm32g0b1/board/dronecan_board.h`).
3. Add a `dronecan_port_<platform>` target guarded by a marker target the SDK provides
   (`components/dronecan/CMakeLists.txt` carries the STM32 and the pattern for a non STM32 host)
   and link that target instead of `dronecan_port_stm32`.
4. Let the board hand the application its hardware. The board exports an include directory with a
   `dronecan_board.h` that names the port, the parameter medium and the update target
   (`board/stm32g0b1/board/dronecan_board.h` defines `DRONECAN_BOARD_PORT`,
   `DRONECAN_BOARD_PARAM_MEDIUM`, `DRONECAN_BOARD_OTA_TARGET` and `DRONECAN_BOARD_IMAGE_SIZE()`),
   and the App sources include that header by name and use only those macros:
   `dronecan_watchdog_start(&DRONECAN_BOARD_PORT, ...)`, `dronecan_init(&DRONECAN_BOARD_PORT)`,
   `dronecan_param_store_attach(&DRONECAN_BOARD_PARAM_MEDIUM)`,
   `dronecan_params_set_store(&dronecan_param_store)` and
   `dronecan_ota_attach_target(&DRONECAN_BOARD_OTA_TARGET)`.
   Nothing under `App/` names the MCU, so the same application builds on another board that
   exports its own `dronecan_board.h`. A board without an update leaves
   `DRONECAN_BOARD_OTA_TARGET` out and the firmware's attach call behind `#if DRONECAN_OTA`.
5. A board that updates over the bus also needs a bootloader: it applies the record before the
   application starts, which is what makes the flip and the rollback possible
   (`firmware/dronecan_stm32_boot` is the STM32G0B1 one, built from `dronecan_ota_boot.c` +
   `dronecan_ota_record.c` + `dronecan_crc64.c` and the board's startup, clock and flash HAL - no
   canard, no generated messages, and the application never compiles any of it). Its swap step
   needs the controller to have a bank swap option bit; without one, the bootloader is what has to
   copy the images instead.

   Two of its ops are platform specific in a way that is easy to get wrong: `image_ok` (the start
   vector and the CRC of the other bank) and `swap_set` (the option byte write, which resets the
   chip). Both are small; everything around them is `dronecan_ota_boot.c`.

Two things no port can avoid:

- **A controller without CAN FD needs `-DDRONECAN_CANFD=OFF`** - `CANARD_ENABLE_CANFD` is ABI
  relevant, so canard, the generated messages and every application file have to agree, and
  `DRONECAN_CANFD_DEFAULT` (and `DRONECAN_CANFD_DATA_BITRATE_DEFAULT`) then have to stay 0. There
  is no data phase to program either, so `dronecan_set_canfd_data_bitrate()` answers false for
  every rate and `canfd_data_bitrate_mbps` only ever reports 0. Responses still mirror the transport of the
  request, so a classic node answers a classic requester.
- **The platform widens the watchdog itself.** A flash operation that blocks longer than the
  configured period cannot kick it, and only the platform knows its watchdog (the parameter
  medium's `begin`/`end`, and the update target around each operation).

The ring is host tested (`tests/test_param_store.c`), the update state machines too
(`tests/test_ota.c`, `tests/test_ota_boot.c`), so a new port only has to get its flash
operations right - those need a hardware check.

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
- **The FD data phase bit rate is a runtime setting too.** `dronecan_set_canfd_data_bitrate(bps)`
  (0 = the arbitration rate) programs DBTP/TDCR and switches CCCR.BRS through a short INIT/CCE
  trip, and every FD frame then carries BRS with it; the `canfd_data_bitrate_mbps` parameter is the
  shared front end for it. The rate has to be exact - the data phase is a property of the whole
  bus - so a rate the controller clock cannot divide is refused instead of rounded, and that is
  why the STM32G0B1 board runs its FDCAN on PLLQ = 40 MHz (`SystemClock_Config()`):
  1/2/4/5/8 Mbit/s are exact there, while 64 MHz cannot do 5 Mbit/s at all. TDC
  (DBTP.TDC + TDCR.TDCO, one quantum) compensates the transceiver loop delay the controller
  measures itself, which is what the data phase of a fast FD frame needs. Both ends of the bus
  have to be reconfigured, and the frame in flight during the switch is lost: do it while the
  node is idle.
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
  answers first and resets after `DRONECAN_RESTART_DELAY_US`. The update ends the same way, so
  the last thing a server sees is the node claiming `MODE_SOFTWARE_UPDATE` and going away.
- **The client request table.** The update download is the first thing in the tree that asks
  another node for something, so `dronecan_request()` came with
  `dronecan_client_expect_response()`: a table of `DRONECAN_MAX_CLIENT_REQUESTS` outstanding
  requests, matched by data type id **and** source node, because a response has no entry in the
  handler table (that one is keyed by transfer type and data type id only).
  The answer reaches the caller only when its transfer id is the one the request carried:
  libcanard does **not** compare it, because the RX state of a response is created for the
  transfer we just accepted, so the slot does. That is what makes a retry safe - the late answer
  to the earlier try is dropped instead of writing a chunk twice - and it is also why the slot
  stores the id masked to the 5 bits the wire carries. An answer ends its expectation, so a
  caller that wants the next one arms it again; arming the same pair updates the slot in place
  (a retry), and a full table is a false. Two slots cost 16 B of RAM each and 344 B of Debug code
  (64 B in Release).
- **A request we originate follows the bus format** (`tao = !dronecan_canfd_enabled()`), like a
  broadcast does. A response mirrors the request it answers, so both directions of a service
  end up with the same TAO.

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
- **The bootloader does both.** `firmware/dronecan_stm32_boot/Boot/Src/boot_main.c` kicks the
  watchdog between the pages of a copy and re-arms it to 4 s before it jumps into the
  application, so an application that hangs before it arms its own - or one that faults into
  the startup file's `Default_Handler` - resets back into the bootloader instead of hanging.
  That reset is what makes the boot attempt counter of an unconfirmed image run down.
- The watchdog covers hangs, not wrong behaviour. A loop that keeps iterating but stops
  doing useful work (deaf FDCAN, a task that never completes) still kicks it; that class of
  bug has to show up in the stats and deadlines instead.
