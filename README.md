# dronecan-firmwares

One monorepo: the DroneCAN stack, the board support and the dependencies exist **once**, and
each firmware is only its own application.

```
components/dronecan/           DroneCAN node stack: transport, scheduler, handlers, ports, tests
board/stm32g0b1/               the board: CubeMX output (Core, Drivers, startup), .ld, .ioc
board/stm32g0b1/board/         the board's interface to the application: dronecan_board.h
thirdparty/                    libcanard, DSDL, dronecan_dsdlc (submodules) + generated messages
firmware/dronecan_stm32_ias/   application: indicated airspeed node (CAN FD, node ID 42)
firmware/dronecan_stm32_alt/   application: static pressure node    (classic CAN, DNA node ID)
```

A firmware directory holds nothing but its application:

```
firmware/dronecan_stm32_ias/
├── CMakeLists.txt       takes the firmware name from the directory, links the shared layers
├── CMakePresets.json    Debug / Release
└── App/
    ├── Inc/             app.h, fw_config.h, msg_*.h
    └── Src/             app.c, msg_*.c
```

| Firmware             | Publishes                                     | DSDL id | Bus               |
| -------------------- | --------------------------------------------- | ------- | ----------------- |
| `dronecan_stm32_ias` | `uavcan.equipment.air_data.IndicatedAirspeed` | 1021    | classic, FD ready |
| `dronecan_stm32_alt` | `uavcan.equipment.air_data.StaticPressure`    | 1028    | classic           |

Both publish at 20 Hz via `dronecan_add_task()`; the sensor read itself is the stub in
`App/Src/msg_*.c`. Transport, watchdog, CAN FD policy and node identity come from the shared
component, and each firmware only chooses them in `App/Inc/fw_config.h`.

The hardware comes from the board, not from the application: `board/stm32g0b1/board/dronecan_board.h`
names the CAN port and the parameter medium of this board, so nothing under `App/` mentions the
MCU and the same application sources build on another board (see
`components/dronecan/README.md`, Porting to another MCU).

`dronecan_stm32_ias` boots with its ID 42. `dronecan_stm32_alt` leaves `DRONECAN_NODE_ID`
unset, so it starts anonymous, takes its ID from the DroneCAN dynamic node ID allocator and
publishes nothing until it has one - run an allocator (the DroneCAN GUI tool) on the bus.

## Build

From the firmware directory:

```
cd firmware/dronecan_stm32_ias
cmake --preset Debug
cmake --build --preset Debug
```

Artifact: `firmware/dronecan_stm32_ias/build/Debug/dronecan_stm32_ias.elf`. The other firmware
is the same three commands in `firmware/dronecan_stm32_alt`.

Host tests, from the repository root (no toolchain, no python):

```
cmake -S components/dronecan/tests -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

VS Code: open this directory (single folder). `.vscode/settings.json` points CMake Tools at
`firmware/dronecan_stm32_ias`; point it at the other firmware directory to switch.

## Adding a message

1. Add the DSDL name to `DRONECAN_MESSAGES` in `thirdparty/dronecan_messages.cmake` (the union
   of what all firmwares use).
2. From any firmware: `cmake --build --preset Debug --target dronecan_regen` (needs `python3`
   with `dronecan` and `empy`).
3. Use it from the firmware: `App/Src/msg_<name>.c`, published from a `dronecan_add_task()`
   task, or received through `dronecan_set_app_handler_lookup()`.

Unused messages cost no flash: `dronecan_msgs` is a static library with one object file per
message, so only the referenced ones get linked.

## Adding a firmware or a board

- **Firmware**: copy `firmware/dronecan_stm32_ias` under a new name and edit `App/` only (node
  id + name in `App/Inc/fw_config.h`, own `msg_*.c`). The directory name becomes the target and
  the artifact, so there is nothing else to rename.
- **Board**: new directory under `board/` with its `CMakeLists.txt`, CubeMX output and toolchain
  in `cmake/`. A firmware picks it by the `add_subdirectory()` line in its `CMakeLists.txt`.

## Notes

- **CAN FD is a runtime switch, not a build variant.** `CANARD_ENABLE_CANFD=1` (the default
  of `DRONECAN_CANFD`) compiles FD in, `DRONECAN_CANFD_DEFAULT` in `App/Inc/fw_config.h`
  picks the boot state and `dronecan_set_canfd(true)` flips it at runtime: the flag is per
  frame, so no re-init is needed and TAO follows automatically. The board's controller is
  initialized in FD mode without bit rate switching, so both frame formats can leave at any
  time. A build with `-DDRONECAN_CANFD=OFF` is classic only and ignores the call.
- `board/stm32g0b1/CMakeLists.txt` is hand maintained: CubeMX regeneration writes a project
  `CMakeLists.txt` into the board directory and would overwrite it. The CubeMX generated
  `cmake/stm32cubemx/CMakeLists.txt` is used as it is (added as a subdirectory, so its relative
  paths stay valid).
- The toolchain (`board/stm32g0b1/cmake/gcc-arm-none-eabi.cmake`) is shared between boards and
  therefore does not add the linker script; the board does.
- Git submodules live under `thirdparty/` (`libcanard`, `DSDL`, `dronecan_dsdlc`).
  `thirdparty/dronecan_msgs` is generated output and committed.
