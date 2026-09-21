# dronecan-firmwares

One monorepo: the DroneCAN stack, the board support and the dependencies exist **once**, and
each firmware is only its own application.

```
components/dronecan/           DroneCAN node stack: transport, scheduler, handlers, ports, tests
board/stm32g0b1/               the board: CubeMX output (Core, Drivers, startup), .ld, .ioc
board/stm32g0b1/board/         the board's interface to the application: dronecan_board.h and the
                               flash map (dronecan_flash_layout.h)
thirdparty/                    libcanard, DSDL, dronecan_dsdlc (submodules) + generated messages
firmware/dronecan_stm32_boot/  bootloader: applies the update record and starts the application
firmware/dronecan_stm32_ias/   application: indicated airspeed node (CAN FD, node ID 42)
firmware/dronecan_stm32_alt/   application: static pressure node    (classic CAN, DNA node ID)
```

Each firmware is a standalone CMake root project, and so is the bootloader: the directory name
is the target and the artifact.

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

Both firmwares leave `DRONECAN_NODE_ID` unset (`App/Inc/fw_config.h`), so they start anonymous,
take their ID from the DroneCAN dynamic node ID allocator and publish nothing until they have
one - run an allocator (the DroneCAN GUI tool, or a gateway that does it) on the bus. That is
also what an application reports as "I work" after an update, see Firmware update below.

## Build

From the firmware directory:

```
cd firmware/dronecan_stm32_ias
cmake --preset Debug
cmake --build --preset Debug
```

Artifact: `firmware/dronecan_stm32_ias/build/Debug/dronecan_stm32_ias.elf`. The other firmware
is the same three commands in `firmware/dronecan_stm32_alt`, and the bootloader (which every
board with an update over the bus needs once) in `firmware/dronecan_stm32_boot`.

Host tests, from the repository root (no toolchain, no python):

```
cmake -S components/dronecan/tests -B build/host
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

VS Code: open this directory (single folder). `.vscode/settings.json` points CMake Tools at
`firmware/dronecan_stm32_ias`; point it at the other firmware directory to switch.

## Firmware update

Every application in this tree can update itself over the bus: it downloads the image a GCS
serves into the **other** bank, records it and restarts, and the bootloader checks it, copies the
boot region and the parameters across and flips the hardware bank swap over to it. An image that
does not prove itself afterwards - no node id from the allocator, and no `NodeStatus` of another
node heard - is rolled back by the same flip, because the image it replaced is still in the bank
it came from. `components/dronecan/README.md` has the whole design; this is what to do on the
bench.

Flashing the board by hand, bootloader first (it is never updated over the bus):

```
arm-none-eabi-objcopy -O binary firmware/dronecan_stm32_boot/build/Debug/dronecan_stm32_boot.elf boot.bin
st-flash --freq 240 write boot.bin 0x08000000
arm-none-eabi-objcopy -O binary firmware/dronecan_stm32_ias/build/Debug/dronecan_stm32_ias.elf app.bin
st-flash --freq 240 write app.bin 0x08004000
```

The application is linked at `0x08004000`, so the binary goes there and not to the flash base -
writing it to `0x08000000` would land it on top of the bootloader. Afterwards the update is the
DroneCAN GUI Tool's firmware update: pick the node, pick the `.bin`, and let it serve the file.
The node answers, downloads, restarts and comes back with the new image; watch it confirm
(`MODE_SOFTWARE_UPDATE` first, then normal traffic) or roll back.

`firmware/dronecan_stm32_ias/build/Debug/dronecan_stm32_ias.bin` is not produced by the build:
objcopy the ELF, as above. The image has to fit `DRONECAN_OTA_IMAGE_MAX` (96 KB, what one bank
leaves after the boot region and the parameters); the Debug build of the air data firmwares is
around 52 KB and the Release build around 28 KB, so the image has room to grow.

The bootloader only has to be flashed by hand once, at `0x08000000`: the first install copies it
(and the parameters) into the other bank before it flips, which is what makes that bank bootable
on its own.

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
  in `cmake/`. A firmware picks it by the `add_subdirectory()` line in its `CMakeLists.txt`. A
  board with an update over the bus exports `DRONECAN_BOARD_OTA_TARGET` too, and its own
  bootloader is a project like `firmware/dronecan_stm32_boot` that sets `DRONECAN_BOOTLOADER`
  instead of `DRONECAN_APP_DIR` when it adds the board directory.
- **Node id**: an application with a static id confirms itself as soon as it hears anybody, so a
  freshly updated node only leaves `MODE_SOFTWARE_UPDATE` behind once something else is on the
  bus. On an empty bench that never happens, which is worth knowing before reading a rollback as
  a firmware problem.

## Notes

- **CAN FD is a runtime switch, not a build variant.** `CANARD_ENABLE_CANFD=1` (the default
  of `DRONECAN_CANFD`) compiles FD in, `DRONECAN_CANFD_DEFAULT` in `App/Inc/fw_config.h`
  picks the boot state and `dronecan_set_canfd(true)` flips it at runtime: the flag is per
  frame, so no re-init is needed and TAO follows automatically. The board's controller is
  initialized in FD mode without bit rate switching, so both frame formats can leave at any
  time. A build with `-DDRONECAN_CANFD=OFF` is classic only and ignores the call.
- **The FD data bit rate is a parameter every firmware shares** (`canfd_data_bitrate_mbps`,
  Mbit/s, 0 = the arbitration rate; `components/dronecan/include/dronecan_can_params.h`), and
  `dronecan_set_canfd_data_bitrate()` changes it from application code. The board therefore runs
  its FDCAN on **PLLQ = 40 MHz** (`SystemClock_Config()`: VCO 320 MHz, PLLR /5 keeps SYSCLK at
  64 MHz): a data phase of 5 Mbit/s is exact only on a clock that divides the whole set
  1/2/4/5/8 Mbit/s, and 64 MHz cannot (it would be 4.92 or 5.33 Mbit/s, which no peer tolerates).
  A rate the clock cannot generate is refused, so the parameter answers the rate in force.
  Both ends of the bus have to be reconfigured, and a frame in flight during the change is lost.
- **The arbitration bit rate is found by the node itself.** A node without a node id cannot be
  told anything, so `components/dronecan/include/dronecan_can_bitrate.h` sweeps 1 Mbit/s, 500,
  250 and 125 kbit/s until the bus answers at one of them - a frame that arrived, or one of the
  node's own that was acknowledged - and remembers the rate that worked in the read only
  parameter `can_arbitration_bitrate_kbps`, which is also the rate the next boot starts with. It only exists
  for an allocatee (`DRONECAN_NODE_ID 0` in `App/Inc/fw_config.h`): a node with a fixed node id
  is a manual node with a manual rate, and neither the sweep nor the parameter is built in. The
  board's `MX_FDCAN1_Init()` still programmes 1 Mbit/s, so a DroneCAN bus that runs at the
  standard rate is not affected in any way.
- `board/stm32g0b1/CMakeLists.txt` is hand maintained: CubeMX regeneration writes a project
  `CMakeLists.txt` into the board directory and would overwrite it. The CubeMX generated
  `cmake/stm32cubemx/CMakeLists.txt` is used as it is (added as a subdirectory, so its relative
  paths stay valid).
- **The clock tree is hand maintained too.** `board/stm32g0b1/dronecan_stm32g0b1.ioc` carries the
  derived frequencies and the FDCAN bit timing but no PLL dividers and no FDCAN clock selection,
  so a CubeMX regeneration would put `SystemClock_Config()` (`PLLN 20`, `PLLQ /8`, `PLLR /5` =
  VCO 320 MHz, FDCAN 40 MHz, SYSCLK 64 MHz) and `MX_FDCAN1_Init()` (`RCC_FDCANCLKSOURCE_PLL`)
  back to the old 64 MHz PCLK1 tree and lose the FD data bit rates above 4 Mbit/s. The two
  functions are the source of truth for the FDCAN kernel clock, and the `.ioc` was updated to
  match them by hand.
- The toolchain (`board/stm32g0b1/cmake/gcc-arm-none-eabi.cmake`) is shared between boards and
  therefore does not add the linker script; the board does (`STM32G0B1xx_FLASH.ld` for an
  application, `STM32G0B1xx_BOOT.ld` for the bootloader).
- **The application does not start at the flash base.** It is linked at the OTA app region
  (`0x08004000`, 64 KB) and `system_stm32g0xx.c` moves `SCB->VTOR` there, which the board build
  turns on with `USER_VECT_TAB_ADDRESS` and `VECT_TAB_OFFSET=0x4000` and the board header
  asserts against the flash map. The bootloader at `0x08000000` is what the reset vector runs,
  and it starts the application from there.
- **The update works without copying an image.** The two banks carry the same map and
  `FLASH_OPTR.nSWAP_BANK` decides which one the reset vector runs, so an install is an option
  byte and a rollback is the same flip back - the image an update replaces is never touched. The
  price is that the bootloader and the parameters have to match in both banks, which is why an
  install copies those two regions across first. The image region is 96 KB of each 128 KB bank
  (Debug 52 KB, Release 28 KB), so the Debug build is no longer the tight one.
- **The bench flashing recipe is unchanged**: the bootloader at `0x08000000`, the application at
  `0x08004000`. The other bank starts out empty and is prepared by the first update.
- Git submodules live under `thirdparty/` (`libcanard`, `DSDL`, `dronecan_dsdlc`).
  `thirdparty/dronecan_msgs` is generated output and committed.
