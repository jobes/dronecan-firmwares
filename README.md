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
firmware/dronecan_stm32_rdacvdemulator/  application: base node for STM32G0B1CEU6, no measurements
```

Each firmware is a standalone CMake root project, and so is the bootloader: the directory name
is the target and the artifact.

A firmware directory holds nothing but its application:

```
firmware/dronecan_stm32_ias/
├── CMakeLists.txt       takes the firmware name from the directory, links the shared layers
├── CMakePresets.json    Debug / Release
└── App/
    ├── Inc/             app.h, fw_config.h, airspeed.h, msg_*.h
    └── Src/             app.c, app_params.c, airspeed.c, msg_*.c
```

| Firmware             | Publishes                                     | DSDL id | Bus               |
| -------------------- | --------------------------------------------- | ------- | ----------------- |
| `dronecan_stm32_ias` | `uavcan.equipment.air_data.IndicatedAirspeed` | 1021    | classic, FD ready |
| `dronecan_stm32_alt` | `uavcan.equipment.air_data.StaticPressure`    | 1028    | classic           |

`dronecan_stm32_rdacvdemulator` provides the shared system services without measurement
publishers. It targets STM32G0B1CEU6 with 512 KB flash and requires the bootloader's
`Debug-CE` or `Release-CE` preset. See its [build and flashing instructions](firmware/dronecan_stm32_rdacvdemulator/README.md).

Both air data firmwares publish at 20 Hz via `dronecan_add_task()` at the period `publish_period_ms` holds.
`dronecan_stm32_ias` reads its differential pressure sensor, see Airspeed sensor below; the static
pressure of `dronecan_stm32_alt` is still the stub in `App/Src/msg_static_pressure.c`. Transport,
watchdog, CAN FD policy and node identity come from the shared component, and each firmware only
chooses them in `App/Inc/fw_config.h`.

The hardware comes from the board, not from the application: `board/stm32g0b1/board/dronecan_board.h`
names the CAN port, the I2C bus and the parameter medium of this board, so nothing under `App/`
mentions the MCU and the same application sources build on another board (see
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
around 63 KB (ias, with the airspeed sensor) and the Release build around 35 KB, so the image
still has room to grow.

The bootloader only has to be flashed by hand once, at `0x08000000`: the first install copies it
(and the parameters) into the other bank before it flips, which is what makes that bank bootable
on its own.

## Airspeed sensor

`dronecan_stm32_ias` reads an XGZP6897D differential pressure sensor (CFSensor) on the board's
I2C1 (PB6/PB7) and publishes it as `uavcan.equipment.air_data.IndicatedAirspeed` (1021), the
airspeed in m/s with its variance, which is what **PX4** and a GCS subscribe to. It is published
at the `publish_period_ms` period from a non blocking sample, and it is silent while that sample
is stale (see the last bullet).

A node that has to feed an **ArduPilot** autopilot instead needs
`uavcan.equipment.air_data.RawAirData` (1027): `AP_Airspeed_DroneCAN` subscribes to that message
only (250 ms timeout) and computes the airspeed from `differential_pressure` itself. This node
used to publish both; RawAirData is not built in any more, so ArduPilot does not read it - it is
a PX4/GCS airspeed node.

- The sensor of this node is the **non-C series**, i.e. address `0x6D` with the command register
  `0x30`, the data register `0x06` (3 bytes pressure, then 2 bytes temperature) and the K factor
  table of the old datasheet. "XGZP6897DC" is a different device at `0x58`; a node built for one
  does not talk to the other.
- Pressure is `raw / K` in Pa, with `K = 2048` for the 2.5 kPa range of `XGZP6897D-2.5-2.5KPA`.
  **P1 is the pitot tube (total pressure), P2 the static port**: a pair plumbed the other way
  round measures the same differential pressure with the opposite sign and therefore **reads the
  same airspeed** - the driver uses the magnitude - and another range needs another K in
  `App/Src/airspeed.c`.
- Indicated airspeed is `sqrt(2 q / rho0)` with `rho0 = 1.225 kg/m3`, i.e. the range of the
  sensor is about 230 km/h. The node does not correct for altitude or temperature, so what it
  sends is indicated airspeed, and the consumer does the rest.
- `App/Src/airspeed.c` starts a conversion, waits for the sensor's own status bit to say that the
  result is ready and hands that sample to the publisher. **The oversampling follows
  `publish_period_ms`**: the driver picks the highest step whose conversion fits into half of the
  period - the times in the table were measured on this board (3,2 ms at 256x up to 36,7 ms at
  32768x, so the default 50 ms runs at 16384x) - and the status bit then confirms the wait, so a
  step that turns out slower than the table costs a poll instead of a stale reading.
- `airspeed_offset_pa` (float, Pa, default 0) is subtracted from the signed measured pressure.
  It corrects the sensor's zero error; it can be set manually or measured with
  `airspeed_calibrate`. Calibration requires equal pressure at both ports, protected from
  airflow, on the ground. Do not trap different pressures by sealing the ports separately.
- `airspeed_calibrate` (boolean, default false) starts a nonblocking **3 second** zero calibration
  when set to true. It averages fresh signed sensor pressures **before** offset, absolute value,
  threshold or scale and replaces `airspeed_offset_pa` with that average. Rewriting true does not
  restart the timer. It returns to false on completion; setting false manually cancels and keeps
  the previous offset. A sensor transfer failure cancels too. Completion requires at least three
  samples spanning at least two seconds and a recent final sample; otherwise the old offset is
  retained. There is no separate result parameter. During collection the old offset remains in
  use. This control is never saved or restored: it is always false after boot. Use the existing
  parameter **SAVE after completion** to persist the new offset.
- `airspeed_threshold_pa` (integer, Pa, default 0, range 0..255) forces reported IAS to zero when
  `abs(measured_pressure - airspeed_offset_pa) < airspeed_threshold_pa`. Equality uses the normal
  speed calculation; 0 disables the threshold. Above the threshold no pressure is subtracted and
  the normal scale still applies. Variance remains based on the corrected pressure before the
  threshold. Even the maximum threshold cannot affect calibration, but it can hide a bad zero
  when inspecting IAS: set it to 0 to check the calibration. The threshold is persisted by SAVE.
- `airspeed_scale` (float, default 1.0, 0..2) multiplies the reported airspeed; it is the
  installation error of the tube (its position error, a few percent), and it is calibrated **in
  the air**, against a reference: fly reciprocal headings at the speed of interest, `TAS` is the
  mean of the two GPS ground speeds, and the ratio of that to the indicated airspeed the node
  sends (`TAS * sqrt(rho/rho0)` - the node sends indicated airspeed, not TAS) is the scale. A
  known pressure source (a water column: 1 mm ~ 9.8 Pa, so 100 mm is a 40 m/s reading) does the
  same on the bench, but only for the sensor and its K, not for the installation. An error that
  depends on the angle of attack - the same tube reads a little differently in a climb, a descent
  and in level flight - is more than one scalar can take out. A pair of ports that is plumbed the
  wrong way round needs no correction from it: the driver reports the magnitude of the differential
  pressure, so such a pair reads the airspeed that belongs to it. The variance is scaled by
  `scale^2`, because the spread of the value scales with the value.
- `indicated_airspeed_variance` (m/s)^2 is estimated from the pressure, not left at 0. The error
  of one sample is the sum (in quadrature) of two parts, `AIRSPEED_ACCURACY_PERCENT` and
  `AIRSPEED_PRESSURE_FLOOR_PA` in `App/Src/airspeed.c`:
  - the datasheet's accuracy, which is a **relative** one: 2.5 % of the pressure that is being
    read, so a bigger reading carries a bigger error in Pa;
  - the floor, the pressure this sensor cannot resolve at all (noise plus what the calibration of
    `airspeed_offset_pa` leaves behind), a few Pa, independent of the reading.
    `v = sqrt(2q/rho0)` turns that pressure error into the airspeed spread it covers, and the
    interesting part is the ratio: the floor dominates at low pressure, the 2.5 % at high pressure,
    so **the reading gets relatively more accurate the faster the aircraft flies** - 4.2 % of the
    airspeed at 10 m/s, 1.6 % at 20 m/s, and 1.25 % (half of 2.5 %, the sqrt halves a relative error)
    from ~30 m/s up, which is all a 2.5 % gain error ever leaves. In variance terms: 0.17 at 10 m/s,
    0.10 at 20 m/s (the floor and the gain error are equal there, which is the most accurate absolute
    point), 0.16 at 30 m/s, 0.39 at 50 m/s. A pitot that sees nothing is the case with no reading to
    scale with (the pressure sits around 0 and the value around 0 m/s), and the floor answers it: a
    spread of `k*sqrt(floor)`, 2.86 m/s sigma and a variance of 8.2 for the 5 Pa the driver
    assumes.
    The datasheet's figure is a total error (linearity, hysteresis, repeatability, temperature) used
    as the 1 sigma of one measurement, so it errs on the safe side. The floor is the one number the
    datasheet does not give - measure it on the bench by watching how much a covered pitot jitters;
    0 makes the accuracy a pure 1.25 % of the airspeed, and 62.5 Pa (the accuracy at the top of the
    2.5 kPa range) makes it the conservative model where low airspeed is hopeless.
    Measured on this board: **0.33 Pa** of sample-to-sample noise at 4096x, but the zero also
    **drifts** (~0.5 Pa over seconds; CFSensor's own documentation warns that it walks away after
    pressure shocks), and 8x more averaging only bought ~1.25x less spread. The spread is drift,
    not white noise, which is why the 5 Pa the driver assumes is deliberately conservative and why
    a bigger oversampling is not a cure - re-zeroing is.
    That covered-pitot case is a _live_ sensor; a sensor that stopped answering is silent instead,
    see the next bullet.
- A sensor that stops answering **stops the traffic**: after 200 ms without a sample the node
  sends nothing at all, and a consumer times the source out on its own (PX4 after 1 s) and reports
  the failure. Deliberate - a 0 m/s would be a measurement the node never made, and a GCS cannot
  tell it from a sensor that works. `NodeStatus.health` goes WARNING after ~0.15 s and ERROR after
  ~1.5 s of failed reads, back to OK when the sensor answers. A node whose sensor is missing from
  the start looks exactly like that.

The driver talks to the board through `DroneCanI2c` (`DRONECAN_BOARD_I2C`), so no `HAL_` call
appears under `App/` - the STM32 implementation is
`components/dronecan/port/dronecan_port_stm32_i2c.c`. The payload of the message was checked
against the reference encoder of the DSDL (`dronecan` 1.0.27 on the host) while implementing it:
4 bytes, airspeed and variance as float16, byte for byte identical, NaN fields included.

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
