# dronecan_stm32_rdacvdemulator

Minimal DroneCAN application for **STM32G0B1CEU6** (512 KB flash, 144 KB RAM).
Software/hardware version: 0.1. Node name: `com.inskycore.dronecan_node.rdacvdemulator`.

The application uses the same shared board and stack as `dronecan_stm32_ias`:

- Dynamic node ID allocation and arbitration bit rate detection.
- NodeStatus heartbeat, GetNodeInfo (including image CRC), GetTransportStats and RestartNode.
- Classic CAN by default, CAN FD available through the shared CAN parameters.
- GetSet and ExecuteOpcode, including SAVE/ERASE and persistent CAN parameters.
- Independent watchdog and DroneCAN firmware update with confirmation and rollback.

There are no sensor drivers, measurement publishers, application tasks or measurement
parameters. The main loop only runs the DroneCAN stack. RDAC emulation is not implemented yet.

Board wiring/clock assumptions are inherited from `board/stm32g0b1`: a 16 MHz HSE,
FDCAN1 on PB8 (RX)/PB9 (TX), and the existing GPIO/I2C initialization. No sensor is accessed.
Confirm these assumptions against the physical board before flashing.

## Build

From this directory:

```sh
cmake --preset Debug
cmake --build --preset Debug
# Or use Release for both commands.
arm-none-eabi-objcopy -O binary build/Debug/dronecan_stm32_rdacvdemulator.elf build/Debug/dronecan_stm32_rdacvdemulator.bin
```

## First flash and subsequent updates

The CE device needs the **512 KB bootloader build**, not the default CC (256 KB) build.
From `firmware/dronecan_stm32_boot`:

```sh
cmake --preset Debug-CE
cmake --build --preset Debug-CE
arm-none-eabi-objcopy -O binary build/Debug-CE/dronecan_stm32_boot.elf build/Debug-CE/dronecan_stm32_boot.bin
st-flash --freq 240 write build/Debug-CE/dronecan_stm32_boot.bin 0x08000000
```

Then, from this firmware directory:

```sh
st-flash --freq 240 write build/Debug/dronecan_stm32_rdacvdemulator.bin 0x08004000
```

These commands assume a fresh device with the default bank mapping. Subsequent updates use
DroneCAN GUI Tool and the application `.bin`. Run a dynamic node ID allocator on the bus;
the shared OTA mechanism confirms an updated image after allocation or reception of another
node's NodeStatus, and rolls it back if it cannot confirm.

The two 256 KB banks each contain 14 KB boot code, 2 KB OTA state, 224 KB application
and 16 KB parameters. The application starts at `0x08004000`, parameters at `0x0803C000`,
and the other bank at `0x08040000`. Application and bootloader must use the same map.
The bank geometry follows ST's [RM0444 reference manual](https://www.st.com/resource/en/reference_manual/dm00371828-stm32g0x1-advanced-armbased-32bit-mcus-stmicroelectronics.pdf).

## Validation

Host tests can exercise the CE layout, including OTA and rollback:

```sh
cmake -S components/dronecan/tests -B build/host-ce -DDRONECAN_STM32_FLASH_KB=512
cmake --build build/host-ce
ctest --test-dir build/host-ce --output-on-failure
```

Run these commands from the repository root. The default host test build exercises CC.
Hardware flashing and a real bus update must be verified on the target board.
