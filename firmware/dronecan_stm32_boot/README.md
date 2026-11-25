# firmware/dronecan_stm32_boot

The bootloader of the STM32G0B1 board. It is the third CMake root project in the tree and the
**only image that is never updated over the bus**: it is flashed by hand once, at the reset
vector, and from then on it is the part that makes an update real.

It exists because the three steps an update needs cannot be done by the application to itself:

- the bank an update lands in has to be made bootable (boot region and parameters copied over),
- the hardware bank swap has to be flipped over to it,
- and, when the new image never proves itself, the swap has to be flipped back.

Everything else is the application's: the download over DroneCAN lives in
`components/dronecan/src/dronecan_ota.c`, because that is where the stack is. See
`../../components/dronecan/README.md`, Firmware update.

## What it does on every boot

It reads the update record from the state page of the bank the flash base maps to and acts on it:

| Record | What happens |
| ------ | ------------ |
| none | nothing at all: the app region holds the image to run |
| `INSTALL` | the image in the other bank is checked (start vector and CRC-64-WE), the boot region (16 KB: the bootloader code and the state page) and the parameters (16 KB) are copied into that bank, `UNCONFIRMED` is written to its state page, the own state page is cleared, and the swap is flipped |
| `UNCONFIRMED` | one of `DRONECAN_OTA_BOOT_ATTEMPTS` (3) starts is spent; at zero both state pages are erased and the swap is flipped back |
| `REVERT` | the same flip back at once, without spending a start |

The flip is one option byte (`FLASH_OPTR.nSWAP_BANK`) plus `HAL_FLASH_OB_Launch()`, which resets
the chip: on success the flip never returns. Nothing is ever copied over the running image, which
is why a rollback is the same flip back into the bank the previous image still sits in. Every step
of an install is repeatable from the record, and the flip comes last, once the bank it lands in is
complete - so a power loss either repeats the step or leaves the running image alone.

Then it starts the application: `SCB->VTOR` to the app region, `MSP` to the image's stack, and a
jump to its reset vector.

### The watchdog

It arms the IWDG to 4 s before the first flash write (a bootloader stuck writing flash is retried
too) and re-arms it to 4 s again before it jumps into the application. An image that hangs before
it arms its own watchdog, or one that faults into the startup file's `Default_Handler` loop,
therefore resets back into this bootloader instead of hanging forever - and that reset is what
makes the boot attempt counter of an unconfirmed image run down. Inside a copy the watchdog is
kicked once per page (`~25 ms` per erase).

## What it is built from

| File | Role |
| ---- | ---- |
| `Boot/Src/boot_main.c` | this bootloader: the watchdog, the flash operations on the state pages, the page by page copy, the option byte write, starting the application |
| `../../components/dronecan/boot/dronecan_ota_boot.c` | the decision itself, platform independent (the record states above) |
| `../../components/dronecan/src/dronecan_ota_record.c` | the record format, shared with the application |
| `../../components/dronecan/src/dronecan_crc64.c` | CRC-64-WE, the hash the record carries |
| `../../board/stm32g0b1` | startup, clock and the flash HAL of the board (`DRONECAN_BOOTLOADER ON` picks the boot variant and `STM32G0B1xx_BOOT.ld`) |

No canard, no generated messages, no DroneCAN stack: the bootloader cannot be updated over the
bus, so it stays small and boring. Debug build: **7580 B of its 14 KB region (52.9 %)**.

## The flash it assumes

The map is the board's (`../../board/stm32g0b1/board/dronecan_flash_layout.h`), and both banks
carry the same one, `0x20000` apart:

```
0x08000000  boot code  14 KB   pages 0..6     this bootloader, at the reset vector
0x08003800  ota state   2 KB   page 7         the record the application and the bootloader exchange
0x08004000  app        96 KB   pages 8..55    the image, linked here and executed here
0x0801C000  config     16 KB   pages 56..63    parameters, ring of one record per page
```

The record that counts is the one in the bank the flash base maps to: the application writes its
own, this bootloader writes the one of the bank it is about to flip to. A flip moves the whole
bank, so the boot region and the parameters have to match in both before it happens - which is
exactly what an install copies across.

## Build and flash

```
cd firmware/dronecan_stm32_boot
cmake --preset Debug
cmake --build --preset Debug

arm-none-eabi-objcopy -O binary build/Debug/dronecan_stm32_boot.elf boot.bin
st-flash --freq 240 write boot.bin 0x08000000
```

The ELF is `build/Debug/dronecan_stm32_boot.elf`; the build does not produce a `.bin`, objcopy it
as above. The adapter speed matters on this board, see the root README.

**Flashing it replaces whatever sits at `0x08000000`.** On a board that still runs a monolithic
application (built before the boot/app split) that application is gone afterwards, so the
application has to be flashed too, at `0x08004000`:

```
cd firmware/dronecan_stm32_ias
cmake --preset Debug
cmake --build --preset Debug

arm-none-eabi-objcopy -O binary build/Debug/dronecan_stm32_ias.elf app.bin
st-flash --freq 240 write app.bin 0x08004000
```

After that the bootloader is never touched again: the first install copies it into the other bank
before flipping, which is what makes that bank bootable on its own. Writing an application to
`0x08000000` would land it on top of the bootloader.

## Traps (verified on the bench, 2026-09-18)

- **The option byte write is the only step that cannot be repeated.** Everything else is
  idempotent, but a power loss inside `OPTSTRT`/`OBL_LAUNCH` is the one window that can leave the
  node unreachable without a debugger. It is the last step of an install, and supply supervision
  (BOR) is what covers it, not software.
- **The `OPTR` readback shows the old value until `OBL_LAUNCH`.** The write is staged; never
  validate it by reading the register back.
- **A swap into a bank without a valid image lands in the ROM bootloader** (PC at `0x1FFF...`).
  It cannot happen from here: an install prepares the destination bank (boot region, parameters,
  record) and only then flips.
- **Erase follows the *physical* bank, not the address.** `nSWAP_BANK` exchanges which half of the
  address space a bank appears in, but `FLASH_CR.BKER` still means the physical bank, so the
  shared helper in `../../components/dronecan/port/dronecan_flash_stm32.h` inverts the bank when
  the swap is on. Without it the erase takes the running image.
- **Only the swap bit is written.** `OB_USER_BANK_SWAP` leaves the rest of `FLASH_OPTR` alone (RDP
  stays at 0, dual bank stays enabled), and that one bit change is the whole install.
- The bootloader never erases the code it runs from, and never writes outside its own state page
  and the other bank's copy area during an install.

## What it does not do

- It does not talk to anything: no CAN, no download, no node id. An image can only be updated
  while the application runs and speaks on the bus.
- It does not test whether the new image is *good*, only whether it is *there* and *startable*
  (vector table plus CRC-64-WE) and whether it can use the bus afterwards. A node that measures
  wrong confirms itself like any other image.
- Recovery when there is no startable image at all: the board resets into this bootloader forever
  and only the debugger gets it back (SWD, `st-flash`), which is also why the bootloader sits at
  the reset vector and never erases itself.

## STM32G0B1CE (512 KB)

The default Debug/Release presets retain the STM32G0B1CC 256 KB layout. For
`dronecan_stm32_rdacvdemulator` on STM32G0B1CEU6, use `Debug-CE` or `Release-CE`
for both configuration and build. These use two 256 KB banks and a 224 KB image region;
the bootloader still goes at `0x08000000` and the application at `0x08004000`.
Do not mix the CC bootloader with a CE application. The matching density is selected
by `DRONECAN_STM32_FLASH_KB=512`.
