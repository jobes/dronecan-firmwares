![STORK Open Avionics](images/stork-brand.png)

# DroneCAN Airspeed

**In development** · STORK Open Avionics

Hardware and firmware documentation for the PCB1 board and `dronecan_stm32_ias` application.

[PDF documentation](DroneCAN-Airspeed.pdf) · [Bill of materials](BOM.csv) · [STORK hardware](https://www.stork-nav.app/hardware/)

![Fig. 1  /  Assembled board, front side. 3D visualization based on the EasyEDA design.](images/3d-front.png)

*Fig. 1  /  Assembled board, front side. 3D visualization based on the EasyEDA design.*

Board outline: **31.4 × 19.7 mm**. Two copper layers. Nominal input: **5 V**.

**Confirm the U5 variant before assembly**
The schematic specifies XGZP6897DC2.5HPDPN (±250 Pa, 0x58). The firmware expects XGZP6897D without the C suffix (±2.5 kPa, 0x6D). See page 6.

## Front and back views
The front carries the microcontroller, power supply, and CAN circuitry. The back carries the pressure sensor and programming pads.

![Fig. 2  /  Back side. The U5 pressure ports and five U6 programming pads are visible.](images/3d-back.png)

*Fig. 2  /  Back side. The U5 pressure ports and five U6 programming pads are visible.*

### Board orientation
The U3 JST-GH connector sits on the narrow end of the board. The U5 sensor sits on the opposite face from the microcontroller. The U6 pads are marked with their SWD signals. The plated hole at U7 connects to the EMI/ESD network.

### How the 3D views were made
The board outline and component placement come from the EasyEDA design. Component bodies, port heights, finishes, and markings are approximate. Use mechanical drawings and the dimensions of the actual parts when designing an enclosure.

## 2D PCB views
Each drawing looks straight at the indicated side. Trace colors distinguish the copper layers. Pads are shown in gold.

![Fig. 3  /  Front side with numbered U3 connector pads and the main circuit blocks.](images/pcb-front.png)

*Fig. 3  /  Front side with numbered U3 connector pads and the main circuit blocks.*

![Fig. 4  /  Back side with U5 and U6. Both views show traces, pads, and vias. GND pours are omitted.](images/pcb-back.png)

*Fig. 4  /  Back side with U5 and U6. Both views show traces, pads, and vias. GND pours are omitted.*

Nominal board thickness is approximately 1.6 mm, based on the design stackup.

## Schematic sheet P1
The original EasyEDA sheet contains five functional blocks. Enlarged views on this and the following pages show the individual signals and components.

![Fig. 5  /  Full EasyEDA sheet, Schematic1 / P1, sheet revision V1.0.](images/schematic.png)

*Fig. 5  /  Full EasyEDA sheet, Schematic1 / P1, sheet revision V1.0.*

![Fig. 6  /  3.3 V regulator and the U7-to-GND network through R3 and C6 in parallel.](images/schematic-power-emc.png)

*Fig. 6  /  3.3 V regulator and the U7-to-GND network through R3 and C6 in parallel.*

The 5 V rail supplies the CAN transceiver and the U2 linear regulator. The regulator supplies 3.3 V to the microcontroller, the transceiver logic interface, and the pressure sensor.

## CAN, power, and SWD
The U3 pinout follows the numbering on the schematic and the 2D front-side view. Verify the mating connector orientation and wire order before plugging it in.

![Fig. 7  /  JST-GH connector, input protection, common-mode choke, and U4 CAN transceiver.](images/schematic-can.png)

*Fig. 7  /  JST-GH connector, input protection, common-mode choke, and U4 CAN transceiver.*

| U3 pin | Signal | Function |
| --- | --- | --- |
| 1 | +5 V | 5 V input through the F1 resettable fuse. |
| 2 | CAN_L | CAN low through L1 and the R5 zero-ohm link. |
| 3 | CAN_H | CAN high through L1. |
| 4 | GND | Common ground. |

### CAN protection and termination
D1 protects the supply rail, D2 protects the CAN pair, and L1 suppresses common-mode noise. The board has no onboard 120 Ω resistor across CAN_H and CAN_L. Fit termination at both physical ends of the bus.

| U6 pad | Signal | Connection |
| --- | --- | --- |
| 1 | 3V3 | Programmer voltage reference (VTref). |
| 2 | SWCLK | PA14 / BOOT0. |
| 3 | SWDIO | PA13. |
| 4 | NRST | PF2 / NRST. |
| 5 | GND | Programmer ground. |

## Sensor and microcontroller
U5 measures differential pressure. The STM32 reads it over I²C1 and sends the calculated airspeed over FDCAN1.

![Fig. 8  /  STM32G0B1CCU7, 16 MHz crystal, power supply, and SWD.](images/schematic-mcu.png)

*Fig. 8  /  STM32G0B1CCU7, 16 MHz crystal, power supply, and SWD.*

![Fig. 9  /  U5 on the 3.3 V rail, with 4.7 kΩ pull-ups and C5 decoupling.](images/schematic-sensor.png)

*Fig. 9  /  U5 on the 3.3 V rail, with 4.7 kΩ pull-ups and C5 decoupling.*

| Source | Sensor | I²C address | Pressure range |
| --- | --- | --- | --- |
| EasyEDA / U5 | XGZP6897DC2.5HPDPN | 0x58 | ±250 Pa |
| Current firmware | XGZP6897D without C | 0x6D | ±2.5 kPa, K = 2048 |

PB6 = SCL, PB7 = SDA, PB8 = CAN RX, PB9 = CAN TX. Using the DC part specified in the schematic requires a driver that supports its register map and pressure conversion.

## Matching U5 to the airspeed range
Choose a pressure range that covers the aircraft’s expected maximum indicated airspeed with margin.

### Drop-in pressure-range variants
U5 can be a hardware drop-in swap to another XGZP6897D-family differential sensor if its package, pinout, 3.3 V operation, and pressure-port geometry match the PCB and enclosure. A lower full-scale pressure uses more of the sensor’s span at low airspeeds. A higher range leaves more headroom at high airspeeds.

### Translate airspeed into pressure
For this firmware’s IAS calculation, use q = ½ × 1.225 × v², with q in pascals and v in m/s. Select a positive pressure limit above the dynamic pressure at the highest expected IAS. The equivalents below are theoretical full-scale values before adding margin.

| Positive pressure limit | IAS (m/s) | IAS (km/h) |
| --- | --- | --- |
| 0.25 kPa (250 Pa) | 20.2 m/s | 72.7 km/h |
| 0.5 kPa (500 Pa) | 28.6 m/s | 102.9 km/h |
| 1.0 kPa (1000 Pa) | 40.4 m/s | 145.5 km/h |
| 2.5 kPa (2500 Pa) | 63.9 m/s | 230.0 km/h |
| 5.0 kPa (5000 Pa) | 90.4 m/s | 325.3 km/h |

### Match firmware to the exact part
With a compatible non-C variant at 0x6D, update AIRSPEED_RAW_PER_PA in App/Src/airspeed.c to the K factor for the selected range. The existing value of 2048 applies to the ±2.5 kPa part used by this build. A DC variant at 0x58 requires its own register map and pressure conversion.

### Verify the assembled variant
Confirm the exact order code and available range with the supplier. After replacing U5, re-zero it and verify the conversion against known differential pressures on the bench.

## DroneCAN and calibration
The dronecan_stm32_ias application publishes uavcan.equipment.air_data.IndicatedAirspeed (data type ID 1021).

### Telemetry
The com.inskycore.dronecan_node.ias_sensor node starts in Classical CAN mode and requests a dynamic node ID. After allocation, it publishes IAS in m/s and its variance in (m/s)². The current firmware does not publish RawAirData (1027), the message that ArduPilot uses for DroneCAN airspeed according to the project README.

### IAS calculation
The firmware subtracts the signed zero offset and takes the magnitude. IAS = sqrt(2 × |Δp − offset| / 1.225) × scale. A corrected pressure of 100 Pa gives about 12.8 m/s at the default scale. After 200 ms without a fresh sample, the node stops publishing IAS. Repeated read failures change NodeStatus.health.

| Parameter | Default | Behavior |
| --- | --- | --- |
| publish_period_ms | 50 ms | 10 to 1000 ms, or 20 Hz by default. The driver adjusts oversampling. |
| airspeed_offset_pa | 0 Pa | Signed zero-pressure offset, −4096 to +4096 Pa. |
| airspeed_calibrate | false | Set true to start a 3 s zero calibration. The flag clears on completion. |
| airspeed_threshold_pa | 0 Pa | 0 to 255 Pa. Pressure below the threshold gives zero IAS. |
| airspeed_scale | 1.0 | IAS multiplier from 0 to 2. Variance scales with its square. |

### Zero calibration
Apply equal pressure to both ports, set the threshold to 0, and trigger airspeed_calibrate. After the flag returns to false, check airspeed_offset_pa and the settled IAS. Use the SAVE parameter operation to persist the offset.

## Bring-up and troubleshooting
Use a current-limited power supply, an SWD programmer, and a DroneCAN adapter for the initial bench test.

### 1. Inspect and power the board
Check the U5 variant, U2 and D1 orientation, and C1/C2 polarity. With power disconnected, check the 5 V and 3.3 V rails for shorts to ground. At first power-up, measure both rails.

### 2. Flash the bootloader and application over SWD
From the repository root, build both targets, extract the binary images, and flash them. The bootloader starts at 0x08000000 and the application at 0x08004000.

```bash
build_bin() {
  local name=dronecan_stm32_$1
  (cd "firmware/$name" && cmake --preset Debug &&
   cmake --build --preset Debug) &&
  arm-none-eabi-objcopy -O binary "firmware/$name/build/Debug/$name.elf" "$1.bin"
}
build_bin boot && build_bin ias &&
  st-flash --freq 240 write boot.bin 0x08000000 &&
  st-flash --freq 240 write ias.bin  0x08004000
```

### 3. Connect CAN and confirm measurements
Run the dynamic node ID allocator in DroneCAN GUI Tool. Start with Classical CAN at 1 Mbit/s. Check NodeStatus and look for data type 1021. If the node shows up without IAS, check the sensor supply, the I²C address, and the driver variant.

### 4. Verify zero, pressure response, and firmware updates
After zero calibration, connect pitot total pressure to P1 and static pressure to P2 according to the installed sensor markings. Check the IAS response on the bench with a known differential pressure. Updates over CAN use ias.bin and the second flash bank, with rollback support.

## Assembly and sources
The table lists the main parts from the EasyEDA schematic and board. The accompanying BOM.csv contains all 28 PCB references.

| Ref. | Design part | Role |
| --- | --- | --- |
| U1 | STM32G0B1CCU7 | Microcontroller with FDCAN and I²C. |
| U2 | AMS1117-3.3 | 5 V to 3.3 V linear regulator. |
| U3 | SM04B-GHS-TB(LF)(SN) | 4-pin, 1.25 mm pitch JST-GH connector. |
| U4 | TJA1042TK/3/1J | CAN transceiver, 5 V supply and 3.3 V VIO. |
| U5 | XGZP6897DC2.5HPDPN | Schematic specification. Confirm variant. |
| U6 / U7 | Programming pads / 1-pin | SWD / EMI/ESD network. |
| D1 / D2 | SMAJ5.0A / PESD2CANFD24V-TR | Supply and CAN protection. |
| F1 / L1 | JK-SMD0805-020-30V / ACT1210-510-2P-TL00 | Resettable fuse and CAN common-mode choke. |
| X1 | X322516MLB4SI | 16 MHz crystal. |

### Project sources
hardware/dronecan-airspeed.eprj2 (PCB1, Schematic1/P1), the repository README.md, components/dronecan/README.md, and firmware/dronecan_stm32_ias/App/. The MCU pin configuration is in board/stm32g0b1/dronecan_stm32g0b1.ioc.

### Datasheet and verification scope
CFSensor XGZP6897D Datasheet EN V3.1, pp. 4 and 6, specifies the DC variant, its pressure range, and its I²C address. The documentation was checked against the EasyEDA data and firmware source. Electrical measurements, DRC/ERC, and physical board validation were outside its scope.

[CFSensor datasheet (PDF)](https://cfsensor.com/wp-content/uploads/2022/11/XGZP6897D-Pressure-Sensor-V3.1.pdf)

EasyEDA project SHA-256: `f2dfaa988a1038425d4bf83777485771d630ce3d10e96cee9266cdee0850fe93`.
