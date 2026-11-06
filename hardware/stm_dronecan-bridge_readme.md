# STM DroneCAN Bridge

`stm_dronecan-bridge` is a hardware platform for connecting external equipment to a **DroneCAN** network. It is designed to exchange measurements, status information, and commands with devices using CAN, CAN FD, RS-232, RS-485, and discrete signals.

Planned integrations include the **MGL RDAC VD** engine monitoring module, the **KRT2** radio, and other equipment with documented communication interfaces. Device-specific firmware translates each device's protocol into suitable DroneCAN messages and commands.

## Project goals

- **Bring existing equipment into DroneCAN.** Make data from legacy serial devices, external CAN networks, and discrete sensors available to other nodes on a shared network.
- **Provide a common interface platform.** Support multiple device families through reusable hardware and separate firmware drivers, reducing the need for a dedicated converter board for each device.
- **Support communication in both directions.** Publish measurements and status information, and deliver supported commands from DroneCAN to external equipment.
- **Separate network ground domains.** Isolate the main DroneCAN connection from the bridge electronics and external interfaces to reduce ground-loop coupling.
- **Accommodate practical field wiring.** Provide screw-terminal connections, transient suppression, conditioned signal inputs, and selectable pull-ups, termination, and RS-485 bias.
- **Make communication failures visible.** The firmware is intended to detect stale data and disconnected devices, report diagnostics, and define output behavior during startup and communication loss.
- **Remain extensible.** Add new protocols and device mappings as firmware modules, with electrical adapters where a device requires a different signal interface.

## Project status

This README describes the hardware in [stm_dronecan-bridge.eprj2](stm_dronecan-bridge.eprj2). Connector pinouts, component references, and DIP switch functions are based on its current electrical connectivity.

The repository contains a shared DroneCAN stack and applications for other nodes. **A dedicated bridge firmware application and RDAC VD/KRT2 drivers are not yet present.** Device integrations and firmware behavior described as goals or planned features still require implementation and prototype testing.

## Hardware interfaces

| Interface | Hardware | Intended use |
| --- | --- | --- |
| CAN1 / DroneCAN | Galvanically isolated CAN port, ISO1042, JST-GH connector | Connection to the main DroneCAN network |
| CAN2 | Separate CAN port, TPT1334 | External CAN or CAN FD network |
| RS-232 A and B | Two TX/RX channels, SP3232E | Serial equipment and device control protocols |
| RS-485 | One two-wire, half-duplex port, SP3485E | RS-485 devices and multidrop networks |
| IN0–IN3 | Four conditioned inputs using an LM2901 comparator | Contacts, discrete states, and firmware-dependent pulse acquisition |
| OUT0–OUT5 | Six open-drain outputs using 2N7002 MOSFETs | Pulling external signal lines to GND |
| SWD | MCU programming and debug interface | Initial firmware installation and development |

The controller is an **STM32G0B1CCU7**, with two FDCAN controllers and an external 16 MHz oscillator. The CAN transceivers support CAN FD; usable bit rates and operating modes depend on the firmware, wiring, and connected nodes. Conversion between an external CAN/CAN FD protocol and DroneCAN requires application-level message mapping.

**UART connectivity:** the MCU's serial channels reach the external terminals through RS-232 and RS-485 transceivers. There is no dedicated connector exposing a direct TTL/CMOS UART. A device with a 3.3 V or 5 V logic-level UART needs suitable level conversion before connection to an RS-232 port.

## Power and isolation

The board takes **regulated 5 V through U5**. The input passes through the **F1 500 mA fuse**. Direct connection of a 12 V or 24 V vehicle supply requires an external regulated power supply.

| Domain | Schematic nets | Circuits |
| --- | --- | --- |
| DroneCAN side | `can5V`, `canGND` | Input power and the bus side of isolated CAN1 |
| Bridge and external-device side | `5V`, `3V3`, `GND` | MCU, CAN2, RS-232, RS-485, and discrete I/O |

**U15 IB0505XT-1WR3** provides an isolated 5 V supply for the bridge electronics. **U16 AMS1117-3.3** generates the 3.3 V rail. The isolated converter is rated at 1 W, or up to 200 mA at its 5 V output; this is a converter rating, not the board's measured input consumption or an available external-device power budget.

**U3 ISO1042** transfers CAN1 signals across the isolation barrier. CAN2, RS-232, RS-485, and discrete I/O share `GND` with the MCU. Wiring and debug connections should preserve the intended separation between `canGND` and `GND`.

**VPU** (`PULL_UP_VOLTAGE`) accepts an external voltage for the selectable input and output pull-up resistors. It is a pull-up reference, not the board's main supply input or a regulated power output. Its voltage must suit both the connected equipment and the board's signal circuits.

## Input protection and signal conditioning

The design uses several complementary measures: fusing on the supply, TVS devices on exposed lines, common-mode filtering on CAN, galvanic isolation on CAN1, and comparator-based conditioning on discrete inputs. Their roles are summarized below.

| Connection | Components | Function |
| --- | --- | --- |
| 5 V power input | F1, D1 `SMAJ5.0A` | F1 interrupts excessive current according to its fuse characteristics; D1 shunts supply transients to `canGND` on the fused rail |
| CAN1 | D2 `PESD2CANFD24V-TR`, L1 `ACT1210D-510-2P-TL00` | TVS protection on CAN_H/CAN_L and common-mode noise filtering, referenced to `canGND` |
| CAN1 isolation boundary | U3 ISO1042 and U15 isolated DC/DC converter | Separate both signal transfer and power between the DroneCAN side and bridge electronics |
| CAN2 | D16 `PESD2CANFD24V-TR`, L2 `ACT1210D-510-2P-TL00` | TVS protection and common-mode noise filtering, referenced to `GND` |
| RS-485 A/B | D15 `PSM712-LF-T7` | Transient suppression on the external differential pair, referenced to `GND` |
| RS-232 A/B | U11 SP3232E | RS-232 level conversion and the transceiver's integrated ESD protection; no separate external TVS array is fitted on these four signal lines |
| IN0, IN1, IN2, IN3 | D8, D7, D9, D5 respectively, all `SMAJ16A` | Individual TVS clamps from each external input to `GND` |
| OUT0–OUT5 | D11, D3, D4, D6, D13, D12 respectively, all `SMAJ16A` | Individual TVS clamps from each external output to `GND` |

### Discrete input path

Each IN0–IN3 channel follows the same arrangement:

1. A TVS diode on the external signal net diverts transient current toward `GND`.
2. A **56 kΩ series resistor and 10 kΩ resistor to GND** attenuate the signal and limit current into the comparator input network.
3. One channel of **U9 LM2901** compares the conditioned signal against a shared reference derived from 3.3 V.
4. **220 kΩ positive feedback** introduces hysteresis to reduce repeated switching around the threshold.
5. A **4.7 kΩ pull-up to 3.3 V** sets the comparator output's logic-high level for the MCU.

Optional **10 kΩ pull-ups to VPU**, selected by U10, can provide excitation for contacts or compatible open-collector/open-drain signals. Their use depends on the electrical requirements of the external device.

This arrangement keeps the external signal off the MCU pin and converts it into a digital state. These channels are intended for state and pulse acquisition; they are not specified as precision analog measurement inputs. Switching thresholds, supported pulse rates, and allowable operating voltages need to be characterized for the intended application.

### Output and startup behavior

Each open-drain output uses a **2N7002 MOSFET**, a **220 Ω gate resistor**, and a **100 kΩ gate pull-down**. The pull-down biases the transistor off while the MCU pin is undriven. Firmware must still define the required startup and fault behavior. Each output also has its own TVS diode and a selectable 10 kΩ pull-up to VPU.

RS-485 driver enable has a **10 kΩ pull-down, R52**, which biases the transmitter disabled while the control pin is undriven. The receiver remains enabled, so firmware must account for its receive data while transmitting.

### Protection limits

TVS part numbers and stand-off voltages are **not operating-voltage specifications for a complete interface**. A TVS clamps at a higher voltage than its nominal stand-off value, and protection depends on pulse energy, source impedance, grounding, and the protected circuit. Likewise, a common-mode choke filters noise and does not provide galvanic isolation.

The current design does not provide a dedicated reverse-polarity blocking element on the 5 V input or a dedicated TVS clamp on VPU. Use a correctly polarized regulated supply and a suitable VPU source. Component-level protection ratings do not establish board-level EMC, surge, or isolation compliance; those require testing of the assembled system.

## Connectors and pinouts

Numbers below are **footprint pin numbers**. Identify pin 1 and the actual connector orientation before wiring. A bottom-side view is mirrored relative to a top-side view; table order does not imply left-to-right order in either view.

**TX and RX are named from the bridge's perspective:** TX sends from the bridge; RX receives into the bridge.

### U5 — DroneCAN and power input

Four-pin JST-GH, `SM04B-GHS-TB(LF)(SN)`.

| Pin | Function |
| --- | --- |
| 1 | +5 V input, before F1 |
| 2 | CAN1_H |
| 3 | CAN1_L |
| 4 | canGND |

Mounting pads 5 and 6 connect to `canGND`; they are not additional cable contacts.

### CN1 — RS-232 and RS-485

| Pin | Signal | Function |
| --- | --- | --- |
| 1 | RS232_RX_B | Channel B input; connect to the external device's TX |
| 2 | RS232_TX_A | Channel A output; connect to the external device's RX |
| 3 | RS232_RX_A | Channel A input; connect to the external device's TX |
| 4 | RS485_B | RS-485 B line |
| 5 | RS485_A | RS-485 A line |

### CN2 — discrete inputs and OUT0

| Pin | Signal |
| --- | --- |
| 1 | IN0 / SIG_IN_0 |
| 2 | IN1 / SIG_IN_1 |
| 3 | IN2 / SIG_IN_2 |
| 4 | IN3 / SIG_IN_3 |
| 5 | OUT0 / SIG_OUT_0 |

### CN3 — ground, VPU, CAN2, and RS-232 B

| Pin | Signal | Function |
| --- | --- | --- |
| 1 | GND | Shared reference for the external interfaces |
| 2 | VPU / PULL_UP_VOLTAGE | External voltage for selectable pull-up resistors |
| 3 | CAN_L | CAN2_L |
| 4 | CAN_H | CAN2_H |
| 5 | RS232_TX_B | Channel B output; connect to the external device's RX |

RS-232 channel B therefore uses **CN1.1 for RX** and **CN3.5 for TX**. Both RS-232 channels use **CN3.1 as their ground reference**.

### CN4 — discrete outputs

| Pin | Signal |
| --- | --- |
| 1 | OUT1 / SIG_OUT_1 |
| 2 | OUT2 / SIG_OUT_2 |
| 3 | OUT3 / SIG_OUT_3 |
| 4 | OUT4 / SIG_OUT_4 |
| 5 | OUT5 / SIG_OUT_5 |

### U6 — SWD

| Pin | Signal |
| --- | --- |
| 1 | 3V3 — target voltage reference for the debugger |
| 2 | SWCLK |
| 3 | SWDIO |
| 4 | NRST |
| 5 | GND |

## DIP switches

Each package contains four independent switches. The table uses the manufacturer's section numbering: **1 = contacts 1–8, 2 = 2–7, 3 = 3–6, 4 = 4–5**. **ON** closes the corresponding contacts. Use the ON marking on the fitted switch to identify its physical direction.

| Switch | Section 1 | Section 2 | Section 3 | Section 4 |
| --- | --- | --- | --- | --- |
| U2 | OUT0 pull-up to VPU | OUT1 pull-up to VPU | OUT2 pull-up to VPU | OUT3 pull-up to VPU |
| U7 | OUT4 pull-up to VPU | OUT5 pull-up to VPU | CAN2 termination, 120 Ω | Unused |
| U10 | IN3 pull-up to VPU | IN2 pull-up to VPU | IN1 pull-up to VPU | IN0 pull-up to VPU |
| U13 | Unused | RS-485 termination, 120 Ω | Bias B through 330 Ω to GND | Bias A through 330 Ω to 3V3 |

All selectable discrete I/O pull-ups are **10 kΩ**. Note the **IN3, IN2, IN1, IN0** section order on U10.

Enable termination according to the node's physical position on its bus. CAN2 and RS-485 normally require termination at both physical cable ends, with no additional termination at intermediate nodes. **CAN1 has no onboard switchable termination resistor**; provide its termination as required by the DroneCAN network.

The RS-485 bias network uses **U13.3 and U13.4 together**. Enable both where this node is responsible for establishing the bus idle state, taking existing bias networks into account. A/B naming varies between equipment manufacturers, so compare the actual electrical definitions in the connected device's documentation.

## Using discrete I/O

**IN0–IN3** provide digital states to the MCU through the conditioning circuits described above. Pulse counting or frequency measurement depends on the firmware and the timing limits of the complete input path.

**OUT0–OUT5** pull their signal lines to `GND` when switched on and release them when off. A high level requires an external pull-up or an enabled onboard 10 kΩ pull-up to VPU. These are signal-control outputs; power loads require an appropriate external driver.

## Planned device integrations

### MGL RDAC VD

The goal is to receive engine-monitoring data and publish the available measurements over DroneCAN. The driver will define supported values, units, publication rates, message types, and invalid-data handling.

The [MGL installation manual](https://www.mglavionics.co.za/Docs/RDAC%20VD%20installation.pdf) describes an optically isolated serial data output with inverted polarity relative to RS-232 and specific power/pull-up wiring. Its connection requires appropriate electrical adaptation. The adapter wiring and protocol decoder remain part of the planned integration.

### KRT2 radio

The goal is to exchange radio status and supported control commands over **RS-232**, including frequency-related functions and available settings. The [TQ operation and installation manual](https://www.tq-group.com/filedownloads/files/products/general_aviation/manuals/KRT2/en/TQ-KRT2-Manual-Englisch-2018.pdf) describes the radio's remote-control capability. Supported commands will depend on the radio model, protocol, and bridge driver. Audio remains on the radio's separate audio wiring.

### Other equipment

Additional drivers are planned for external CAN/CAN FD devices, serial equipment, contact and pulse sensors, and devices controlled through discrete outputs. Each integration should document its electrical connection, protocol, DroneCAN mapping, and behavior when data becomes unavailable.

## Firmware development

The [shared DroneCAN component](../components/dronecan/README.md) provides the starting point for the bridge application. See the [repository README](../README.md) for the current software structure and existing node applications.

Development for this board includes:

- Board configuration and drivers for both CAN ports, both RS-232 channels, RS-485, and discrete I/O.
- Device-specific protocol parsers and DroneCAN message mappings.
- Configuration of bit rates, serial settings, node identity, and device parameters.
- Timeouts, diagnostics, and defined output behavior during startup and communication loss.
- Tests with real devices, including reconnects, invalid messages, and simultaneous interface traffic.

Firmware images built for other boards in this repository are not a finished bridge application.

## Assembly and initial bring-up

The assembly workflow uses a **four-layer PCB with top-side-only JLCPCB Economic PCBA**. Bottom-side connectors and switches are fitted manually: `CN1`, `CN2`, `CN3`, `CN4`, `U2`, `U7`, `U10`, `U13`, and the `U6` programming connector.

Suggested bring-up sequence after assembly and preparation of suitable firmware:

1. Inspect assembly, power polarity, and every DIP switch setting.
2. Apply current-limited regulated 5 V through U5 and check the power rails.
3. Program firmware intended for this board through SWD.
4. Configure DroneCAN parameters and bus termination, then confirm node communication.
5. Connect and test each external interface individually using its documented pinout and electrical requirements.
6. Verify data exchange, commands, and behavior during disconnection and communication loss.

## References

- [EasyEDA schematic and PCB project](stm_dronecan-bridge.eprj2)
- [DroneCAN documentation](https://dronecan.github.io/)
- [MGL RDAC VD installation manual](https://www.mglavionics.co.za/Docs/RDAC%20VD%20installation.pdf)
- [TQ KRT2 operation and installation manual](https://www.tq-group.com/filedownloads/files/products/general_aviation/manuals/KRT2/en/TQ-KRT2-Manual-Englisch-2018.pdf)
- [MaxLinear SP3232E — integrated ESD protection and RS-232 interface](https://www.maxlinear.com/product/interface/serial-transceivers/rs-232/sp3232e)
- [TDK ACT1210D — common-mode chokes for CAN FD](https://product.tdk.com/en/techlibrary/productoverview/automotive-cmf_can-fd.html)
