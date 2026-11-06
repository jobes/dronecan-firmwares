# DroneCAN Analog Engine Monitoring Interface

**Hardware description, protective features, and schematic review**  
**Document status:** Engineering draft / schematic-based review  
**Revision:** 0.1
**Review date:** 2026-10-15  
**Source project:** `dronecan-analog-engine-functional(1).eprj2` (EasyEDA Pro)

> **Scope and assurance.** This document describes the intended function and the circuitry visible in the supplied schematic project, cross-checked against relevant manufacturer data sheets. The 0–5 V and proposed continuous +16 V DC external-interface conditions, and the TPS26600 fault/shutdown logic, are evaluated below. A design requirement is not automatically a verified device rating: exceptions and conditions are explicitly identified in §8.5. The analysis is electrical/design verification, **not a claim of physical prototype testing**, flightworthiness, EMC compliance, or verified firmware behavior.

## 1. Purpose and application

The DroneCAN Analog Engine Monitoring Interface is an aircraft-engine **sensor acquisition and CAN-network interface module**. It collects analog and pulse-based signals from engine instrumentation, converts them into digital data, and is intended to make the measurements available to other onboard systems over a CAN bus, using DroneCAN at the firmware/application layer.

It is intended for **monitoring**, rather than direct closed-loop engine control. Typical applications may include engine instrumentation, pressure or temperature sensors with suitable electrical interfaces, resistive senders, flow/frequency sensors, and an engine-speed pickup. The actual sensor compatibility and displayed engineering units depend on signal ranges, calibration, and the installed firmware.

The module provides:

| Interface                        |         Quantity | Intended function                                                                                                                                                                                                         |
| -------------------------------- | ---------------: | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Analog sensor channels           |            **8** | Measurement of nominal **0–5 V** signals or passive resistive senders; resistor measurement supports **LOW / HIGH excitation modes**, selected globally, and **pulsed, individually enabled** excitation on each channel. |
| General pulse/frequency channels |            **3** | Acquisition of external pulse signals and conversion to 3.3 V logic-level pulses for the microcontroller.                                                                                                                 |
| Engine RPM channel               |            **1** | Differential magnetic/variable-reluctance pickup conditioning and pulse generation for engine-speed measurement.                                                                                                          |
| CAN interface                    |            **1** | Galvanically isolated CAN physical-layer communication; DroneCAN operation requires suitable firmware.                                                                                                                    |
| Main supply                      | **12 V nominal** | Local power conversion for the electronics and sensor supply outputs.                                                                                                                                                     |
| CAN-side power                   |  **5 V nominal** | Powers the isolated CAN-bus side and acts as the hardware permission signal for startup.                                                                                                                                  |

**Protected aircraft-supply operating window (TPS26600 eFuse, typical):** With the separate CAN-side 5 V permission present, the 12 V-fed module is enabled once the aircraft supply rises above **9.06 V**. It shuts down when the supply falls below **8.37 V** or rises above **16.52 V**. Following an overvoltage shutdown, the supply must fall below **15.27 V** before the output can be re-enabled. These are state-dependent, nominal thresholds, **not guaranteed absolute operating limits**; details and calculated tolerance estimates appear in §7.3. The CAN-side 5 V supply is a separate input and is _not_ included in this 12 V operating window.

## 2. Functional architecture

```text
                    Aircraft 12 V supply
                             |
                Fuse holder / input TVS
                             |
             TPS26600 eFuse / controlled switch
                             |
                 12 V EMI input filtering
                             |
                     12 V -> 5 V buck
                             |
                       5 V -> 3.3 V
                             |
       +---------------------+----------------------+
       |                     |                      |
  STM32G0 MCU          ADS8688A 8-ch ADC     Sensor interfaces
       |                     |             (excitation, pulse, RPM)
       +-------- SPI --------+                      |
       |                                            |
       +-------------- sensor timing/counting ------+
       |
       +-- 3.3 V logic -- ISO1042 isolated CAN transceiver
                                 |
                  CAN_H / CAN_L + CAN-side ground
                                 |
                    Aircraft CAN / DroneCAN bus

  CAN-side 5 V ---- optocoupler ---- eFuse enable permission
          |                                  |
          +-- CAN-side transceiver power    +-- local 12 V system starts
```

The power domains are deliberately separated: the local measurement electronics use the 12 V-derived **GND**, while the isolated CAN-side transceiver uses **canGND** and externally supplied **can5V**. The optocoupler transfers the CAN-power-present condition without requiring a direct DC connection between these grounds.

## 3. Analog sensor measurements (8 channels)

The main analog subsystem uses **ADS8688A** (`U11`), an eight-channel, 16-bit SAR ADC with per-channel programmable input ranges and an SPI-compatible connection to the microcontroller. Although the selected ADC can support additional voltage ranges, the **system's stated intended external sensor range is 0–5 V**.

The eight sensor inputs are labeled `SENS0` through `SENS7` in the schematic. Each input passes through a protection/conditioning circuit before reaching an ADC channel. The repeated circuit includes:

- A controllable **5 V-derived resistive-sensor excitation** path, driven by a dedicated `RES_EXC_ENx` signal from the microcontroller. Two back-to-back P-channel MOSFETs (`FDN5618P`, Q1/Q2 in the current `adcProtection+exc_1` subcircuit) switch the excitation and oppose reverse feed through their body diodes.
- MOSFET switching and a pull-down/default-off control arrangement so excitation is not dependent on an otherwise floating MCU output.
- A **470 Ω** resistor (`R13`) in each channel's excitation path for resistance-to-voltage conversion and current limitation. The shared excitation source is also controlled by a global **`LOW_RES_EN`** circuit on the main `analog` sheet, with back-to-back `AO3401A` MOSFETs, a **2.2 kΩ** resistor (`R11`), and a diode feed (`D8`, `1N4148W`). The `EXC_5V` supply is monitored by a **2.2 kΩ / 2.2 kΩ** divider (`R16`/`R17`) on the ADC auxiliary input for possible excitation-voltage compensation.
- A **series input resistor** (**1 kΩ**, `R12`), local filter capacitor (**100 nF**, `C13`), input TVS (`D5`), and ADC-side Zener (`D6`) for signal conditioning and noise reduction.
- A **TVS diode (SMAJ16A, `D5`)** on the external sensor net and an ADC-side **7.5 V Zener (BZT52C7V5, `D6`)** to divert/limit abnormal input transients to local ground. The TVS is not a precision 5 V limiter; the Zener knee/voltage is current-dependent.

### 3.1 Voltage-input mode

For an externally powered 0–5 V sensor, the related excitation output should be **disabled**. The sensor voltage is then acquired through the conditioning circuit, with ADC range selection and scaling established in firmware. External reference/ground arrangements must be compatible with the analog input's ground-referenced circuit.

### 3.2 Resistance-input mode: two intended ranges and pulsed excitation

**The design has two intended resistance-measurement ranges.** The note on the main `analog` schematic specifies these _sensor-resistance selection bands_:

| Range / mode           | Suitable sensor resistance        | Source of limit                                                                                      |
| ---------------------- | --------------------------------- | ---------------------------------------------------------------------------------------------------- |
| **LOW**                | **Below 2 kΩ** (nominally 0–2 kΩ) | Explicit `analog`-sheet annotation: `use low <2K`.                                                   |
| **Either LOW or HIGH** | **2–3 kΩ**                        | Explicit annotation: `2K-3K both can be used`. This is an overlap, not a gap.                        |
| **HIGH**               | **Above 3 kΩ**                    | Explicit annotation: `use high >3K`. **No finite maximum resistance is specified by the schematic.** |

The thresholds are **design-intent / recommended mode-selection bands**, not measured accuracy guarantees or tested end-of-range specifications. In particular, the schematic does **not** justify asserting that HIGH mode supports an arbitrary resistance (for example, up to 100 kΩ) at a specified accuracy: input loading, sensitivity near the excitation voltage, noise and calibration determine the practical high-end limit. The firmware may choose an initial range and remeasure in the other range when the result is near the 2–3 kΩ overlap. A stuck-short 0 Ω sender can be recognized but should not be advertised as a guaranteed _accurate measurement down to 0 Ω_ without offset/wiring characterization.

**Range selection is shared.** The main `analog` sheet has one `LOW_RES_EN` signal operating a common `EXC_5V` excitation-source circuit. Each of the eight measurement channels has its own `RES_EXC_EN0`–`RES_EXC_EN7` control switching the corresponding sender through `R13 = 470 Ω`. The two ranges are therefore **not independently selectable at the same instant for different channels**; firmware should sequence measurements so the shared range is selected before a channel's pulse begins. The final logic polarity and any diode/drop correction must be verified in the actual firmware and calibrated against real readings.

For a **passive, ground-referenced resistive sender**, the simplified ideal steady-state transfer is

```text
V_SENS ≈ V_EXC × R_SENSOR / (470 Ω + R_SENSOR)
R_SENSOR ≈ 470 Ω × V_SENS / (V_EXC − V_SENS)
```

The calculation must use the **actual applied excitation**, not a blindly assumed exactly 5.000 V. The shared `EXC_5V` net is sensed through `R16`/`R17` (both 2.2 kΩ) into the ADC auxiliary input; firmware may use this to compensate for source voltage and mode-related voltage drops. Actual calibration must also account for diode/MOSFET drops, filter settling, 1 MΩ ADC input loading, series resistance, sensor grounding, harness resistance and component tolerance. The formula becomes poorly conditioned as `V_SENS` approaches `V_EXC`; therefore the HIGH-mode upper limit is a **measurement-accuracy specification to be established**, not a number that can be inferred from the handwritten 3 kΩ threshold alone. See the [ADS8688A manufacturer data sheet](https://www.ti.com/lit/ds/symlink/ads8688a.pdf) for the approximately 1 MΩ per-channel input impedance.

#### 3.2.1 Pulsed resistance measurement — required firmware operating policy

**Resistive excitation is intended to be switched on only for a brief measurement pulse, never left continuously energized in normal operation.** This is distinct from the three external digital pulse/frequency channels described in §4. Use the following sequence for each channel:

1. Keep all `RES_EXC_ENx` outputs disabled between measurements and whenever the microcontroller is starting up, resetting, or shutting down.
2. Select the intended LOW or HIGH shared excitation mode with `LOW_RES_EN`, avoiding an in-progress measurement on another channel.
3. Enable only the selected channel's `RES_EXC_ENx`; allow the excitation voltage, sender and `R12`/`C13` ADC filter to settle.
4. Read the ADC channel and the excitation-voltage monitor (where applicable). Prefer multiple samples near the end of the pulse and discard readings taken before settling.
5. Disable the excitation immediately afterward, then compute the corrected resistance from that pulse's samples.
6. Limit the excitation duty cycle and stagger measurements across the eight channels. For an actively driven external **0–5 V voltage-output sensor**, leave its resistive excitation disabled at all times.

**Target resistance-acquisition timing (firmware requirement; hardware feasibility evaluated analytically, not verified in firmware):**

| Parameter                          | Revised target                                                       | Reason / implementation                                                                                                                                                                        |
| ---------------------------------- | -------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Per-channel repetition rate        | **2 measurements/s** (**500 ms** period)                             | Each of the eight channels receives its own independent update twice per second.                                                                                                               |
| Excitation ON duration (`t_pulse`) | **5.0 ms maximum intended pulse**                                    | Each sender is connected to excitation only while its resistance is being measured.                                                                                                            |
| Settling / discarded interval      | **Approximately 4.5 ms after enabling the channel**                  | Allows the `R12 = 1 kΩ`, `C13 = 100 nF` filter to settle close to the 16-bit scale before recording a measurement.                                                                             |
| ADC sampling window                | **Approximately 4.5–4.9 ms** after the rising edge                   | Acquire the analog input and the excitation monitor during the same pulse; average 2–4 late samples if firmware/SPI overhead permits.                                                          |
| End of pulse                       | **At or before 5.0 ms**                                              | Deassert `RES_EXC_ENx` after the final ADC sample; do not leave excitation enabled until the next 500 ms tick.                                                                                 |
| Nominal per-channel duty cycle     | **5 ms / 500 ms = 1.0%**                                             | 10 ms total excitation time per channel per second.                                                                                                                                            |
| Eight-channel sequencing           | **Eight non-overlapping 5 ms pulses per 500 ms cycle (40 ms total)** | About **8%** total acquisition-window occupancy across the eight channels, with each channel at 1% duty cycle; the shared LOW/HIGH selection must not switch while a channel is being sampled. |

**Analytical feasibility of 5 ms pulses.** The 100 nF filter is behind a 1 kΩ series resistor. A deliberately conservative first-order bound on its time constant is `τ ≤ (1 kΩ + 470 Ω + 2.2 kΩ) × 100 nF ≈ 0.367 ms`, treating the HIGH-mode resistor as if it were entirely in series and neglecting additional shunt loading that normally makes this faster. Settling through 11.1 time constants (an ideal ~16-bit step-settling target) takes **≤4.1 ms** in that simplified RC model, leaving roughly **0.9 ms** for conversions before 5 ms expires. The ADS8688A advertises an **aggregate 500 kSPS maximum** (a 2 µs ideal conversion cadence); the ADC conversion itself is therefore not the primary limit. Startup/reference settling must already have completed **before** starting the first excitation pulse. Software transaction overhead, mode-switch delays, sensor inductance/capacitance, input filtering, wiring and noise were not modeled; reject samples that are still moving at the end of the pulse rather than assuming every installation reaches 16-bit accuracy by 5 ms.

**Important qualification:** The 5 ms / 2 Hz schedule is the **requested firmware target**, not a claim that a supplied firmware implementation has been checked. If firmware performs a _second measurement in the other resistance mode_ to resolve an overlap, that is a second distinct excitation pulse. It increases the excitation duty factor for that channel unless the two pulses share a fixed total ON-time budget. Keep only one `RES_EXC_ENx` active at a time. The common `EXC_5V` circuitry may remain powered; it is the **per-sensor excitation path** that must be pulsed.

> **Safety and state rule:** Resistive excitation shall default **OFF**, be enabled only while a resistance measurement is being performed, and be switched **OFF on channel errors, CAN-power loss, restart or any detected out-of-range sensor voltage**. Firmware-only turn-off cannot guarantee unconditional +16 V fault survival if excitation happens to be ON at the instant of a wiring fault; §3.3 and §8.5 discuss that independent hardware-protection issue.

### 3.2.2 Resistance-measurement accuracy — corrected analysis (revision 0.7)

**Important correction to revision 0.6.** The previous table combined every data-sheet _maximum_ ADC error with independent resistor-tolerance and temperature-drift extremes, and then presented the resulting very large envelopes as the main accuracy table. That was an **extreme-corner, uncalibrated failure-to-meet-accuracy calculation**, **not an estimate of a typical board's accuracy**. It was excessively pessimistic in **two concrete respects**: (1) the ADC's shared-reference drift was effectively allowed to contribute separately to both readings, even though a correctly implemented ratiometric measurement largely cancels their common reference factor; and (2) **ADC gain error specified as a percentage of full-scale range was modeled as a fixed full-scale voltage error at every input voltage**, instead of scaling with the actual measured voltage. The second mistake especially overstated HIGH-mode errors. The absolute accuracy of a built unit still cannot be established from the schematic alone.

#### Correct transfer function and why the common errors cancel

For one ground-referenced resistive sender, firmware must measure **the sensor voltage and the shared excitation voltage during the same 5 ms pulse**. Nominally, ignoring the ADC's very small loading for clarity:

```text
V_EXC = 2 × V_AUX               (R16 = R17 = 2.2 kΩ)
q     = V_SENSOR / V_EXC
R_S   = 470 Ω × q / (1 − q)
      = 470 Ω × V_SENSOR / (V_EXC − V_SENSOR)
```

Because both channels use **the same ADS8688A internal 4.096 V reference**, the common reference scale factor largely cancels in `q` (the 0–5.12 V main input and 0–4.096 V AUX input must still be scaled correctly). With simultaneous/close-in-time sampling, source-voltage fluctuations and the forward drop of upstream diode `D8` also largely cancel, since the excitation voltage is monitored _after_ the common range switch. **`R11 = 2.2 kΩ` in HIGH mode affects excitation amplitude but is not itself a series-resistor tolerance error in the ratiometric resistance formula.** `R13 = 470 Ω` and the ratio of `R16/R17` remain important. Finite ADC input impedance and the 1 kΩ filter resistor can be modeled and corrected.

The two ADC paths are **not identical**: the main channel has a programmable front end while AUX is a direct ADC channel. Their _relative_ gain, offset, INL and drift do **not** automatically cancel; this is the primary source of potentially large _uncalibrated_ errors at higher sender resistance. See [TI ADS8688A, electrical characteristics, pages 7 and 9](https://www.ti.com/lit/ds/symlink/ads8688a.pdf).

#### Verified sources of error

| Source                                                                     | Actual information / consequence                                                                                                                                                                                                                                                             |
| -------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| R13, R16, R17                                                              | **0.1% initial tolerance**, confirmed by the designer. The AUX divider _ratio_ error can be roughly **0.1%** in a worst-case opposite-tolerance combination; this ratio error is amplified in the recovered sensor resistance.                                                               |
| Resistor temperature coefficients                                          | **Still unspecified.** A ±100 ppm/°C TCR with _all resistors independently drifting in opposite directions_ is a harsh hypothetical worst case. Tracking of equal-value R16/R17 resistors could markedly reduce error, but **0.1% initial tolerance alone does not guarantee TCR tracking**. |
| Main ADC gain                                                              | **±0.02% FSR typical; ±0.05% FSR maximum** at 25 °C. This is a _slope/gain_ error: at a voltage below full scale its contribution scales with the measured voltage, **not** as an additive fixed 0.05% of full-scale volts.                                                                  |
| Main ADC offset                                                            | **±0.5 mV typical; ±2 mV maximum** for unipolar ranges at 25 °C.                                                                                                                                                                                                                             |
| AUX gain                                                                   | **±0.02% FSR typical; ±0.2% FSR maximum** at 25 °C. The previous model both used the maximum (10× the typical gain specification) **and incorrectly applied it as a fixed full-scale voltage error** at ~1 V AUX readings.                                                                   |
| AUX offset                                                                 | **±5 mV maximum** at 25 °C. **No typical value is published in that table**; assigning ±0.5 mV as a manufacturer-verified typical offset would be incorrect.                                                                                                                                 |
| Shared 4.096 V reference                                                   | Its _common_ scale and drift largely cancel in the resistance ratio when the same ADC reference is used. Treating its drift as independent in the main and AUX measurements overstates the result.                                                                                           |
| ADC integral nonlinearity, quantization, leakage                           | Remain after basic offset/gain correction; ADC INL limits are ±2 LSB (main) and ±4 LSB (AUX), and AUX input leakage is specified up to 100 nA. Averaging reduces noise, not systematic INL/leakage.                                                                                          |
| Sensor lead resistance, ground offset, MOSFET on-resistance, clamp leakage | Not sufficiently specified to assign a complete guaranteed system error; lead resistance especially matters for low-ohm senders.                                                                                                                                                             |

**Why HIGH is numerically more sensitive.** Nominal illustration using a **4.35 V upstream excitation**, R13 = 470 Ω, R11 = 2.2 kΩ, R16 = R17 = 2.2 kΩ, and a 1 MΩ ADC input:

| Example     | Actual `V_EXC` at monitored node | `V_SENSOR` | Difference used to infer current |
| ----------- | -------------------------------: | ---------: | -------------------------------: |
| 1 kΩ, LOW   |                          ~4.35 V |    ~2.96 V |                          ~1.39 V |
| 3 kΩ, HIGH  |                          ~2.04 V |    ~1.76 V |                          ~0.28 V |
| 10 kΩ, HIGH |                          ~2.54 V |    ~2.43 V |                          ~0.12 V |

A 5 mV AUX offset corresponds to approximately **10 mV on inferred excitation** because of the 1:2 divider. At 3 kΩ in HIGH mode, this is several percent of the ~0.28 V measured drop. The HIGH mode **reduces excitation and sensor current**; it is _not inherently a precision amplifier or a higher-resolution ADC range_. The source-voltage value above is illustrative, but the sensitivity to the shrinking ratio `1 − q` is real.

#### Table A — Resistor and loading sensitivity, **ideal ADC / no calibration**

The following table **does not include gain/offset error of either ADC path**. It combines 0.1% initial tolerances independently for R13, R12, R16 and R17, a **hypothetical** independent ±100 ppm/°C TCR relative to 25 °C, and 0.85–1.15 MΩ ADC input-impedance uncertainty. All other nominal circuit quantities are known in this _model_. The figures are worst-sign deviations, **not real-world typical accuracy**:

| Sensor / mode |         −20 °C |       +25 °C |         +80 °C |
| ------------- | -------------: | -----------: | -------------: |
| 100 Ω / LOW   |   −1.23…+1.25% | −0.24…+0.24% |   −1.45…+1.47% |
| 470 Ω / LOW   |   −1.67…+1.71% | −0.34…+0.33% |   −1.96…+2.02% |
| 1 kΩ / LOW    |   −2.30…+2.38% | −0.48…+0.47% |   −2.69…+2.81% |
| 2 kΩ / LOW    |   −3.46…+3.67% | −0.75…+0.73% |   −4.04…+4.34% |
| 3 kΩ / HIGH   |   −4.59…+4.99% | −1.01…+0.98% |   −5.35…+5.92% |
| 5 kΩ / HIGH   |   −6.77…+7.73% | −1.54…+1.50% |   −7.86…+9.22% |
| 10 kΩ / HIGH  | −11.82…+15.26% | −2.82…+2.83% | −13.60…+18.44% |

The temperature extremes above deliberately assume **uncorrelated, opposite TCR signs even for identical 2.2 kΩ resistors**. Their actual relative tracking may be much better. The 100 ppm/°C value is **not** a confirmed installed-part property. This table is useful for exposing dependency on relative temperature coefficients, not for predicting an average assembled board.

#### Table B — Illustrative **calibrated** electronics with divider-TCR tracking

This alternative model gives a much more meaningful view of what a **properly calibrated** device can achieve. It assumes: a sufficiently accurate _per-channel, per-mode_ 25 °C calibration removes initial R13/divider tolerances and both ADC paths' initial gain/offset; R16 and R17 have **equal temperature drift**, so their ratio remains constant; R13 and R12 may drift independently at **±100 ppm/°C**; main gain and offset drift are bounded by **4 ppm/°C** and **3 ppm FSR/°C**; and ADC input-impedance drift is ±25 ppm/°C. **Because TI does not guarantee AUX gain/offset temperature drift in the relevant specification table, the model additionally _assumes_ AUX gain and offset drifts no worse than 4 ppm/°C and 3 ppm FSR/°C, respectively**. Independent maximum INL/quantization corners remain. These assumed AUX drifts and resistor tracking are **hypotheses, not verified component ratings**:

| Sensor / mode |       −20 °C |       +25 °C |       +80 °C |
| ------------- | -----------: | -----------: | -----------: |
| 100 Ω / LOW   | −0.68…+0.68% | −0.05…+0.05% | −0.82…+0.83% |
| 470 Ω / LOW   | −0.68…+0.69% | −0.04…+0.04% | −0.82…+0.83% |
| 1 kΩ / LOW    | −0.77…+0.78% | −0.06…+0.06% | −0.93…+0.95% |
| 2 kΩ / LOW    | −0.97…+0.99% | −0.10…+0.10% | −1.16…+1.19% |
| 3 kΩ / HIGH   | −1.67…+1.73% | −0.29…+0.29% | −1.98…+2.05% |
| 5 kΩ / HIGH   | −2.18…+2.27% | −0.39…+0.40% | −2.57…+2.70% |
| 10 kΩ / HIGH  | −3.43…+3.68% | −0.67…+0.68% | −4.03…+4.37% |

These figures are **conditional, not a measured or guaranteed calibrated-accuracy specification**. If the real resistor TCR is 25 ppm/°C, temperature-dependent error can be appreciably smaller; if the AUX drift is worse than assumed or R16/R17 track poorly, it can be larger. A 25 °C calibration cannot alone establish a bounded −20/+80 °C absolute-accuracy claim. Temperature calibration can remove much of the remaining repeatable systematic drift.

#### Table C — Datasheet-limit example **without calibration**, at +25 °C

To retain a separate safety-oriented/production worst-corner perspective, the ADC's **published maximum**, _uncalibrated_ initial main and AUX gain/offset/INL specifications are combined with independent ±0.1% resistors and nominal reference scaling. The shared reference is _not_ double-counted as independent channels in this revised model:

| Sensor / mode | Extreme uncalibrated corner at +25 °C |
| ------------- | ------------------------------------: |
| 470 Ω / LOW   |                          −1.51…+1.53% |
| 1 kΩ / LOW    |                          −2.21…+2.28% |
| 3 kΩ / HIGH   |                          −7.06…+8.13% |
| 5 kΩ / HIGH   |                         −9.95…+12.27% |
| 10 kΩ / HIGH  |                        −16.46…+24.19% |

**This is not the expected error of a typical device.** In the 3 kΩ HIGH example, AUX is only ~1.02 V; the **±0.2% maximum gain error contributes approximately ±2.0 mV there** (roughly ±4.1 mV at the excitation node), **not** a constant ±8.192 mV at AUX as incorrectly assumed in the old model. AUX maximum **offset** is a separate ±5 mV, equivalent to ±10 mV referred to excitation. Coincident maximum errors still matter for a guaranteed **uncalibrated** specification, but cannot be called expected performance.

#### Engineering conclusion and firmware requirements

1. The prior blanket impression of _multi-percent to tens-of-percent expected resistance errors_ was **misleading**. The design can be substantially more accurate with **ratiometric calculations and calibration**, particularly over the intended LOW range. No numeric overall accuracy is guaranteed by the PCB schematic alone.
2. Prefer the same-pulse equation and calibrate **main ADC and AUX transfer gain/offset**, the **R16/R17 ratio**, and the channel's **effective 470 Ω current-setting resistance** (including MOSFET on-resistance). At minimum use two known resistance values in each mode; consider an additional third point to characterize residual nonlinearity.
3. At −20 / +80 °C, measure the actual **resistor TCR / relative tracking** and ADC **AUX-path drift**. **Initial tolerance of 0.1% cannot substitute for these data.** Unless these are characterized, the calibrated temperature table above is only a sensitivity study.
4. The main/AUX mismatch is magnified when `V_EXC − V_SENSOR` is small. Prefer the lowest excitation mode consistent with the sensor's allowed pulse current/voltage and thermal behavior, even when a HIGH-range reading is possible; the schematic's LOW/HIGH selection note is a functional recommendation, **not evidence that HIGH has better absolute precision**. A firmware change to use LOW outside the annotated range should be treated as a design decision requiring sensor-current validation.
5. The measurement must settle before ADC acquisition; acquire main and AUX readings close together **within each 5 ms pulse**, discard transitional readings, and average valid samples where appropriate. Averaging improves repeatability but not ADC gain/offset or temperature drift.
6. Before publishing a device-level ±% accuracy specification, check at least **100 Ω, 470 Ω, 1 kΩ, 2 kΩ LOW** and **3 kΩ, 5 kΩ, 10 kΩ HIGH** using traceable resistors at **−20, +25, +80 °C** (or a defined smaller rated range) and the final firmware calibration algorithm.

Manufacturer basis: [Texas Instruments ADS8688A data sheet, electrical characteristics, pp. 7–9](https://www.ti.com/lit/ds/symlink/ads8688a.pdf). The tables use a static circuit model of `R13=470 Ω`, `R12=1 kΩ`, `R11=2.2 kΩ` (when HIGH), `R16=R17=2.2 kΩ`, and ~1 MΩ ADC input impedance. No physical measurement was performed.

### 3.3 Unpowered analog inputs and the proposed continuous +16 V DC fault requirement

**Normal continuous 0–5 V while unpowered: supported by schematic and ADC data.** The protection is passive, and the ADS8688A analog input is designed for significant input voltage even when its supply is off. Its specified input overvoltage limit is **±11 V** with floating AVDD (impedance >30 kΩ), or **±20 V** when AVDD is powered or presents less than 30 kΩ; these limits refer to voltage **at the ADC pin**, not directly to the external `SENSOR` connector. See the [TI ADS8688A data sheet](https://www.ti.com/lit/ds/symlink/ads8688a.pdf).

**Externally applied +16 V DC at `SENSOR`, with module power removed: the circuit is plausibly capable of surviving the condition, but it is not yet a verified unconditional rating.** The current `adcProtection+exc_1` implementation has `SENSOR` -> series **`R12 = 1 kΩ`** -> `TO_ADC`; an **`SMAJ16A` (`D5`)** shunts `SENSOR` to GND, and a **`BZT52C7V5` (`D6`, nominal 7.5 V)** shunts `TO_ADC` to GND. `D5` has 16 V reverse-working standoff, so it is _not_ expected to clamp strongly at an exactly 16 V DC input. Instead, `R12` and `D6` provide the necessary steady-state protection, without needing a powered supply.

A first-order calculation for a grounded, low-impedance +16 V fault source is:

- With `V_Z ≈ 7.5 V`, `I_R12 ≈ (16 − 7.5) / 1000 = **8.5 mA**`.
- Series-resistor dissipation: `P_R12 ≈ (8.5 mA)^2 × 1 kΩ = **72 mW**`.
- Zener dissipation: `P_D6 ≈ 7.5 V × 8.5 mA = **64 mW**`.
- The ADC pin is expected to remain near the Zener voltage, below its **±11 V unpowered-input limit**, _provided the installed diode clamps as intended across temperature, tolerance, and fault duration_. `D6` is a nominal 500 mW Zener family part; its rating must be **thermally derated** for actual assembly temperature and copper area. The unknown installed `R12` power rating/footprint matters: 72 mW is **too much to accept automatically for a 0.063 W resistor** and requires margin even against a 0.1 W rating.

The two back-to-back **FDN5618P** MOSFETs (`Q1`/`Q2`) on the optional 5 V resistance-sender excitation branch default off when unpowered and oppose a simple body-diode backfeed into the 5 V rail. Their **60 V drain-source rating** is above +16 V in this configuration. Leakage remains possible. See the [onsemi FDN5618P data sheet](https://www.onsemi.com/pdf/datasheet/fdn5618p-d.pdf).

**Crucial powered-state distinction:** If firmware enables the resistance-sensor excitation switch while an external +16 V source drives `SENSOR`, `R13 = 470 Ω` can provide a reverse-current route toward the local 5 V rail through the enabled MOSFETs. A rough upper-order estimate is `(16 − 5) / 470 ≈ **23 mA per channel**` before losses. This requires a firmware interlock and/or hardware protection if +16 V must be tolerated **regardless of channel mode**. A normal 0–5 V voltage-output sender should always have its excitation disabled.

This calculation establishes a plausible design path, **not** a blanket assertion of continuous +16 V immunity on all external pins. The distinction and other interfaces are itemized in §8.5. Sustained negative voltage, return-ground faults, high-energy transients and unspecified temperatures are separate cases.

## 4. Pulse and frequency acquisition (3 channels)

Three general pulse inputs are routed through a reusable pulse-conditioning circuit and exposed as `3v3_OUT_IMP_0`, `3v3_OUT_IMP_1`, and `3v3_OUT_IMP_2` to the microcontroller.

The circuit uses a **series input resistor (~22 kΩ)**, **ground-referenced transient clamp (SMBJ18A)**, **NPN transistor stage (MMBT3904)**, and **3.3 V output pull-up (~4.7 kΩ)**. Its purpose is to translate a higher-voltage pulse into a microcontroller-compatible logic transition while limiting input current and providing a passive path for incoming transients.

The schematic annotates an **approximate 2.5–16 V pulse-input design range** with theoretical logic threshold calculations. These thresholds depend on device tolerances, temperature, pulse width, and source impedance; they should not be treated as guaranteed limits without verification. The transistor stage **inverts** the input polarity. Pulse counting, pulse-per-unit configuration, measurement windows, debounce/glitch rejection, and the conversion into engineering units are firmware responsibilities.

## 5. Engine-speed (RPM) acquisition (1 channel)

The dedicated RPM input accepts **`RPM+` and `RPM−`** from a differential engine-speed pickup. It is conditioned by a **MAX9924UAUB+** variable-reluctance/magnetic pickup interface, which is designed for robust pulse generation from low-amplitude and noise-affected magnetic sensor signals.

The schematic shows series input resistors (two **4.7 kΩ** resistors in each input leg), an input filter capacitor, a protected/decoupled 5 V supply, and a logic output (`ENG_RPM_3V3_OUT`) with a pull-up to **3.3 V**. The MAX9924 provides differential input conditioning and comparator/threshold functionality; the microcontroller is expected to convert the resulting pulse rate into engine RPM.

The computation requires a configured **number of pulses per engine revolution**. Maximum measurable speed, pickup amplitude, required polarity, and worst-case transients must be validated for the actual engine and sensor installation.

## 6. CAN / DroneCAN interface

The CAN interface uses an **ISO1042QDWVRQ1** (`U3`) galvanically isolated CAN transceiver. Its microcontroller-facing logic side runs from **3.3 V** and local **GND**; its bus-facing side runs from **can5V** and **canGND**.

Protection and filtering shown on the CAN connection include:

- **`F1`, JK-SMD0805-020-30V:** a resettable overcurrent-protection device in the incoming CAN-side 5 V supply path.
- **`D1`, SMAJ5.0A:** a CAN-side supply transient suppressor.
- **`D2`, PESD2CANFD24V-TR:** dedicated differential CAN-line transient/ESD protection.
- **`L1`, ACT1210-510-2P-TL00:** CAN common-mode choke for conducted-noise/EMI attenuation.
- Local supply decoupling capacitors and a **0 Ω link (`R5`)** in the CAN-line path.

The selected CAN transceiver provides internal features including bus-fault robustness, undervoltage behavior, dominant-timeout protection, and **high-impedance bus pins when the transceiver is unpowered**. These are component characteristics; the assembled-board performance also depends on the external protection components and layout. **Bus termination is deliberately external to this module**; no termination resistor is claimed as an onboard protection or function.

**Protocol distinction:** The schematic establishes CAN hardware connectivity; it does **not** verify that the firmware implements DroneCAN node discovery, messages, sensor data types, transfer timing, CAN bitrate, or diagnostics.

## 7. Power supply and startup control

### 7.1 Nominal power distribution

1. The aircraft **12 V nominal** input passes through main-supply fuse provision **`FH1` (`XF-506P`)**, surge suppression, and the **TPS26600** electronic fuse (`U9`).
2. The eFuse output powers a **12 V EMI filter** and the local 12 V distribution.
3. A switching converter creates the local **5 V** rail; an **AMS1117-3.3** regulator generates **3.3 V** for the microcontroller and logic.
4. Sensor supply connections are separately distributed through protected/fused outputs; the sensor-connector page shows multiple 5 V and 12 V outputs and individual fuses **`F2`–`F7`**.

### 7.2 CAN-power-controlled startup and shutdown — verified from wiring

The module has a **hardware power interlock** between the separate isolated `can5V` rail and the local 12 V → 5 V → 3.3 V supply. `can5V` drives the LED of optocoupler `U2` (`LTV-217-B-G`) via **`R1 = 820 Ω`** (approximately `(5 V − 1.2 V) / 820 Ω ≈ 4.6 mA` nominal). Its isolated output drives the **`SHDN#`** input of the `TPS26600PWPR` (`U9`).

- With **CAN 5 V present**: the optocoupler conducts and pulls the `SHDN#` control upward through the local 12 V-side network (`R10 = 68 kΩ`, `R9 = 10 kΩ`). Ideal divider arithmetic gives approximately `V_SHDN = 12 V × 10/(68 + 10) ≈ 1.54 V` at 12 V input, above the TPS26600's specified **≥1 V** enable level. The actual level also depends on optocoupler saturation, bias currents and supply voltage.
- With **CAN 5 V absent**: the optocoupler ceases conduction; **`R9 = 10 kΩ` pulls `SHDN#` low** toward local GND (rather than leaving it floating). The eFuse turns off its internal power MOSFETs and disconnects its **OUT** path from the incoming 12 V supply. The downstream 5 V / 3.3 V rails decay as their capacitors discharge. Its 12 V input, fuse, TVS, and other upstream components remain connected to the aircraft supply.
- **CAN 5 V returning** automatically reasserts the interlock. If the aircraft input voltage is in the permitted window and there is no active fault, the TPS26600 performs a controlled soft-start. A CAN power interruption therefore **does not permanently latch out** the local electronics.
- The TPS26600's back-to-back internal FETs support **reverse-current blocking**, preventing the downstream 12 V rail from simply conducting back into its input when its pass path is off. This is not a claim that every external sensor/supply connection in the whole assembly is galvanically disconnected.

| Aircraft 12 V                   | CAN-side 5 V | Local electronics                                                                                  |
| ------------------------------- | ------------ | -------------------------------------------------------------------------------------------------- |
| Absent                          | Absent       | Off                                                                                                |
| Present                         | Absent       | **Off**, because `SHDN#` is pulled low by `R9`; only upstream input-side circuits remain energized |
| Absent                          | Present      | Local electronics off; the isolated CAN transceiver bus side may have its CAN-side supply          |
| Present, within permitted range | Present      | eFuse enables and local 5 V / 3.3 V rails can start (provided no overcurrent/thermal fault)        |

The TPS26600 specifies a typical **20 µA shutdown quiescent current** at the IC (additional input-side resistor/TVS currents exist), so disabling the main module is **not** equivalent to physically removing the incoming 12 V. This hardware control is independent of MCU firmware. Actual output-rail discharge time depends on external load and capacitance. See [TI TPS2660x, §9.3.5.7](https://www.ti.com/lit/ds/symlink/tps2660.pdf).

### 7.3 eFuse minimum/maximum operating voltage, cut-off and restart hysteresis

The aircraft **12 V nominal** supply is gated by the `TPS26600PWPR` (`U9`). Its **system-level** operating-voltage window is set by external resistors; it must **not** be confused with the TPS26600 IC's own much broader **4.2–60 V component operating-input rating**. Outside the programmed voltage window, the eFuse disconnects its **downstream OUT** power path, while the upstream fuse/input protection remain connected to the aircraft supply.

The `voltageInput` sheet uses `R13 = 470 kΩ`, `R24 = 330 kΩ`, `R25 = 20 kΩ`, `R6 = 56 kΩ` and `R7 = 68 kΩ`, totalling **944 kΩ**. The UVLO tap sees `(R6 + R7) / 944 kΩ`, and the OVP tap sees `R7 / 944 kΩ`. The manufacturer's typical rising and falling thresholds are **1.19 V** and **1.10 V**, respectively.

| Supply-voltage event (aircraft 12 V input)                    |     Typical threshold | What the board does                                                                                                                               |
| ------------------------------------------------------------- | --------------------: | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Power-up / recovery from undervoltage**, voltage **rising** |            **9.06 V** | The UVLO condition clears and the eFuse _may turn ON_ if CAN-side 5 V is present and no other fault is active.                                    |
| **Undervoltage**, voltage **falling**                         | **8.37 V** (≈ 8.38 V) | The eFuse turns **OFF** and removes power from the downstream local electronics.                                                                  |
| **Overvoltage**, voltage **rising**                           |           **16.52 V** | The eFuse turns **OFF** to prevent the excessive input voltage reaching its output. This is an output cut-off, not a clamp on the aircraft input. |
| **Recovery from overvoltage**, voltage **falling**            |           **15.27 V** | The OVP condition clears and the eFuse _may turn ON again_, provided CAN-side 5 V is present and no other fault is active.                        |

**Nominal hysteresis:** UVLO `9.06 − 8.37 ≈ 0.69 V`; OVP `16.52 − 15.27 ≈ 1.25 V`. Hysteresis prevents rapid chatter around a single threshold: between **8.37 and 9.06 V**, or between **15.27 and 16.52 V**, ON/OFF state depends on whether the voltage was previously rising or falling and on the preceding fault state. For example, a unit that has tripped on overvoltage does **not** necessarily restart at 16.0 V; it remains OFF until the voltage drops below its OVP recovery threshold.

**Calculation from the installed resistor values:**

| Event              | Nominal equation     |       Result |
| ------------------ | -------------------- | -----------: |
| UVLO rising / ON   | `1.19 × (944 / 124)` |  **9.059 V** |
| UVLO falling / OFF | `1.10 × (944 / 124)` |  **8.374 V** |
| OVP rising / OFF   | `1.19 × (944 / 68)`  | **16.520 V** |
| OVP falling / ON   | `1.10 × (944 / 68)`  | **15.271 V** |

**Estimated manufacturing spread, not just nominal values.** Using the TPS26600 datasheet's **minimum and maximum comparator thresholds** over its stated test conditions, and assuming the **±0.1% resistor tolerance** specified for this design applies to all five divider resistors, the corner-calculated ranges are:

| Event              | Estimated minimum threshold | Nominal | Estimated maximum threshold |
| ------------------ | --------------------------: | ------: | --------------------------: |
| UVLO rising / ON   |                  **8.93 V** |  9.06 V |                  **9.34 V** |
| UVLO falling / OFF |                  **8.21 V** |  8.37 V |                  **8.58 V** |
| OVP rising / OFF   |                 **16.21 V** | 16.52 V |                 **17.04 V** |
| OVP falling / ON   |                 **15.03 V** | 15.27 V |                 **15.65 V** |

The table above is a **component-level analytical estimate**, not a measured or formally guaranteed end-product switching specification: divider loading, noise, transient response, optocoupler/`SHDN#` behavior, temperature effects beyond the datasheet's tested specifications and supply dynamics can influence actual transitions. It also means that **16 V on the aircraft power input is inside the nominal configured cutoff threshold, but close to its OVP boundary**; there is limited design margin for higher supply excursions or input ripple.

**Power permission takes precedence.** Even when the aircraft input is within this window, the eFuse output remains **OFF whenever the separate CAN-side 5 V supply is absent**, because optocoupler `U2` releases `SHDN#` and `R9` pulls it low. Restoring CAN-side 5 V only permits start-up when the voltage and fault conditions allow it. The thresholds above refer to **aircraft 12 V**, _not_ to the isolated CAN-side 5 V rail (which must not be subjected to continuous 16 V as presently designed).

Other programmed eFuse behavior in this circuit remains:

| Function                             | Schematic setting                                  |           Nominal result |
| ------------------------------------ | -------------------------------------------------- | -----------------------: |
| Electronic circuit-breaker detection | `R8 = 20 kΩ` at `ILIM`; `12 / R_ILIM[kΩ] + 0.03 A` |              **~0.63 A** |
| Start-up current-limit reference     | `12 / R_ILIM[kΩ]`                                  |              **~0.60 A** |
| Output soft-start                    | `C5 = 100 nF` on `dVdT`                            | **~10 ms design target** |

References: [Texas Instruments TPS2660x datasheet, electrical characteristics and UVLO/OVP sections](https://www.ti.com/lit/ds/symlink/tps2660.pdf); reviewed `voltageInput` schematic. All switching voltages above assume the divider is wired as reviewed and are not substitutes for full assembly testing.

### 7.4 eFuse fault and retry behavior — confirmed for `TPS26600PWPR`

**`MODE` pin 6 is left open** (marked unconnected in the schematic). The installed `TPS26600` variant therefore operates as an **electronic circuit breaker with automatic retry**, not a latched-off fuse.

| Situation                                               | TPS26600 response in this configuration                                                                                                                                                                                                                                                                                  |
| ------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Prolonged moderate overload above **~0.63 A**           | An internal breaker timer starts; after **~4 ms typical**, the pass FETs shut off and the open-drain `FLT#` fault output asserts low (although it is not connected to the MCU). The device attempts to restart after **~540 ms typical**; a continuing overload produces repeated trips/retries.                         |
| Hard output short / rapid current surge                 | **Fast-trip** responds at about `1.87 × 0.60 A + 0.015 A ≈ 1.14 A` (nominal model), with an internal comparator response of **~250 ns typical**. The circuit then attempts a controlled recovery with current limited near ~0.60 A; persistent faults lead to the breaker timer or thermal shutdown and automatic retry. |
| Input **below ~8.38 V**                                 | UVLO disables the output. Restart becomes possible on input rise **above ~9.06 V** with CAN permission still active.                                                                                                                                                                                                     |
| Input **above ~16.52 V**                                | The TPS26600 opens its pass FETs (an **overvoltage cut-off**, not voltage clamping). It re-enables below **~15.27 V** with other conditions met. The separate SMBJ18CA surge TVS serves a different role.                                                                                                                |
| Reverse input polarity / downstream-to-upstream current | Internal reverse-polarity and reverse-current-blocking protection act within TPS26600 component ratings. These are not complete-aircraft-system surge ratings.                                                                                                                                                           |
| Internal overheating                                    | Thermal protection turns off the eFuse at a nominal junction threshold around **157 °C**, and retries after sufficient cooling in the auto-retry configuration.                                                                                                                                                          |
| **Loss of CAN 5 V** at otherwise valid aircraft 12 V    | The optocoupler switches off and `R9` pulls `SHDN#` low. Output is disabled **for as long as CAN 5 V is absent**; the IC remains in low-quiescent-current shutdown on its input side. Restoring CAN 5 V permits a new soft-start.                                                                                        |

**Fault visibility:** `FLT#` (pin 14) and `IMON` (pin 10) are **unconnected** in the reviewed eFuse schematic. The hardware eFuse **does protect power autonomously**, but these eFuse fault/current-monitor signals are **not routed directly to the MCU** for telemetry or logging. A repeating fault while CAN power remains available can therefore cause cyclical module restarts without an explicit eFuse fault code.

**Protection distinction:** The TPS26600 interrupts the protected **downstream power path** during ordinary overloads and operating-window faults and automatically retries. The separate physical **main supply fuse at `FH1`** is intended as a **last-resort means of disconnecting a severely faulty module from the aircraft electrical network**, especially if there is an upstream/high-current fault or the electronic protection fails. Its actual installed fuse element and breaking characteristic are not specified by the holder alone.

References: [TI TPS2660x datasheet — device comparison, electrical characteristics, §§9.3.5–9.4](https://www.ti.com/lit/ds/symlink/tps2660.pdf).

## 8. Protective features and fault containment

### 8.1 Main aircraft power-network protection

The main power path combines **fuse provision (`FH1`)**, a **12 V transient-voltage suppressor (`D3`, SMBJ18CA)**, and the **TPS26600 eFuse**. The TVS limits selected incoming surge amplitudes; the configured eFuse supervises operating voltage and current and opens the downstream power path at the thresholds calculated in §7.3, using an auto-retry breaker response as explained in §7.4. The fuse is the last-resort protective element intended to interrupt excessive fault current and protect the aircraft electrical distribution network if the device develops a serious internal fault.

**Role of the main fuse:** The purpose of the fuse is to **isolate a severely damaged module from its aircraft power feed**, reducing the risk that an internal short circuit or other high-current failure propagates into and damages the onboard power network or wiring. `FH1` is shown as a fuse-holder/provision: the **actual fuse element, rating, interrupt capability, and time-current characteristic are not specified by the holder designation alone**. These must be established in the final electrical design.

A fuse does not replace upstream aircraft wiring protection, and it does not physically disconnect CAN_H/CAN_L. Fuse coordination must be confirmed so the protective element nearest the fault clears under the intended fault cases.

### 8.2 CAN power and communication protection

The separate CAN 5 V feed includes the **`F1` resettable fuse** to reduce sustained overcurrent from a faulty local CAN-side circuit. The CAN supply TVS and CAN-line ESD protection, together with the common-mode choke and isolated transceiver, are intended to improve immunity to line disturbances and limit fault propagation.

**What the fuse protects:** `F1` isolates/restricts the **CAN power feed** under excessive current; it is **not a switch inserted into CAN_H or CAN_L**. A PTC/resettable fuse normally transitions to a higher-resistance state and may automatically recover after the fault clears. It is therefore not equivalent to guaranteed permanent physical disconnection. A hard fault on CAN_H/CAN_L must be addressed through transceiver fault tolerance, line protection, network design, and system-level testing.

### 8.3 Sensor-input protection

The analog measurement paths contain **passive shunt clamps, series resistances, and RC filtering**, placed between external sensor wiring and the measurement IC. The pulse inputs similarly use input resistors, transient clamps, and transistor-level conversion. These circuits are intended to mitigate ESD, short disturbances, and certain miswiring/transient cases while reducing the current reaching sensitive logic and ADC pins.

The resistive-sensor excitation switches allow sensor stimulation to be enabled only when required, reducing unwanted DC loading and dissipation. Individual sensor supply outputs have fuses (`F2`–`F7`) and reverse-current/ideal-diode-oriented **MX5052S** circuitry. **The MX5052S is not, by itself, a programmable current-limiting load switch or electronic fuse**; protection depends on the surrounding fuses, transient clamps, wiring, and the overall fault scenario.

### 8.4 Protection while the module is unpowered

The external **normal 0–5 V** analog-input condition, and the proposed sustained **+16 V DC** fault, are analyzed in §3.3 and §8.5. The normal 0–5 V case is compatible with the unpowered ADC limits. Continuous +16 V is a separate thermal, back-power and power-domain protection requirement and **is not proven for every connector**. The following protection mechanisms still exist without firmware:

- **Each analog channel:** `D5` (`SMAJ16A`) and `D6` (`BZT52C7V5`) are passive shunts to local GND, `R12 = 1 kΩ` limits input-to-ADC current and `C13 = 100 nF` provides filtering. These do **not** rely on powered logic; the ADC input tolerates 0–5 V when unpowered, while sustained +16 V at the connector depends on the power ratings of `R12` and `D6`. This is **not** an assertion that high-energy surges are guaranteed to be limited to ±11 V.
- **Resistance-measurement excitation:** The back-to-back `FDN5618P` MOSFETs Q1/Q2 and `R14 = 100 kΩ` default the 5 V excitation branch off and oppose a direct sensor-to-5 V body-diode backfeed when the local 5 V rail is absent. Finite off-state leakage is possible.
- **Pulse input channels:** Their input resistors, TVS and transistor base circuits remain passively present without the 3.3 V supply; the logic output's 3.3 V pull-up is then inactive.
- **RPM channel:** Passive input resistance and filtering remain present; the signal conditioner cannot make valid output pulses without its supplies. Its separate unpowered-input absolute-maximum conditions are outside the specific analog 0–5 V assessment.
- **CAN physical bus:** The ISO1042-Q1 bus pins have the transceiver's defined unpowered high-impedance behavior; the external CAN transient suppressor and common-mode choke do not require firmware.
- **12 V system supply:** With CAN 5 V absent, the optocoupler and `SHDN#` pull-down disable the TPS26600 pass FETs; its reverse-current blocking also limits downstream-to-aircraft-supply conduction through the eFuse.

**Meaning of “safe while unpowered”:** Normal grounded 0–5 V sensor signals are not predicted to damage or power up the ADC directly. The excitation MOSFET pair has no simple forward body-diode path into 5 V while switched off. External +16 V DC is **not generally equivalent** to this normal state; additional circuit-specific conditions and exceptions appear below. No live bench test was performed.

### 8.5 Continuous +16 V DC at external interfaces — explicit requirement assessment

**Proposed acceptance criterion (new design requirement):** Each external signal input, communication pin, and sensor-supply output shall survive a **continuously applied +16 V DC relative to its own specified ground/return**, with the module powered normally **or completely unpowered**, without permanent damage, uncontrolled reverse-powering of the system, or a protection component exceeding its steady-state rating. This is **survival**, not a requirement to measure or transmit valid data while the fault is present. The supply input `can5V` is included in this assessment because it is a physical external input. Negative 16 V, voltage applied _between arbitrary pin pairs_, and a sustained powered 16 V source fed into every connector simultaneously are **not covered by the single-pin analysis** and require explicit additional tests.

| External connector / pin class         | +16 V DC with the module unpowered                                    | Reason and engineering outcome                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                |
| -------------------------------------- | --------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **8 × analog `SENS0`–`SENS7`**         | **Conditionally supported; component-rating check needed**            | `SMAJ16A` has 16 V standoff; `R12 = 1 kΩ` and `BZT52C7V5` limit the ADC pin to approximately 7–9 V. At 16 V, roughly **8.5 mA**, **72 mW in R12** and **64 mW in D6** are expected. Confirm actual R12 wattage, thermal derating and Zener minimum/maximum clamp over temperature. With excitation **enabled** during a 16 V input fault, a separate backfeed path may exist; see §3.3.                                                                                                                                                                                                                                                                                                                                                                       |
| **3 × pulse inputs**                   | **Supported by first-order electrical rating check**                  | `SMBJ18A` has an 18 V standoff; a 16 V logic-high passes through `R1 = 22 kΩ` into an NPN base. Approximate DC base current is `(16 − 0.7)/22 kΩ ≈ **0.70 mA**`, with **about 11 mW** in R1. The 3.3 V logic pull-up is inactive without power. Confirm ordinary resistor/transistor ratings and ground reference, but the circuit has no 16 V exposure of the MCU pin.                                                                                                                                                                                                                                                                                                                                                                                       |
| **Differential RPM `RPM+` / `RPM−`**   | **Current limited, but unpowered back-power condition is unresolved** | Each leg has **9.4 kΩ total series resistance** before MAX9924. For one +16 V line and VCC initially 0 V, input clamp current is of order `16 / 9.4 kΩ ≈ **1.7 mA**` (less after clamp voltage). The [MAX9924 data sheet](https://www.analog.com/media/en/technical-documentation/data-sheets/max9924-max9927.pdf) permits ±40 mA into its input pins but specifies pin voltage relative to **VCC + 0.3 V**. Its Schottky-isolated supply and local 5.1 V Zener can absorb some injected current, yet **unpowered VCC rise / partial powering cannot be excluded** by the series resistors alone. Do not claim complete powered-off independence of this channel without confirming maximum injected-current behavior and the VCC node under sustained input. |
| **CAN_H / CAN_L**                      | **Supported at IC/bus-protection component level**                    | The ISO1042-Q1 bus pins are rated for **±70 V DC bus faults**, including their specified unpowered high-impedance behavior; the `PESD2CANFD24V` CAN protection is not expected to clamp at +16 V. This does not imply that valid CAN communication is possible at a 16 V bus fault.                                                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| **5 V and 12 V sensor-supply outputs** | **Reverse blocking designed in; +16 V within MX5052S voltage range**  | Each output uses an integrated-MOSFET `MX5052S` OR-ing / reverse-current blocker and an `SMAJ16A` to local ground. The [MX5052S manufacturer data](https://www.maxinmicro.com/action/download?file=181) rates `IN`, `OUT`, and `VS` for up to **40 V operating** and **50 V absolute maximum**. When forced externally on OUT with local IN unpowered, reverse conduction is blocked but **approximately 2–3 mA OUT-pin leakage plus VS current** can flow internally; neither ideal zero leakage nor deliberate overvoltage clamping at 16 V is claimed. There are six such fused output branches, `F2`–`F7`.                                                                                                                                                |
| **Aircraft nominal 12 V power input**  | **Voltage survives nominally, with normal eFuse UV/OV conditions**    | `TPS26600` accepts 16 V at its power input; the external `SMBJ18CA` is outside its standoff region and the configured **~16.52 V nominal OVP rising threshold** is near 16 V. Component tolerances may cause an earlier shutdown; surviving a supply overvoltage and uninterrupted operation are distinct requirements. The upstream main fuse has the separate serious-fault protection function.                                                                                                                                                                                                                                                                                                                                                            |
| **CAN-side `can5V` power input**       | **FAILS the proposed blanket +16 V requirement**                      | This is a **nominal 5 V supply**, not a 16 V tolerant signal. `SMAJ5.0A` shunts the CAN power rail, with `F1` PTC feeding that rail; at sustained 16 V the TVS is strongly beyond its 5 V working standoff and its surge-watt rating is **not a DC power rating**. `ISO1042-Q1` also requires **4.5–5.5 V** at `VCC2`. Relying on PTC cycling to protect the downstream 5 V domain indefinitely is not a verified safe 16 V solution.                                                                                                                                                                                                                                                                                                                         |

**Result:** The design **cannot currently be documented as “all external inputs and outputs tolerate continuous +16 V DC when unpowered.”** The CAN 5 V supply is a clear exception. The analog resistor thermal rating and RPM partial-powering risk require explicit resolution before a universal claim can be made. The 5 V / 12 V sensor outputs and CAN signal lines already have appropriate reverse-blocking / fault-tolerant architectures in the reviewed circuit.

**Required design actions if the criterion is literal for _every physical pin_:**

1. **CAN-side supply:** Add a **16 V continuous-rated input-protection stage** before the protected 5 V CAN domain (e.g. a qualified overvoltage disconnect or a 16 V tolerant regulator, with suitable reverse-polarity strategy as required). The transceiver `VCC2` must never see 16 V. Replace or relocate the 5 V TVS as appropriate to the modified protected topology. Evaluate sustained fault power with `F1`; a resettable fuse and surge TVS alone do **not** prove indefinite 16 V tolerance.
2. **Analog channels:** Verify R12's exact package/power rating and Zener derating at maximum board temperature. If 16 V must be tolerated with resistance excitation **active**, include hardware current blocking / reverse isolation independent of firmware. Check the combined heat if all eight inputs simultaneously sit at 16 V.
3. **RPM:** Verify the off-state supply-node voltage and input-clamp current over temperature, both for a single +16 V leg and for both legs; prevent unwanted backfeeding if the off-state must remain electrically off. Use an input-protection architecture not dependent on powering the MAX9924 through its signal pins if needed.
4. **Qualification:** Apply +16 V DC for a specified continuous duration (e.g. the required mission/fault exposure), for every applicable pin in powered and unpowered states, including worst-case ambient temperature and simultaneous inputs, and confirm survival, leakage, no backfeed, no TVS overheating, and recovery to normal measurement. Specify the source impedance and ground-referencing conditions. Do **not** use the nominal +16 V survival result as a substitute for lightning/inductive-transient qualification.

## 9. Main hardware components

| Designator or circuit       | Component                                   | Role                                                                                       |
| --------------------------- | ------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `U1` (main)                 | STM32G0B1CCU7 microcontroller               | ADC SPI communication, timing/counting inputs, excitation control, CAN communication logic |
| `U11` (analog)              | ADS8688A                                    | Eight-channel, 16-bit analog-to-digital conversion                                         |
| `U3` (CAN)                  | ISO1042QDWVRQ1                              | Galvanically isolated CAN transceiver                                                      |
| `U9` (voltageInput)         | TPS26600-series eFuse                       | Main 12 V power gating and protection                                                      |
| `U2` (voltageInput)         | LTV-217-B-G optocoupler                     | Isolated detection of CAN 5 V to permit main startup                                       |
| `U7` (voltageInput)         | AMS1117-3.3                                 | 5 V to 3.3 V linear regulation                                                             |
| `U1` (engineRpm subcircuit) | MAX9924UAUB+                                | Differential variable-reluctance RPM-sensor front end                                      |
| `F1` (CAN)                  | JK-SMD0805-020-30V                          | CAN-side 5 V resettable overcurrent protection                                             |
| `FH1` (voltageInput)        | XF-506P fuse provision                      | Main supply fuse holder / serviceable circuit isolation                                    |
| `D2`, `L1` (CAN)            | PESD2CANFD24V-TR, ACT1210-510-2P-TL00       | CAN transient protection and common-mode filtering                                         |
| `F2`–`F7`, MX5052S stages   | Fused power-output and ideal-diode circuits | Power distribution to external sensors                                                     |

**Reference designators are not globally unique across independently defined reusable schematics.** Use the named schematic section together with the designator when servicing hardware.

## 10. Normal operation (intended sequence)

1. Connect an appropriately protected nominal 12 V aircraft power feed and the CAN harness, including the separately supplied CAN-side 5 V and CAN ground.
2. CAN-side 5 V activates the optocoupler; with acceptable 12 V input conditions, the main eFuse permits local power-up.
3. The local 5 V and 3.3 V rails rise, and the microcontroller initializes the ADC, selected input modes, pulse counters, and CAN peripheral.
4. The module samples its eight analog channels. For each resistive sender it selects the shared LOW/HIGH range, enables **one channel only for a brief excitation pulse** (revised target: 5 ms), waits for settling and acquires ADC/excitation-reference samples, then immediately turns that excitation off. Repeating a 5 ms pulse every 500 ms gives **1% duty cycle per channel**; eight sequential channels require approximately 40 ms of excitation windows per 500 ms cycle. Voltage-output sensors are measured with excitation disabled.
5. The module counts three general pulse inputs and the conditioned engine RPM pulses.
6. Firmware is expected to apply calibration/scaling, detect selected error conditions, and report measurements over DroneCAN.
7. Loss of CAN-side 5 V turns off the optocoupler, allows `R9` to pull `SHDN#` low, and switches the eFuse output off; on restoration it restarts automatically if input thresholds and current/temperature conditions are satisfied. Faults above the circuit-breaker threshold cause automatic trip/retry cycles; the upstream fuse is intended for severe faults.

Steps describing ADC configuration, telemetry, error detection, and CAN/DroneCAN communication are **expected firmware functions**, not verified by the supplied hardware project.

## 11. Review conclusions and remaining physical qualification

The following are **completed schematic/data-sheet determinations**, rather than issues deferred for someone else to interpret:

| Design question                                                                                                         | Result                                                                                                                                                                                                                                                                                                                                                                                                                              |
| ----------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Can normal external 0–5 V sensor signals remain connected while the module is unpowered?                                | **Yes, for the specified 0–5 V input range**. See §3.3.                                                                                                                                                                                                                                                                                                                                                                             |
| Do **all** external inputs and outputs meet a new **continuous +16 V DC** survival criterion, including when unpowered? | **No, not as drawn.** The separate nominal 5 V CAN supply fails the blanket requirement. The analog input is conditionally suitable subject to `R12`/Zener dissipation and mode control; the RPM path has an unpowered back-power concern. Pulse, CAN_H/CAN_L, sensor supply outputs, and nominal aircraft 12 V input have favorable component-level architectures. See §8.5.                                                       |
| What happens on loss of CAN-side 5 V?                                                                                   | `U2` goes nonconducting, `R9` pulls `SHDN#` low and `U9` opens the local 12 V power path. Main 12 V input-side circuitry still exists; local 5 V/3.3 V rails discharge. Restoring CAN 5 V allows automatic restart. See §7.2.                                                                                                                                                                                                       |
| What are the eFuse minimum and maximum operating voltages and hysteresis?                                               | At the aircraft 12 V input (typical), **UVLO OFF below 8.37 V, UVLO re-enable above 9.06 V; OVP OFF above 16.52 V, OVP re-enable below 15.27 V**. CAN-side 5 V must also be present. Comparator/resistor-tolerance estimates are in §7.3.                                                                                                                                                                                           |
| Which overload-fault mode is actually wired?                                                                            | `TPS26600PWPR` with `MODE` floating is an **auto-retry circuit breaker**, about **0.63 A detection**, **4 ms trip**, **540 ms retry**, with fast short-circuit response and thermal shutdown. See §§7.3–7.4.                                                                                                                                                                                                                        |
| Is an eFuse failure/status line available to the controller?                                                            | **No**: `FLT#` and `IMON` are not connected in the current schematic.                                                                                                                                                                                                                                                                                                                                                               |
| What are the two intended resistance ranges?                                                                            | `LOW` for **<2 kΩ**, `HIGH` for **>3 kΩ**, with **2–3 kΩ** overlap. No guaranteed HIGH-range maximum appears in the hardware drawing; see §3.2.                                                                                                                                                                                                                                                                                     |
| Is the resistive-sender excitation continuous?                                                                          | **No — pulse-only by design intent.** Requested firmware target: **5 ms ON, 2 Hz per channel**, sampling only near the end of the pulse (**1% duty per channel**). Schematic/RC/ADC timing permits this in principle; firmware and real sensors remain untested. See §3.2.1.                                                                                                                                                        |
| What is the theoretical resistance accuracy at −20, +25, and +80 °C?                                                    | **§3.2.2 separates ideal-ADC/resistor-only sensitivity, a clearly conditional calibrated scenario, and data-sheet maximum uncalibrated ADC error.** Earlier pessimistic figures were not typical-board accuracy predictions. R13 and the AUX-divider ratio are the key resistive parameters, and common reference drift cancels in the ratio. Actual TCR matching, AUX temperature drift and firmware calibration are not verified. |

### Physical qualifications that cannot be demonstrated from a circuit diagram

The electrical behavior above has been **analyzed, not physically measured**. Continuous +16 V tolerance on _every external connector_ is **not** verified and should not be stated as an existing capability until the §8.5 exceptions are addressed. Aircraft integration still calls for bench/qualification activities appropriate to the installation, especially verifying actual fuse ratings and fault-clearing energy, tolerances across supply/temperature, sensor accuracy, extreme ESD/surge and reverse-polarity events, residual output-voltage decay, sensor-ground fault conditions, EMC, insulation spacing, thermal dissipation and firmware behavior. This is a general hardware qualification boundary—not a claim that the three schematic questions remain unanswered.

### Other relevant observations

- **The main upstream fuse and the auto-retry eFuse serve complementary roles.** The eFuse reacts to defined overcurrent/overvoltage/undervoltage/thermal conditions; the upstream fuse is for major internal faults and aircraft electrical distribution protection. There is no guarantee of fuse selectivity without the selected fuse value/time-current curve.
- **CAN-side 5 V loss shuts down local measurement power, not the physical CAN_H/CAN_L wiring.**
- **The galvanic CAN isolation is intentional**, but system isolation depends on actual PCB creepage/clearance and external connections.
- **No firmware was supplied for inspection.** The ADC mode controls, actual resistance-range switching, pulsed excitation duration/duty cycle, calibrated measurement units, DroneCAN messages and alarms are intended software functions and have not been validated by this schematic review.

## 12. Design boundaries

The module is designed to reduce the likelihood that ordinary disturbances or certain internal failures damage the module, its sensors, or the shared aircraft power/CAN network. Nevertheless:

- It is **not** a substitute for correct onboard fusing, harness design, shielding, grounding, and CAN topology.
- It is **not** established as a redundant or certified flight-critical engine-monitoring channel.
- It does **not** guarantee survival under arbitrary sensor miswiring, lightning events, ground faults, reverse connections, or prolonged overvoltage. In particular, blanket **continuous +16 V DC tolerance on all external pins is NOT met**, as the CAN-side 5 V supply input must be separately protected (see §8.5).
- Its safe input amplitudes, operating temperature, power consumption, fault behavior, accuracy and reliability must be specified through component analysis and qualification testing.

## 13. Source schematics reviewed

The supplied EasyEDA Pro project contains a main six-sheet schematic and separate reusable interface schematics. The following named sheets/circuits were inspected from the project preview images:

- `main` — STM32G0 MCU, oscillator, programming/debug connections and interface signals.
- `sensors` — connector groups, three pulse channels, RPM input, sensor supply distribution and fuses.
- `can` — JST-GH CAN connector, supply fuse, transient protection, common-mode choke and isolated CAN transceiver.
- `voltageInput` — main fuse provision, TVS, TPS26600 eFuse, CAN-controlled optocoupler, EMI filter and 5 V/3.3 V conversion.
- `esd-protection` — local RC/test circuitry.
- `analog` — eight-channel ADS8688A ADC, analog conditioning/excitation blocks, shared `LOW_RES_EN` range-selection circuit, the **<2 kΩ / >3 kΩ / 2–3 kΩ overlap** note, and interface to the MCU.
- Reusable `adcProtection+exc_1`, `inpulseInput`, and `engineRpm` schematics — detailed analog excitation/protection, pulse conversion and VR/RPM front ends.

## 14. Component reference data

Manufacturer documents used to interpret component behavior (the assembled device is **not** thereby certified to their maximum component ratings):

1. [Texas Instruments — TPS2660x eFuse data sheet](https://www.ti.com/lit/ds/symlink/tps2660.pdf)
2. [Texas Instruments — ISO1042-Q1 isolated CAN transceiver](https://www.ti.com/product/ISO1042-Q1)
3. [Texas Instruments — ADS8688A ADC](https://www.ti.com/product/ADS8688A)
4. [Texas Instruments — ADS8688A data sheet, including unpowered input protection limits](https://www.ti.com/lit/ds/symlink/ads8688a.pdf)
5. [Analog Devices — MAX9924 variable-reluctance sensor interface](https://www.analog.com/en/products/max9924.html)
6. [Wuxi Maxin Micro — MX5052S integrated-MOSFET OR-ing circuit data sheet](https://www.maxinmicro.com/action/download?file=181)
7. [Lite-On — LTV-217-B-G optocoupler data sheet](https://datasheet.lcsc.com/lcsc/Lite-On-LTV-217-B-G_C115450.pdf)
8. [onsemi — FDN5618P P-channel MOSFET data sheet](https://www.onsemi.com/pdf/datasheet/fdn5618p-d.pdf)
9. [Diodes Incorporated — BZT52C7V5 7.5 V Zener](https://www.diodes.com/part/view/BZT52C7V5)
10. [Diodes Incorporated — SMAJ16A transient-voltage suppressor, 16 V standoff](https://www.diodes.com/part/view/SMAJ16A)
11. [STMicroelectronics — SMAJ5.0A transient-voltage suppressor, 5 V standoff](https://www.st.com/en/protections-and-emi-filters/smaj5-0a.html)
12. [Analog Devices — MAX9924 to MAX9927 sensor-interface data sheet](https://www.analog.com/media/en/technical-documentation/data-sheets/max9924-max9927.pdf)

---

**Engineering status:** Functional schematic review and manufacturer-data-sheet evaluation completed for nominal unpowered 0–5 V analog inputs, the two annotated resistance range-selection bands, the revised 5 ms / 2 Hz pulse timing, revised conditional resistance-accuracy models at −20/+25/+80 °C distinguishing calibration, ADC maximum errors, common-reference cancellation, 0.1% initial resistor tolerance and unverified TCR, TPS26600 UVLO/OVP cut-off and restart thresholds with hysteresis and estimated tolerances, TPS26600 trip/auto-retry, CAN-controlled shutdown, and the proposed sustained +16 V DC fault condition. The resistance-excitation **5 ms pulse, 2 Hz/channel, 1% duty** is a **requested firmware operating target**, not a verified implementation; the temperature-dependent accuracy values in §3.2.2 are conditional error-budget calculations, not qualified instrument specifications. **A universal all-pin +16 V DC survival rating is NOT yet supported by the current CAN 5 V input design.** **Physical testing, firmware verification, and aircraft-level qualification remain separate activities.**
