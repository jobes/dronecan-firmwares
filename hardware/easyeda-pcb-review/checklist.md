
# PCB Pre-Manufacturing Checklist

Complete this checklist before releasing the existing four-layer EasyEDA PCB to JLCPCB.

## Manufacturing workflow

- JLCPCB: PCB fabrication and TOP-side Economic PCBA.
- User: manual assembly of all BOTTOM-side components.
- Bottom-side components and JST-GH positions are immutable.
- Bottom-layer L4 routing is editable.
- All modifications are saved to the original project.
- Git operations are strictly forbidden.

## Checklist instructions

- Inspect the actual saved EasyEDA project and schematic.
- Perform checks directly only when suitable tools are available.
- Request manual verification for checks the agent cannot execute.
- Use `[x]` only for verified checks.
- Leave `[ ]` for unresolved or unverified checks.
- Use `N/A` with justification when a check does not apply.
- Record every unresolved issue in the final report.
- Never assume a check passed without evidence.
- Do not use Git for inspection, comparison, or recovery.
- Do not declare the PCB ready while mandatory release blockers remain.

### Verification status

Every applicable check must have one of these statuses:

- `PASS` — Verified successfully.
- `FAIL` — Verified problem remains.
- `UNVERIFIED` — Evidence or tool capability is unavailable.
- `MANUAL ACTION REQUIRED` — User must perform a check.
- `N/A` — Not applicable, with justification.

Manual checks do not automatically block independent PCB editing.

Group manual verification requests near the final manufacturing-review stage whenever practical.

### Project information

**Project:** __________

**PCB revision:** __________

**Schematic revision:** __________

**Review date:** __________

**JLCPCB order configuration:** __________

---

## 1. Project and immutable constraints

- [ ] All changes were saved directly to the original EasyEDA project.
- [ ] No Git commands, integrations, staging, commits, stashes, or repository operations were performed by the agent.
- [ ] No backup or alternative project version was created by the agent.
- [ ] Existing unrelated user changes were preserved.
- [ ] The PCB still has exactly four copper layers.
- [ ] Board outline, dimensions, cutouts, and mounting holes are unchanged.
- [ ] Mechanical keep-outs and fixed mechanical features are unchanged.
- [ ] All JST-GH connectors retain their original positions, rotations, footprints, and pinouts.
- [ ] All bottom-side components retain their original positions, rotations, footprints, pads, and electrical assignments.
- [ ] No bottom-side components were added, removed, or replaced.
- [ ] Any L4 tracks, vias, or copper-pour modifications preserve bottom-side component geometry and manual soldering access.
- [ ] No unauthorized schematic connectivity, component values, or net assignments were changed.

---

## 2. Connector pin labeling — RELEASE BLOCKER

### 2.1 Individually wired connectors

Every connector intended for attaching individual wires MUST have a readable silkscreen label identifying the actual electrical function of EACH terminal.

This applies especially to:

- Screw terminal blocks.
- Spring-clamp terminal blocks.
- Pluggable terminal blocks.
- Individual-wire pin headers.
- Other connectors with separately accessible wire terminals where practical labeling space exists.

### Mandatory checks

- [ ] Every applicable connector has a functional label for EACH individual terminal.
- [ ] Labels identify the real electrical function, signal, voltage, or polarity.
- [ ] Every label matches the actual schematic net and connector pin number.
- [ ] Labels are aligned unambiguously with their corresponding physical terminals.
- [ ] Power terminals have correct voltage and polarity identification where applicable.
- [ ] Ground terminals are identified correctly, including distinct ground domains where relevant.
- [ ] Communication signals use correct names, such as `CANH`, `CANL`, `RS485_A`, `RS485_B`, `TX`, `RX`, or `GND`.
- [ ] Labels are visible after connector installation.
- [ ] Labels are readable in the intended wiring orientation.
- [ ] Labels are not hidden by the connector body, enclosure, or nearby components.
- [ ] Labels meet the selected JLCPCB silkscreen requirements.
- [ ] Labels do not overlap solder pads, exposed copper, holes, or keep-outs.
- [ ] No pin function or voltage was guessed.

### Examples

Correct four-terminal power connector:

    +24V   GND   +5V   GND

Correct CAN terminal connector:

    CANH   CANL   GND

Correct sensor connector:

    3V3    GND    SDA   SCL

Incorrect when individual pin labels are required:

    J1
    POWER
    SENSOR

A connector name alone does not replace individual terminal labels.

### 2.2 Compact connector exceptions

Individual pin labels are NOT mandatory for miniature connectors where physical space makes them impractical.

Examples:

- JST-GH.
- Other miniature high-density connectors.
- Compact connectors whose pin pitch or surrounding geometry prevents readable labels.

For these connectors:

- [ ] Verify every pin against the schematic.
- [ ] Verify connector orientation and pin numbering.
- [ ] Verify power polarity and signal mapping.
- [ ] Preserve the original connector position and footprint.
- [ ] Do not force unreadable individual pin labels into insufficient space.
- [ ] Add an optional connector-level functional label only when useful and practical.

Do not treat an exempt compact connector as failed solely because its pins lack individual silkscreen labels.

### 2.3 Per-connector verification

Complete one row for EVERY physical connector.

| Ref | Connector type | Pin labels required? | Pinout verified? | Labels verified? | Result |
|---|---|---|---|---|---|
| ... | ... | YES / NO | PASS / FAIL | PASS / FAIL / N/A | ... |

**Release rule:** Any missing, incorrect, misleading, or unreadable mandatory individual terminal label is a release blocker.

If no permitted labeling area exists, report the conflict. Never move immutable connectors or change the board outline to create space.

---

## 3. Switches, buttons, DIP switches and jumpers — RELEASE BLOCKER

Every user-operated control must clearly identify its actual function.

For switches with multiple physical positions, the relevant electrical function of each selectable position must be clear.

### 3.1 General control labeling

- [ ] Every user-operated switch has a functional label.
- [ ] Every pushbutton has a functional label.
- [ ] Every toggle or slide switch has its controlled function identified.
- [ ] Every jumper intended for user configuration has meaningful labeling.
- [ ] Every independently operated DIP switch section has its own functional identification.
- [ ] Every user-adjustable selector or configuration control is identifiable.
- [ ] Labels match actual schematic behavior, not merely component reference designators.
- [ ] Labels remain readable after assembly and intended installation.
- [ ] Silkscreen text does not violate manufacturing or mechanical clearances.
- [ ] No fixed switch, button, or jumper was moved or modified to make room for text.

### 3.2 Switch positions and states

- [ ] Every multi-position switch has meaningful position/state labeling where applicable.
- [ ] `ON` and `OFF` labels correspond to the actual physical positions.
- [ ] The electrical behavior of each position was verified against the schematic and switch datasheet.
- [ ] Switch footprint orientation was checked before assigning position labels.
- [ ] Mechanical actuator movement direction was verified.
- [ ] Multi-position switches have distinct labels for all relevant selectable states.
- [ ] Labels are positioned so the user can tell which physical switch position they describe.
- [ ] No ON/OFF orientation was inferred from the footprint appearance alone.

Correct examples:

    CAN TERM
    OFF   ON

    MODE
    RUN   BOOT

    POWER
    OFF   ON

    CONTROL
    AUTO  MANUAL

The actual physical alignment must match the installed component.

### 3.3 Pushbuttons

- [ ] Each pushbutton is labeled with its actual function.
- [ ] Labels such as `RESET`, `BOOT`, `TEST`, or `PAIR` match the schematic.
- [ ] The label remains visible and unambiguous during operation.
- [ ] Momentary and latching behavior is correctly understood where relevant.
- [ ] Buttons with multiple functions are not misleadingly labeled.

A simple `SW1` or `S1` reference designator is not sufficient as the functional label.

### 3.4 DIP switches

- [ ] Each independently operated DIP switch has a meaningful identification.
- [ ] DIP switch numbering matches the physical package and schematic.
- [ ] The `ON` direction is verified against the actual installed component.
- [ ] Labels clearly identify each switch's function.
- [ ] Configurable or conditional behavior is described without misleading the user.

Example for a four-section DIP switch:

    1  TERM
    2  BIAS
    3  ADDR0
    4  ADDR1

A common `ON` direction indicator may be used when correct for the actual component.

### 3.5 Jumpers and configuration headers

- [ ] Every user-configurable jumper has a meaningful functional label.
- [ ] Each selectable jumper configuration is clearly identifiable.
- [ ] Pin numbers and shorting positions match actual electrical behavior.
- [ ] Jumper polarity or voltage selection is labeled where relevant.
- [ ] Labels do not suggest unsafe or unsupported configurations.

Example:

    BOOT
    RUN / PROG

A jumper reference such as `JP1` alone does not adequately explain its function.

### 3.6 Externally wired switch terminals

If a switch or control exposes terminals for manual wire connection, label EACH terminal with its verified electrical function.

Examples:

    COM   NO   NC

or appropriate actual signal names.

- [ ] Each externally wired terminal has a correct individual label.
- [ ] Terminal labels match physical contact numbering and the datasheet.
- [ ] NO/NC behavior was verified rather than guessed.
- [ ] Labels are readable in the intended wiring orientation.

PCB-mounted internal switch solder pads do not require individual pin labels unless they are also intended for user wiring or access.

### 3.7 Small-control exceptions

For miniature SMD pushbuttons, compact DIP switches, and other small controls, individual internal solder-pad labels are not required.

However:

- The user-facing control function must still be clear.
- Required configuration/state identification must be practical and unambiguous.
- Actual switching direction and electrical behavior must be verified.
- Unreadable or misleading text must not be added merely to satisfy the checklist.

If required labeling cannot fit, report the issue and obtain an approved labeling solution or explicit exception.

### 3.8 Per-control verification

Complete one row for EVERY user-operated control.

| Ref | Control type | Function | States verified? | Silkscreen verified? | Result |
|---|---|---|---|---|---|
| ... | ... | ... | PASS / FAIL / N/A | PASS / FAIL | ... |

**Release rule:** Missing, incorrect, or misleading mandatory control labels or state markings are release blockers.

---

## 4. ERC and schematic verification — USER-ASSISTED

ERC must be performed manually by the user unless the agent has an actual supported ERC execution tool.

### 4.1 ERC execution

- [ ] ERC was executed in EasyEDA by the user or through an actually available supported tool.
- [ ] ERC results correspond to the applicable schematic revision.
- [ ] The agent received or accessed sufficient ERC results.
- [ ] All ERC errors were reviewed.
- [ ] All ERC warnings were reviewed.
- [ ] Critical electrical issues were resolved.
- [ ] Remaining exceptions are justified and documented.
- [ ] If schematic changes required another ERC run, the updated results were reviewed.

### 4.2 ERC rules

- Never claim ERC was executed unless it actually was.
- Never simulate or invent ERC results.
- Never mark ERC `PASS` based only on visual schematic inspection.
- An existing valid ERC report may be reused if the schematic and relevant electrical connectivity have not changed.
- PCB routing-only modifications do not automatically invalidate schematic ERC.
- Missing ERC evidence must be reported as `UNVERIFIED` or `MANUAL ACTION REQUIRED`.

**ERC status:**

`PASS / FAIL / UNVERIFIED / MANUAL ACTION REQUIRED`

### 4.3 Electrical schematic review

Perform these checks independently where supported.

- [ ] PCB connectivity matches the schematic.
- [ ] No unintended electrical shorts exist.
- [ ] No required electrical connection remains unrouted.
- [ ] No required pins are unexpectedly floating.
- [ ] Power-entry polarity is correct.
- [ ] Supply voltages and component ratings are compatible.
- [ ] Input protection is connected correctly.
- [ ] Reverse-polarity protection is correct where required.
- [ ] Fuses or current-limiting devices are appropriate where required.
- [ ] ESD/TVS protection is correctly connected.
- [ ] Regulator connections and feedback networks match their datasheets.
- [ ] Decoupling capacitor values and connections are correct.
- [ ] Required pull-up and pull-down resistors are present and correctly connected.
- [ ] Reset, boot, and configuration circuits are correct.
- [ ] Oscillator and clock circuits are appropriate where present.
- [ ] The two ground domains have the correct electrical relationship.
- [ ] No unintended ground-domain bridges exist.
- [ ] Voltage-dependent clearances and isolation requirements are satisfied.
- [ ] Connector pin labels match actual electrical connectivity.
- [ ] Switch labels and states match actual electrical behavior.

These independent checks do not replace ERC.

---

## 5. Component placement and routing

### 5.1 Placement

- [ ] Decoupling capacitors are close to their corresponding IC supply pins.
- [ ] Decoupling connections have short supply and return paths.
- [ ] Bulk capacitors are appropriately positioned.
- [ ] ESD/TVS protection is close to protected connectors.
- [ ] Protection discharge paths are short and connected to the correct ground.
- [ ] Regulators follow manufacturer layout guidance.
- [ ] Functional component groups are logically arranged.
- [ ] Sensitive analog signals are separated from noisy switching nodes.
- [ ] Top-side component clearances are sufficient.
- [ ] Bottom-side components remain in their original positions.
- [ ] Bottom-side manual soldering access is preserved.

### 5.2 Routing

- [ ] All required electrical nets are completely routed.
- [ ] No unintended dangling track ends exist.
- [ ] No unnecessary dead-end branches exist.
- [ ] No unexplained signal stubs exist.
- [ ] No disconnected routing vias exist.
- [ ] No orphan copper islands exist.
- [ ] No unintended shorts exist.
- [ ] No routing violates keep-outs.
- [ ] Track widths and clearances are appropriate.
- [ ] Unnecessary excessive vias and detours have been avoided.
- [ ] Ground-return paths are electrically valid.
- [ ] Copper pours were regenerated after routing changes.
- [ ] Thermal relief connections are correct.
- [ ] L4 routing does not compromise hand soldering.
- [ ] No new exposed copper creates solder-bridging risks.

### 5.3 CAN and RS-485

- [ ] CANH and CANL are connected correctly.
- [ ] RS-485 A and B are connected correctly according to the selected transceiver datasheet.
- [ ] Differential-pair routing is reasonably symmetric.
- [ ] Unnecessary pair separation and length differences are minimized.
- [ ] Differential-pair reference paths are valid.
- [ ] Pairs avoid unnecessary stubs.
- [ ] Termination is appropriate for the actual bus topology.
- [ ] Bias resistors are correctly connected where present.
- [ ] ESD protection and common-mode chokes are correctly connected where present.
- [ ] Controlled impedance has been calculated from the actual stack-up if required.
- [ ] CAN/RS-485 connector terminal labels match their actual nets.

---

## 6. Trace widths, power and thermal checks

Trace width must be checked electrically, not only against manufacturing minimums.

- [ ] Maximum expected continuous current is known for important power paths.
- [ ] Peak and relevant fault currents are considered.
- [ ] Copper thickness is known or marked `UNVERIFIED`.
- [ ] Internal and external layer differences are considered.
- [ ] Important power-track widths are sufficient for their current.
- [ ] Voltage drop is acceptable.
- [ ] Expected temperature rise is acceptable.
- [ ] The narrowest section of each important power path was inspected.
- [ ] Pad breakout restrictions were checked.
- [ ] Thermal relief spoke widths are adequate.
- [ ] Via dimensions and current capacity are adequate.
- [ ] Parallel vias are used where justified.
- [ ] Ground returns have sufficient current capacity.
- [ ] Switching-current paths are reasonably compact.
- [ ] High-power components have adequate thermal paths.
- [ ] Thermal vias do not create bottom-side soldering problems.
- [ ] High-voltage clearance requirements are satisfied where applicable.

Unknown electrical loads must be reported as `UNVERIFIED`, not treated as acceptable automatically.

---

## 7. DRC verification — TOOL-DEPENDENT

DRC must be performed using the available EasyEDA tools or manually by the user.

### 7.1 DRC execution

- [ ] Final DRC was executed after the latest routing changes and copper repours.
- [ ] DRC results correspond to the current saved PCB revision.
- [ ] The agent received or accessed sufficient DRC results.
- [ ] All DRC errors were reviewed.
- [ ] All DRC warnings were reviewed.
- [ ] Critical DRC errors were resolved.
- [ ] Remaining warnings were justified and documented.
- [ ] DRC was repeated after corrections affecting design-rule compliance.

### 7.2 DRC rules

- Do not attempt unsupported DRC automation.
- Do not invent DRC results.
- Do not weaken DRC rules to eliminate errors.
- Do not mark DRC `PASS` based only on visual inspection.
- Do not reuse stale DRC results after relevant PCB modifications.
- Request manual verification when direct DRC execution is unavailable.

**DRC status:**

`PASS / FAIL / UNVERIFIED / MANUAL ACTION REQUIRED`

### 7.3 DRC findings

- [ ] Trace-to-trace clearances comply with the selected process.
- [ ] Track widths comply with fabrication requirements.
- [ ] Via dimensions meet manufacturing requirements.
- [ ] Drill sizes and annular rings are acceptable.
- [ ] Copper-to-board-edge clearance is acceptable.
- [ ] Copper-to-hole and copper-to-slot clearances are acceptable.
- [ ] Solder-mask openings are correct.
- [ ] No unintended solder-mask exposure exists.
- [ ] No silkscreen overlaps exposed pads or manufacturing keep-outs.
- [ ] All remaining DRC warnings are understood and documented.

---

## 8. Mechanical and JLCPCB manufacturing

### 8.1 Mechanical checks

- [ ] PCB dimensions match the original design.
- [ ] Board outline is correct and closed.
- [ ] Mounting holes are unchanged.
- [ ] Cutouts and mechanical features are unchanged.
- [ ] JST-GH positions and orientation are unchanged.
- [ ] Bottom-side component placement is unchanged.
- [ ] Top-side component mechanical clearances are acceptable.
- [ ] Connector mating and cable access are practical.
- [ ] Enclosure compatibility was checked where applicable.
- [ ] Manual soldering with the user's large iron remains practical.
- [ ] Top-side parts will not be unnecessarily exposed to heat or mechanical damage during bottom-side assembly.

### 8.2 JLCPCB fabrication

Verify against the CURRENT selected JLCPCB order configuration.

- [ ] Four-layer PCB fabrication is supported.
- [ ] Selected stack-up is supported.
- [ ] Board thickness is supported.
- [ ] Copper weight is supported.
- [ ] Trace widths and clearances are supported.
- [ ] Drill sizes and via geometry are supported.
- [ ] Solder-mask design meets process rules.
- [ ] Silkscreen height, stroke width, and spacing meet current legibility rules.
- [ ] Surface finish is appropriate.
- [ ] Required component-to-edge clearances are acceptable.
- [ ] Tooling, fiducial, and panelization requirements are satisfied where applicable.
- [ ] No unnecessary expensive special manufacturing process is required.
- [ ] Any order-specific JLCPCB DFM warnings have been reviewed.

Use current official JLCPCB limits; do not assume generic PCB minimums apply to every Economic PCBA configuration.

### 8.3 Supplier-side manual checks

If the agent cannot access JLCPCB's order system or relevant supplier tools:

- [ ] The user has verified relevant PCB fabrication settings.
- [ ] The user has checked the available assembly options.
- [ ] Supplier-side DFM results were provided or made accessible.
- [ ] Reported supplier warnings were reviewed.
- [ ] Any supplier-confirmed blocker was resolved.

Do not claim successful JLCPCB online approval without evidence.

---

## 9. JLCPCB Economic PCBA and manual assembly

### 9.1 Factory assembly

- [ ] JLCPCB Economic PCBA is selected for TOP-side assembly only.
- [ ] The chosen four-layer PCB configuration is compatible with the selected assembly service.
- [ ] Every factory-mounted part has the correct footprint and package.
- [ ] Manufacturer and JLCPCB part identifiers are correct.
- [ ] Economic PCBA eligibility is verified.
- [ ] Required factory components are available or supplier limitations are documented.
- [ ] No component was silently substituted.
- [ ] Top-side component spacing meets assembly requirements.
- [ ] Component rotations and polarity are correct.
- [ ] Pin-1 orientation is correct.
- [ ] Board-edge assembly requirements are satisfied.

### 9.2 Factory BOM and CPL

- [ ] Factory BOM includes only the top-side components selected for assembly.
- [ ] Factory CPL includes only the top-side components selected for assembly.
- [ ] No bottom-side component is included in the factory placement request.
- [ ] BOM/CPL reference designators match the PCB.
- [ ] CPL positions and rotations are correct.
- [ ] CPL component side is correct.
- [ ] Placement preview was checked where available.
- [ ] Polarity-sensitive components were checked in the preview.
- [ ] A separate bottom-side manual assembly list is available when required.
- [ ] The complete design BOM remains consistent with the schematic.

### 9.3 Manual bottom-side assembly

- [ ] Every bottom-side component remains in its original position.
- [ ] Every bottom-side pad remains accessible.
- [ ] Solder-mask-covered routing does not introduce soldering hazards.
- [ ] Vias near manual solder joints are appropriately positioned or protected.
- [ ] The user's larger soldering iron can approach relevant pads.
- [ ] Bottom-side installation is practical after top-side factory assembly.
- [ ] Top-side components will not obstruct required manual work.
- [ ] Manual assembly does not require moving locked components.
- [ ] User-operated controls remain accessible after assembly.
- [ ] All required connector and control silkscreen markings remain readable.

### 9.4 Assembly preview — TOOL-DEPENDENT

If direct preview inspection is unavailable:

- [ ] The user has opened the JLCPCB assembly placement preview.
- [ ] The user verified the selected placement side.
- [ ] Component rotations and pin-1 orientations were checked.
- [ ] All unexpected unplaced or incorrectly mapped components were reviewed.
- [ ] The results were communicated to the agent.

Missing assembly-preview evidence must be marked `UNVERIFIED` when relevant to the release decision.

---

## 10. Final manufacturing files — TOOL-DEPENDENT

### 10.1 Export verification

- [ ] Original project files have been saved.
- [ ] Manufacturing exports correspond to the same saved revision.
- [ ] Gerber files contain all four copper layers.
- [ ] Board outline is correct in the Gerber viewer.
- [ ] Copper layers were visually inspected.
- [ ] Drill files were inspected.
- [ ] Plated and non-plated holes are correctly represented.
- [ ] Solder-mask layers were inspected.
- [ ] Silkscreen layers were inspected.
- [ ] Mandatory individual connector terminal labels are present in final Gerbers.
- [ ] Mandatory switch functions and position labels are present in final Gerbers.
- [ ] Polarity and pin-1 markings are correct.
- [ ] Silkscreen labels are not clipped, hidden, or merged with pads.
- [ ] BOM and CPL match the final PCB revision.
- [ ] No stale manufacturing export was included.
- [ ] JLCPCB order/placement preview was inspected where available.

### 10.2 Manual export inspection

When the agent cannot generate or inspect manufacturing exports directly:

- [ ] The user generated exports from the final saved project.
- [ ] The user inspected Gerbers using an appropriate viewer.
- [ ] The user checked drill files.
- [ ] The user checked the factory BOM and CPL.
- [ ] The user verified mandatory silkscreen markings.
- [ ] Any detected issues were reported to the agent.
- [ ] The agent reviewed the available evidence.

Do not claim export verification passed without actual inspection.

**Export status:**

`PASS / FAIL / UNVERIFIED / MANUAL ACTION REQUIRED`

---

## 11. Final release report

### 11.1 Project integrity

| Check | Result |
|---|---|
| Original project modified directly | YES / NO |
| Changes saved | YES / NO |
| Git operations by agent | NONE / VIOLATION |
| Files staged by agent | NONE / VIOLATION |
| Commits created by agent | NONE / VIOLATION |
| Stashes created by agent | NONE / VIOLATION |
| Project backups created by agent | NONE / VIOLATION |
| Immutable PCB geometry preserved | PASS / FAIL / UNVERIFIED |
| Bottom components preserved | PASS / FAIL / UNVERIFIED |
| JST-GH connectors preserved | PASS / FAIL / UNVERIFIED |

These entries describe the agent's own actions. Do not use Git to verify them.

### 11.2 Verification execution

| Check | Execution method | Result |
|---|---|---|
| ERC | AGENT / USER / NOT RUN | PASS / FAIL / UNVERIFIED |
| DRC | AGENT / USER / NOT RUN | PASS / FAIL / UNVERIFIED |
| Schematic connectivity | AGENT / USER / NOT RUN | PASS / FAIL / UNVERIFIED |
| Gerber inspection | AGENT / USER / NOT RUN | PASS / FAIL / UNVERIFIED |
| JLCPCB DFM | AGENT / USER / NOT RUN | PASS / FAIL / UNVERIFIED |
| BOM/CPL verification | AGENT / USER / NOT RUN | PASS / FAIL / UNVERIFIED |
| Assembly preview | AGENT / USER / NOT RUN | PASS / FAIL / UNVERIFIED |

For checks performed by the user, record the provided evidence and applicable design revision.

### 11.3 Electrical and routing results

| Check | Result |
|---|---|
| Required unrouted connections | ____ / UNVERIFIED |
| ERC errors | ____ / UNVERIFIED |
| ERC unresolved warnings | ____ / UNVERIFIED |
| DRC errors | ____ / UNVERIFIED |
| DRC unresolved warnings | ____ / UNVERIFIED |
| Unintended shorts | ____ / UNVERIFIED |
| Unintended dead-end tracks | ____ / UNVERIFIED |
| Disconnected vias | ____ / UNVERIFIED |
| Orphan copper islands | ____ / UNVERIFIED |
| Ground domains and return paths | PASS / FAIL / UNVERIFIED |
| CAN routing | PASS / FAIL / UNVERIFIED |
| RS-485 routing | PASS / FAIL / UNVERIFIED |
| Trace widths and current capacity | PASS / FAIL / UNVERIFIED |
| Voltage drop and thermal checks | PASS / FAIL / UNVERIFIED |

### 11.4 Silkscreen verification

| Check | Result |
|---|---|
| Connectors requiring individual pin labels | ____ |
| Connectors with complete required pin labels | ____ |
| Compact connectors with verified exemptions | ____ |
| User-operated controls requiring labels | ____ |
| Controls with verified functional labels | ____ |
| Switch positions/states verified | PASS / FAIL / UNVERIFIED |
| DIP switch identification verified | PASS / FAIL / UNVERIFIED |
| Jumper identification verified | PASS / FAIL / UNVERIFIED |
| Silkscreen readability after assembly | PASS / FAIL / UNVERIFIED |

Every required connector pin label and user-operated control label must be checked against the actual schematic and physical geometry.

### 11.5 Manufacturing verification

| Check | Result |
|---|---|
| Four-layer JLCPCB compatibility | PASS / FAIL / UNVERIFIED |
| Board stack-up and thickness | PASS / FAIL / UNVERIFIED |
| Fabrication DFM | PASS / FAIL / UNVERIFIED |
| Gerber and drill inspection | PASS / FAIL / UNVERIFIED |
| Economic PCBA eligibility | PASS / FAIL / UNVERIFIED |
| Factory BOM | PASS / FAIL / UNVERIFIED |
| Factory CPL | PASS / FAIL / UNVERIFIED |
| JLCPCB placement preview | PASS / FAIL / UNVERIFIED |
| Bottom-side soldering access | PASS / FAIL / UNVERIFIED |

### 11.6 Outstanding issues

Record every unresolved problem.

| Severity | Location / Reference | Problem | Required action | Status |
|---|---|---|---|---|
| BLOCKER / MAJOR / MINOR / INFO | ... | ... | ... | OPEN / FIXED / APPROVED |

### 11.7 Manual actions required

List every remaining manual verification task.

| Check | Required user action | Reason | Status |
|---|---|---|---|
| ERC | Run ERC and provide results | Tool unavailable | PENDING / DONE |
| DRC | Run final DRC and provide results | Tool unavailable | PENDING / DONE |
| Other | ... | ... | PENDING / DONE |

Include only actions actually required and not already verified.

Do not request completed checks again unless the relevant design revision has changed or previous evidence is insufficient.

### 11.8 Manufacturing release blockers

The PCB MUST NOT be declared READY if any of the following remains unresolved:

- Required connector terminal labels are missing, incorrect, or unreadable.
- Required switch, button, DIP switch, or jumper functional/state labels are missing or incorrect.
- Any unintended short circuit or required open connection remains.
- A critical ERC/DRC or fabrication DFM violation remains.
- A relevant power trace, via, or return path has confirmed inadequate capacity.
- Critical CAN/RS-485 pin mapping or polarity is incorrect.
- A mandatory electrical isolation or clearance requirement is violated.
- Immutable board geometry, JST-GH placement, or bottom components were changed.
- The factory BOM/CPL incorrectly requests bottom-side placement.
- The selected JLCPCB order has a known unresolved manufacturing or assembly blocker.

Missing mandatory evidence must produce `UNVERIFIED`, not `READY`.

A compact JST-GH connector properly exempted from individual silkscreen pin labels is NOT a release blocker merely because those labels are absent.

### 11.9 Final verdict

**Bare PCB fabrication:**

`READY / NOT READY / UNVERIFIED`

**JLCPCB Economic PCBA — TOP ONLY:**

`READY / NOT READY / UNVERIFIED`

**Bottom-side manual soldering access:**

`PASS / FAIL / UNVERIFIED`

**Fully assembled and tested product:**

`READY / NOT READY / UNVERIFIED`

**OVERALL SPECIFIED ORDER:**

`READY / NOT READY / UNVERIFIED`

### Final decision rules

- `READY`: All mandatory checks for the relevant deliverable have been verified and passed.
- `NOT READY`: A confirmed mandatory blocker remains.
- `UNVERIFIED`: Mandatory information, inspection, or supplier confirmation is missing.

A clean DRC alone does not establish manufacturing readiness.

The presence of bottom-side components intentionally reserved for user hand soldering is not, by itself, an Economic PCBA blocker.

Never claim the fully assembled product is tested before the user completes assembly and actual testing.

---

## 12. References

Verify current order-specific requirements before manufacturing.

- [JLCPCB PCB Capabilities](https://jlcpcb.com/capabilities/pcb-capabilities)
- [JLCPCB PCB Assembly Capabilities](https://jlcpcb.com/capabilities/pcb-assembly-capabilities)
- [JLCPCB Assembly FAQ](https://jlcpcb.com/help/article/pcb-assembly-faqs)
- [JLCPCB Controlled Impedance](https://jlcpcb.com/impedance)
- [EasyEDA Pro Design Rules](https://prodocs.easyeda.com/en/pcb/design-design-rule/)
- [EasyEDA Pro DRC](https://prodocs.easyeda.com/en/pcb/design-check-drc/)

Current official manufacturing requirements take precedence over generic fabrication suggestions, but never override immutable user constraints.
