
---
name: easyeda-pcb-review
description: Review, edit, place, route, and validate existing four-layer EasyEDA PCBs for JLCPCB fabrication and top-side Economic PCBA. Use for PCB layout optimization, CAN/RS-485 routing, silkscreen labeling, electrical checks, DRC/DFM verification, and manufacturing readiness where bottom-side parts are hand-soldered.
---

# EasyEDA PCB Layout and Manufacturing

## Non-negotiable constraints

1. **Edit the original project in place.** Save directly to existing EasyEDA files. Never create backup projects, copies, or alternative versions. Preserve unrelated user work.

2. **Never use Git in any form.** No Git commands, APIs, IDE integrations, MCP tools, or indirect Git operations. Never access `.git`, stage files, commit, stash, reset, restore, or revert. Leave AI edits as ordinary working-directory changes without touching the Git index. Do not use Git even to inspect changes.

3. **Preserve mechanical geometry.** Never change PCB outline, dimensions, cutouts, mounting holes, or fixed mechanical keep-outs. Never move, rotate, replace, or alter JST-GH connectors, their footprints, or pinouts.

4. **Preserve all bottom-side components.** Never add, remove, replace, move, rotate, or modify their footprints, pads, mask openings, or orientations. **L4 routing is editable:** tracks, vias, and copper pours may be added, deleted, or rerouted. Preserve access for the user's large soldering iron. Silkscreen text may be added or edited without altering fixed components.

5. **Preserve schematic connectivity.** Never change nets, pin assignments, component values, or electrical functions without explicit approval. Top-side component placement may be optimized unless locked. Do not add, remove, or replace components without approval.

6. **Fixed assembly workflow:** JLCPCB manufactures the four-layer PCB and performs top-side-only Economic PCBA. The user manually solders bottom-side components afterward. Never move bottom components or change the assembly service to solve a problem.

7. If an improvement conflicts with a hard constraint, do not make that change. Report the conflict. Never hide validation errors or claim an unverified check passed.

## PCB layer allocation

- **L1 Top:** SMD components, decoupling, protection, critical signals, and local power connections.
- **L2 Inner 1:** ground reference for both ground domains. Preserve schematic-defined separation/connections and valid signal return paths.
- **L3 Inner 2:** primarily power distribution; secondary signals where they do not compromise power or reference integrity.
- **L4 Bottom:** signal routing, switches, and manually assembled components. Tracks, vias, and copper pours are editable; components remain fixed.

## Workflow

1. **Inspect:** Read the actual schematic and PCB. Identify functional blocks, supply currents, ground domains, decoupling, protection, CANH/CANL, RS-485 A/B, and connector pinouts. Record fixed geometry for later comparison without creating backup files. Run available automated checks where supported.

2. **Optimize top placement:** Position decoupling capacitors immediately beside their IC supply pins with short power and ground-return loops. Place ESD/TVS protection close to connectors. Group regulators, CAN/RS-485 transceivers, termination, biasing, and associated components logically. Follow relevant datasheet layout guidance.

3. **Route by priority:** (a) decoupling and critical power loops; (b) protection paths; (c) CAN and RS-485 pairs together; (d) power distribution; (e) sensitive signals; (f) remaining signals and switches; (g) ground stitching and copper repours. Use L4 and vias as needed without moving bottom components.

4. **Maintain clean routing:** Prefer short, direct tracks, few vias, and appropriate spacing. No shorts, opens, unintended dead ends, disconnected vias, unnecessary stubs, or orphan copper. Preserve differential-pair polarity, geometry, and reference paths. Determine controlled impedance from actual requirements and stack-up, not merely from CAN/RS-485 termination resistance.

5. **Verify electrical sizing:** Check continuous/peak currents, copper thickness, inner/outer layers, voltage drop, temperature rise, via capacity, thermal spokes, and the narrowest trace/plane sections. Check isolation and voltage-related clearance. Unknown electrical loads must be reported as `UNVERIFIED`.

6. **Verify connectivity and layout:** Compare PCB connectivity with the schematic. Check unrouted nets, ground splits, differential routing, copper pours, solder-mask openings, fixed geometry, and manual soldering access. Execute ERC/DRC only through actually available tools; otherwise use the manual verification procedure.

7. **Verify JLCPCB compatibility:** Check current order-specific fabrication and Economic PCBA capabilities, stack-up, thickness, drills, clearances, masks, tooling, component eligibility, and availability. Factory BOM/CPL must include only top-side components selected for assembly. Maintain a separate bottom manual-assembly list. Validate component orientation and placement preview. Inspect Gerbers and drill exports when generated.

8. **Save in place:** Save validated modifications directly to the original project throughout the task. Do not use Git, create backups, or discard unrelated changes.

## Mandatory silkscreen labeling

- **Individual wire connectors:** Every pin/terminal of screw terminals, spring terminals, pluggable terminal blocks, and other manually wired connectors must have a clear, correct functional label (e.g. `24V`, `GND`, `CANH`, `CANL`). A connector name such as `J1` or `POWER` does not replace individual pin labels.
- **Compact connectors:** JST-GH and similarly small connectors are exempt from individual pin silkscreen labels when physical space makes them impractical. Their actual pinouts must still be verified.
- **Switches and controls:** Every user-operated switch, toggle, pushbutton, DIP switch, and jumper must have its actual function identified. Label selectable positions/states where applicable (e.g. `TERM ON/OFF`, `RUN/BOOT`). Each independently operated DIP switch must be identifiable. Externally wired switch contacts must have their individual electrical functions labeled.
- **Correctness:** Verify physical positions, ON/OFF direction, polarity, pin numbers, and signal names against the schematic, footprint, and datasheet. Never guess.
- **Readability:** Labels must be readable after assembly, meet selected JLCPCB silkscreen rules, and avoid pads, holes, and keep-outs. Never move fixed components to make room.

Missing or incorrect mandatory labels are **manufacturing release blockers**. Report physical-space conflicts instead of violating immutable constraints.

## Tool availability and manual verification

A skill defines procedures, not tool capabilities.

- Perform checks automatically only when suitable tools are actually available.
- Never claim to have executed a check that was not performed.
- If a check requires manual EasyEDA interaction, continue all independent work.
- Request user assistance only when the manual result is needed.
- Prefer grouping manual checks at the final manufacturing-review stage.
- Do not repeatedly interrupt routing to request manual checks.
- Evaluate user-provided reports, screenshots, or other available evidence.
- Mark unavailable mandatory checks as `UNVERIFIED` or `MANUAL ACTION REQUIRED`.
- Never mark an unexecuted or unverified check as `PASS`.
- If the user cannot perform a required check, document the limitation.
- Never attempt to bypass tool limitations by inventing results.

### ERC — User-assisted verification

ERC is a manual verification step unless the agent has an actual supported ERC execution tool.

1. Inspect schematic connectivity using available tools.
2. Perform independent electrical checks where possible.
3. Do not attempt unsupported ERC automation.
4. After relevant changes are complete, request that the user run ERC in EasyEDA.
5. Ask for the ERC results, including errors and warnings.
6. Review the results and identify required corrections.
7. Correct permitted issues and request another ERC run if necessary.
8. Mark ERC `PASS` only when reviewed evidence corresponds to the applicable schematic revision and no unresolved critical issues remain.
9. Otherwise report `FAIL`, `UNVERIFIED`, or `MANUAL ACTION REQUIRED`.

An existing valid ERC report may be reused when the schematic and relevant electrical connectivity have not changed.

PCB routing-only changes do not automatically require rerunning schematic ERC, but the final PCB still requires appropriate connectivity and DRC validation.

### DRC — Tool-dependent verification

- Run DRC directly only when supported by the available EasyEDA tools.
- Otherwise request a manual DRC run from the user after routing and copper repours are complete.
- Review all reported errors and warnings.
- Correct issues within the permitted editing constraints.
- Request a new DRC run after relevant corrections.
- Do not weaken DRC rules merely to obtain a pass.
- Do not report DRC as passed without reviewed results from the current PCB revision.

### Other tool-dependent checks

Apply the same approach to:

- Gerber and drill inspection.
- BOM/CPL verification.
- JLCPCB component availability.
- JLCPCB order and DFM checks.
- Assembly placement preview.
- Mechanical or 3D inspection.
- Controlled-impedance verification.

Perform these directly when supported. Otherwise request manual verification at the appropriate stage.

A missing tool must never be treated as a successful check.

## Pre-manufacturing checklist

Before declaring the PCB ready for manufacturing, read and complete [checklist.md](checklist.md).

Check every applicable item, including individual connector terminal labels, switch functions and states, electrical integrity, trace widths, DRC, mechanical constraints, JLCPCB manufacturing rules, and factory BOM/CPL.

For manual checks:

- Request user assistance when needed.
- Review supplied evidence.
- Record results accurately.
- Do not block unrelated PCB work while waiting.
- Never mark unverified checks as passed.

## Communication

Always communicate with the user and write all reports in Slovak.
Keep technical terms, component references, net names, and PCB labels in their appropriate original language.

## Required final report

Report concisely:

- **Changes:** Modified original files, components, nets, tracks, vias, pours, and silkscreen. Confirm no Git operations, staging, commits, stashes, or project backups were performed.
- **Automatic checks:** Checks actually executed by the agent, including results and evidence.
- **Manual checks:** Checks performed by the user, with reviewed results.
- **Pending checks:** Required manual actions or unavailable verification, marked `UNVERIFIED` or `MANUAL ACTION REQUIRED`.
- **Validation:** Fixed geometry, JST-GH, bottom components, manual solder access, connector pin labels, switch labels/states, connectivity, unrouted count, ERC/DRC, ground domains, CAN/RS-485, current capacity, and JLCPCB compatibility.
- **Issues:** Exact location, severity, evidence, and required corrective action.
- **Verdicts:** Bare PCB fabrication (`READY / NOT READY / UNVERIFIED`); top-only Economic PCBA (same); bottom manual-soldering access (`PASS / FAIL / UNVERIFIED`); fully assembled/tested product (`READY / NOT READY / UNVERIFIED`); overall order readiness.

**Never report READY solely because DRC passed.** All mandatory checks for the specific deliverable must be verified. Bottom components intended for later hand soldering are not, by themselves, an Economic PCBA blocker.
