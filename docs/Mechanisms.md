# Dock X: mechanisms list

Dock X is a 200 mm androgynous peripheral docking system derived from IDSS. It adds SPADEX-style slotted guide petals and a central propellant coupling, and is sized for smallsat servicers and clients (12U-class face, 100–500 kg).

The chaser carries the **active half**. The client carries the **passive half**.

**Where things live:**
- **Design parameters:** `design/dock200_design.json`, the single source of truth read by both the CAD and the sim.
- **Mission dynamics (CAD model):** `mujoco/dock200_mission_sim.py`, built by `mujoco/dock200_cad_model.py` from the CAD meshes and masses.
- **Optimiser model:** `mujoco/peripheral_model.py` (parametric, same design JSON).

## 1. Mechanism summary

| ID | Mechanism | Half | Type | Actuation | Sensing | Qty |
|---|---|---|---|---|---|---|
| M1 | Soft-Capture System (SCS): 6-DOF Stewart platform carrying the capture ring | Active | Active, compliant | 6 linear actuators (ACT1..6) | 6 in-line load cells, 6 position potentiometers, motor current | 1 |
| M2 | Slotted guide petals (3 per side, interleaved at 60°) | Both | Passive, structural | None | None | 3 + 3 |
| M3 | Guide pins, roll/shear key (3 per ring, at the other half's petal positions) | Both | Passive | None | None (seating confirmed by M4 roll gate) | 3 + 3 |
| M4 | Soft-capture latches: spring-closed, motor-released | Active | Passive capture, active release | 6 micro gearmotors with cams (M-L1..6) | 6 Hall switches for latch closed (H-L1..6) | 6 |
| M5 | Hard-capture hooks: gang-driven, with preload and seal | Active (hooks), passive (strikers) | Active | 1 gearmotor + linkage ring + 6 push-rods (M-H, R-H) | 6 Hall switches for hook closed, motor encoder | 6 + 6 |
| M6 | Propellant coupling: dry-break, axial | Active probe, passive receptacle | Active (probe drive) | Micro linear actuator, 10 mm (ACT-F) | P1/P2 pressure, F1 flow | 1 pair |
| M7 | Isolation valves: 2 in series on the active side, 1 on the passive side | Both | Active | Solenoid (V1, V2, V3) | Pressure decay | 3 |
| M8 | Electrical umbilical: pogo pins on concentric pads | Active pins, passive pads | Passive (preloaded by M5) | None | Continuity, CAN link | 3 + 3 rings |
| M9 | Contingency release: burn-wire on the hook linkage, ring push-off | Active | One-shot plus active | Nichrome burn-wire; SCS push-off | Hook Hall switches | 1 |

## 2. Mechanism details

Current values are the final optimum (final round, optimised on the CAD-built model) in `design/dock200_design.json`. Every CAD file, STEP file, render, the animation and both MuJoCo models were generated from it.

### M1: Soft-Capture System (6-DOF Stewart platform)
- **Function:**
  - Extends the ring 40 mm for capture.
  - Absorbs contact loads in 6 DOF.
  - Aligns the two vehicles.
  - Retracts 40 mm to bring the hard-capture faces together.
  - Pushes the client off at undocking.
- **Kinematics:**
  - Base joints: r 79 mm at 120k ± 12°.
  - Ring joints: r 75 mm at 120k ± 48°.
  - Joint-to-joint length: **60.4 → 90.6 mm (≥ 30.2 mm stroke)**.
- **Optimised impedance** (legs in closed loop on the load cells):

  | Axis | Stiffness | Damping |
  |---|---|---|
  | Lateral | 30.0 N/m | 13.1 N·s/m |
  | Tilt | 0.55 N·m/rad | 0.63 N·m·s/rad |
  | Axial | 332.0 N/m | 190.5 N·s/m |

- **Stiffening after soft capture:** the roll axis stiffens 15× immediately, because the pins (M3) now carry roll. Lateral and tilt stiffen 15× during retraction to align the halves.
- **Failure modes:**
  - **Leg jam:** degraded posture; hard capture still works if the leg jams below 5 mm of extension.
  - **Load-cell failure:** fall back to motor-current impedance (DRV8874 IPROPI current mirror).

### M2: Slotted guide petals
- **Geometry:**
  - Conical sector, **38.6 mm tall, 14.4° inward lean, 44.8° span**, 3 mm thick.
  - Petal tips of the other half reach in to r 56.0 mm.
- **Slot** (SPADEX-style), with each petal forming two fingers:
  - 5.0 mm parallel section for the Ø4 mm pin (0.5 mm a side, sliding fit).
  - **V entry 32.5 mm wide** over the top 58 % of the petal.
  - Seat 1.5–6.5 mm above the root.
  - **Snap detent** narrows the slot to 3.8 mm just above the seat. The fingers flex about 0.1 mm a side as the pin passes, so the seated pin resists backing out.
- **Rules:**
  - The constant angular span prevents tip-to-tip clashes.
  - The fingers stay ≥ 4 mm wide at the tip.
  - The petal tips keep ≥ 4 mm clear of the pedestal (r 42 mm).
- **Keep-out:** the conical shell swept by the other half's petals, plus 3 mm (r 53.0–69.5 mm, depth 41.6 mm). The CAD check enforces it.

### M3: Guide pins (roll/shear key)
- **Placement:** Ø4 mm hardened-steel pins, 3 per ring, on the inner face 4 mm below the ring top. They sit midway between that ring's own petals, which is where the other half's slotted petals arrive.
- **Reach:** the pin tip reaches r 55.7 mm and first meets the other petal at 88 % of its height (`pin_engage` 0.88), inside the V, which funnels it into the slot.
- **Security result** (sim, 0.1 N·m roll + 1 N lateral "stuck thruster" for 5 s after soft capture):

  Final validation, 72 thrusters-off cases (0–25 mm × 0/2/4° × 5–20 mm/s), each with the disturbance and the 1.5° hook gate:

  | | Hard capture | Roll slip (mean / max) | Peak load (mean / max) |
  |---|---|---|---|
  | Plain petals (same design) | 9 / 72 | 16.4° / 17.9° | 17.6 / 71.1 N |
  | **Slots + pins (final design, parametric model)** | **44 / 72** | **0.62° / 0.81°** | 8.7 / 41.6 N |
  | **Slots + pins (final design, CAD-built mission model)** | **44 / 72** | **0.65° / 0.82°** | 5.1 / 22.8 N |
  | *Previous design (round 4), CAD-built model, for reference* | *44 / 72* | *0.96° / 1.35°* | *2.8 / 20.3 N* |

  Without the slots the soft capture still happens (42/72), but the roll slip is far beyond the 1.5° hook gate, so the hooks can't close.
  Compared with round 4, the final design keeps the same capture rate. It locks roll tighter (worst slip 1.35° → 0.82°, now well inside the 1.5° hook gate) but carries higher contact loads because its axial drive is stiffer.
- **Precision:** in the nominal GNC docking the latches close 0.2–0.3 mm off-centre (5 noise seeds, all successful, peak load 12.5–12.7 N; round 4: 0.6–0.7 mm, 6.7–7.4 N).
- **Clocking:** the pins also fix roll to ±0.5 mm at r 62 mm (about ±0.5°), well inside the 1.5° hook gate.

### M4: Soft-capture latches (×6, every 60°)
- **Closing:** a spring-loaded lip snaps over the other ring's back face, with no power needed.
- **Release:** a micro gearmotor (1000:1) turns a cam to open the latch.
- **Redundancy:** **6 latches, so the dock still holds with any 3 failed** (was 3).
- **Capture tolerance:** 10 mm lateral, 2° tilt, 4 mm axial.
- **Sensing:** a Hall switch per latch.

### M5: Hard-capture hooks (×6 at 30° + 60k) and strikers
- **Drive:** one 12 mm gearmotor (298:1) drives all 6 hooks through a linkage ring outside the wall.
- **Preload:** compresses the face seal (groove at r 92–94 mm) and seats the pogo pins (M8).
- **Roll gate:** the hooks close only if roll error is < 1.5° (they'd miss the strikers otherwise). The pins (M3) guarantee this.
- **Strikers:** at r 100–105 mm, with 1 mm finger clearance.
- **Contingency:** burn-wire release (M9).

### M6–M9
- **M6, propellant coupling:** a dry-break probe on a 10 mm drive, moving from −4 mm to +6 mm.
  - **Alignment:** set by hard capture, ±0.5 mm.
  - **Sequence:** engage → leak check (P1/P2) → open valves → transfer (F1) → close → purge → retract.
- **M7, isolation valves:** two in series on the active side and one on the passive side, so no single valve failure can leak.
- **M8, electrical umbilical:** three pogo pins (at r 22, 28 and 34 mm) on three concentric pad rings, so it mates at any capture clocking.
- **M9, contingency release:** a burn-wire releases the hooks, then the SCS pushes the client off. If the SCS has failed, the chaser backs away on its thrusters.

## 3. Electronics and fluid hardware placed in the CAD

Full list, power budget, MCU I/O and harness pin-outs: [Electronics.md](Electronics.md).

| Ref | Item | Qty | Location |
|---|---|---|---|
| A1 | Power board: TPS26630 input eFuse, TPS54560 + 2× TPS62133 bucks, 4× TPS25982 eFuse, INA226, TPS3823 | 1 | Pedestal stack, top |
| A2 | Controller: STM32H743, 2× TCAN1042, ISO3082, 2× TCA6416A I/O expanders, ICM-42688-P IMU, FRAM, microSD | 1 | Pedestal stack |
| A3 | Motor drivers: 7× DRV8874 (6 legs + hook drive), 3× DRV8833 (6 latch motors) | 1 | Pedestal stack |
| A4 | Fluid I/O: 4× DRV8876, 3× ADS1220 (load cells), MAX31865, AL8860 | 1 | Pedestal stack, bottom |
| V1, V2 / V3 | Lee LHDA-series isolation valves | 2 / 1 | Pedestal lower bay |
| P1 / P2 | Pressure transducers, 0–20 bar | 1 / 1 | Pedestal lower bay |
| F1 | Sensirion SLF3S-1300F flow sensor | 1 | Active pedestal bay |
| QD-M / QD-F + ACT-F | Dry-break coupling halves + 10 mm drive | 1 / 1 + 1 | Pedestal axis |
| ACT1..6, LC1..6, BJ1..12 | Leg actuators (60→91 mm), 50 N load cells, ball joints | 6 / 6 / 12 | Stewart legs |
| M-L1..6, H-L1..6 | Latch gearmotors + Hall switches | 6 + 6 | Under the capture ring |
| M-H, R-H, H-H1..6 | Hook gearmotor, linkage ring, Hall switches | 1 + 1 + 6 | Outside the wall |
| CAM1, LED1,2 | OV9281 camera + 850 nm illuminators | 1 + 2 | Outboard, 45° |
| TOF1..3 | VL53L5CX multizone ToF | 3 | Outboard, 135°/225°/315° |
| POGO | Spring pogo pins | 3 | Active pedestal top |
| J1 / J2 | Micro-D 31-pin bulkhead | 1 / 1 | Through the flange at 240° |
| B1 | Target controller: STM32G474, 2× CAN FD, valve driver, ADC, LED driver, bucks | 1 | Passive pedestal |
| FID1..4, MAG-L1..6 | IR LED fiducials (asymmetric), latch Hall magnets in the target ring | 4 / 6 | Passive outboard, ring |
| MAG-H1..6, BW1, RT1 | Hook Hall magnets (in the hook fingers), burn-wire release, PT1000 line RTD | 6 / 1 / 1 | Active hooks, linkage, fluid bay |

## 4. Optimisation record

| Round | What was searched | Test set | Result |
|---|---|---|---|
| 1 | Petal height, lean and span; SCS lateral, tilt and axial stiffness and damping | 36 thrusters-off cases (offset 0–30 mm × tilt 0–5° × 5–20 mm/s) | P(hard capture) **33 % → 56 %**; mean peak load **41 → 15 N** |
| 2 | + slot V width, V length, pin reach; security score (roll slip under disturbance, 1.5° hook gate) | Same 36 cases, each with a stuck-thruster disturbance | V 31 mm over 60 %, pin engage 0.80; on the harder round-3 set: score 0.324, P(hard) 47 % |
| 3 | Evolution-strategy refinement around the round-2 leaders | 90 cases (offset to 32 mm, 2 noise seeds), all with disturbance | No improvement: converged |
| Fix | A staircase artifact in the modelled V-slot caused rebounds (nominal seed 4 failed). Replaced it with recessed plates plus smooth capsule rails | | All nominal seeds succeed |
| 4 | Evolution-strategy refinement on the corrected model | Same 90 cases | Score **0.337 → 0.361**: P(hard) **53 %**, mean slip 0.83°, mean peak 7.9 N |
| Final | Same refinement, evaluated on the **CAD-built mission model** (CAD masses and inertias, hook drive, probe); instability guard added (0 unstable cases) | Same 90 cases | The round-4 leaders re-scored 0.360–0.364 on the CAD model. Two generations reached **0.386**: P(hard) **53 %** (was 51 %), mean slip 0.59°, mean peak 5.3 N (was 7.1 N). **This is the final design.** |

**Structure mass:**

| Part (per half) | Change | Before | After |
|---|---|---|---|
| Structure | Bolt ring + 3 mm web with 5 lightening holes; 4 mm hard-capture face; 2 mm wall | 1,037 g | 584 g |
| Capture ring (with pins, slotted petals) | Underside channel, pads at joints; final petals | 171 g | 116–119 g |
| **Machined parts, both halves** | | **2.83 kg** | **1.82 kg (−36 %)** |
| Purchased parts (BOM) | | | 0.73 kg |

All interference, keep-out and slot-seating checks pass on the current design. With the slot, the pin–petal overlap is 0 mm³.

**Mass in the MuJoCo mission model** (`dock200_cad_model.py`, CAD volume × density plus the purchased-part BOM, inertia integrated from the meshes):

| Moving part | Mass |
|---|---|
| Active half, static (structure, pedestal, avionics, fluid bay, hooks, sensors, 70 % of the legs) | 1.206 kg |
| Capture ring + 6 latches (+ 30 % of the legs) | 0.256 kg |
| Hook gang-drive ring | 0.030 kg |
| Fuel probe (male dry-break half) | 0.060 kg |
| **Active half, total** | **1.552 kg** |
| **Passive half, total** | **0.988 kg** |

The latest model run gives 1.561 kg and 0.992 kg.

In the mission sim the Stewart legs run 61.2–91.4 mm, within 1 mm of the CAD actuator's 60.4–90.6 mm.

## 5. Open items
- Latch, hook and detent spring rates; cam profiles; finger stiffness for the 0.1 mm detent snap (FE).
- Replace the placeholder envelopes with vendor STEP models, then re-run the interference check.
- Leg actuator: confirm a part with 60/91 mm joint-to-joint length, or grow `leg_base_R` or the housing height.
- Structural FE of the 3 mm web, 4 mm hard-capture face and slotted petal roots under hook preload and pin loads.
- Thermal: heaters on the coupling, valves and lines.
