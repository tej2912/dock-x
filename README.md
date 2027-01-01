<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/banner-dark.svg">
  <img src="assets/banner-light.svg" alt="Dock X" width="100%">
</picture>

# Dock X

A smallsat **servicer** carrying the active half of Dock X (a 200 mm IDSS-derived dock) launches, tracks and rendezvouses with a **client** smallsat carrying the passive half, docks, and refuels it. IDSS and SPADEX are flown through the same pipeline as baselines.

Some scripts and data files still use the old name, `dock200`, because the simulations look for it.

<p align="center"><img src="screenshots/docking_sequence.gif" width="640" alt="Docking sequence animation"></p>

<table>
<tr>
<td width="50%"><img src="screenshots/mated.png" alt="Docked, in SolidWorks"><br>Docked, in SolidWorks</td>
<td width="50%"><img src="screenshots/active_half.png" alt="Active half"><br>Active half</td>
</tr>
<tr>
<td width="50%"><img src="screenshots/passive_half.png" alt="Passive half"><br>Passive half</td>
<td width="50%"><img src="screenshots/active_inside.png" alt="Active half with the housing hidden"><br>Active half with the housing hidden</td>
</tr>
<tr>
<td width="50%"><img src="screenshots/servicer.png" alt="Servicer satellite"><br>Servicer satellite</td>
<td width="50%"><img src="screenshots/client.png" alt="Client satellite"><br>Client satellite</td>
</tr>
<tr>
<td width="50%"><img src="fea/results/S1_petal_tip_stress.png" alt="Petal tip stress study"><br>Petal tip stress study</td>
<td width="50%"><img src="gmat/output/DOCK200_mission_graphs.png" alt="GMAT mission results"><br>GMAT mission results</td>
</tr>
</table>

**Contents:** [GMAT](#1-gmat) | [MuJoCo mission](#2-mujoco-mission-on-the-cad-model) | [Baselines](#3-mujoco-baselines) | [CAD](#4-cad-dock-x-200-mm-idss-derived-dock-with-fuel-coupling) | [Optimiser](#5-optimiser-and-validation-tools-parametric-dock-x-model) | [Notes](#notes-and-simplifications)

| Stage | Tool | Mission | Baselines |
|---|---|---|---|
| Launch injection, LEOP, tracking (ISTRAC + Svalbard contact windows), plane match, phasing, transfer, V-bar hold points, hand-over | GMAT | `gmat/DOCK200_Mission.script` | `gmat/baselines/IDSS_Baseline.script`, `gmat/baselines/SPADEX_Baseline.script` |
| Hand-over: relative state + masses | GMAT → MuJoCo | `DOCK200_Handover.txt` (10 m) | `IDSS_Handover.txt` (20 m), `SPADEX_Handover.txt` (15 m) |
| Final approach, contact, soft + hard capture, refuelling, undocking | MuJoCo | `mujoco/dock200_mission_sim.py` on the **CAD model** (`mujoco/dock200_cad_model.py`) | `mujoco/baseline_sim.py` (parametric IDSS / SPADEX docks) |
| Comparison | MuJoCo | `mujoco/compare_baselines.py` | |

**Run everything in one go.** GMAT runs headless through its Python API, then all the MuJoCo runs and the comparison follow:
```powershell
python run_all.py
```
To also render the mission video:
```powershell
python run_all.py --video
```
- Use `--skip-gmat` to reuse `gmat/output/`, for example after running the scripts in the GMAT GUI.
- A full run takes about 10 minutes.
- The GMAT API needs Python 3.9 (GMAT R2022a).

## 1. GMAT

### Mission: `gmat/DOCK200_Mission.script`

| Phase | What happens |
|---|---|
| 1. Injection + LEOP | PSLV-class rideshare drop-off 30 km below the client (500 km, 97.4° SSO), 5° behind it, with a 0.01° plane dispersion. One orbit of checkout follows. GMAT has no ascent model, so the run starts at injection |
| 2a. Plane match | A normal burn at the client-plane crossing (`ClientLVLH.Z = 0`) nulls the out-of-plane rate |
| 2b. Phasing | The lower orbit catches up. Phasing ends when the in-track lead equals the Hohmann-like advance: 5 km + (3π/4)·Δh |
| 3. Transfer | Targeted in-plane two-impulse transfer to the 5 km V-bar hold |
| 4. Rendezvous | V-bar hold points behind the client: 5 km → 1 km → 250 m → 50 m → **10 m hand-over** |
| 5. Hand-over | `DOCK200_Handover.txt`: MJD, LVLH position and velocity, servicer and client masses, both tank levels |
| 6. Docked | The two are co-located for the 1 h transfer. 12 kg moves from `SvcXferTank` to `ClientTank`, then the servicer undocks |
| 7. Client test burn | 2 m/s orbit raise on the delivered propellant |

**Masses** match the MuJoCo CAD model:
- **Servicer:** 150 kg dry (dock included), 20 kg of its own propellant, and 15 kg carried for the client.
- **Client:** 120 kg dry plus 2 kg of propellant.

**Verified run:**
- All 11 targeters converge.
- 8.9 h from injection to hand-over.
- The servicer uses 1.98 kg of propellant (about 22 m/s).
- The client tank goes from 2 to 14 kg.

**Outputs:**
- `DOCK200_Handover.txt`.
- `DOCK200_RelNav.txt`: LVLH relative state and altitudes for the whole run.
- `DOCK200_Servicer_Contacts.txt` and `DOCK200_Client_Contacts.txt`: ground-station windows.
- `DOCK200_MissionSummary.txt`: masses and tank levels at injection, at hand-over, after the transfer and after the client burn.

### Baselines: `gmat/baselines/`

| Baseline | Profile | Hand-over |
|---|---|---|
| **IDSS**: Crew-Dragon-class vehicle → ISS IDA-2 | 210 km insertion, phasing to the Hohmann lead angle, transfer to a co-elliptic orbit 2.5 km below the ISS, plane match, Dragon-style waypoints (A; WP0 400 m below; WP1 220 m ahead; WP2 20 m ahead) | `IDSS_Handover.txt`, 20 m on +V-bar |
| **SPADEX**: SDX01 → SDX02 (ISRO) | Joint injection at 475 km / 55°, SDX02 drift impulse, drift arrest at 20 km, hold points at 5 km, 1.5 km, 500 m, 225 m and 15 m | `SPADEX_Handover.txt`, 15 m on −V-bar |

- **Why they were rewritten:** the old files put several statements on one line, and GMAT's interpreter rejects that.
- **Result:** IDSS now converges 10/10 and SPADEX 11/11.

### Graphs
**In the GMAT GUI** (mission script; the baselines have the same set minus close range):
- **RelMotionPlot:** R-bar vs V-bar from the transfer to the hand-over.
- **CloseRangePlot:** the last 5 km.
- **CrossTrackPlot:** out-of-plane offset, showing the plane match.
- **RelPosTimePlot / RelVelTimePlot:** LVLH components against time. Steps in the velocity are burns.
- **AltitudePlot.**
- **PropellantPlot:** every tank, including the 12 kg transfer.

The plots use `SolverIterations = Current`, so they show the converged transfer arcs that are flown inside the targeters. Phasing and the post-undock drift are left out of the relative plots but are kept in `*_RelNav.txt`.

**From the reports:**
```powershell
python gmat\plot_gmat.py
```
This writes `gmat/output/<NAME>_mission_graphs.png` for the mission and both baselines, with nine panels:
- range to target (log scale) with the hold points marked;
- approach trajectory;
- close range in metres;
- out-of-plane offset;
- altitudes;
- relative speed;
- propellant per tank;
- Δv per manoeuvre, computed from the propulsion-tank drops;
- ground-station contact windows.

`run_all.py` runs it automatically. For outputs from a GUI run, add `--out B:\GMAT\output`.

### Running GMAT
- **Headless:**
  ```powershell
  python gmat\run_gmat.py
  ```
  - Runs all three scripts and writes to `gmat/output/`, which the MuJoCo sims read by default.
  - Reports converged and not-converged targeters for each script.
  - Use `--gmat <folder>` for another GMAT install.
- **GUI:**
  1. **File → Open** the script, then press **Run**. Outputs go to `B:\GMAT\output\`.
  2. Copy the `*_Handover.txt` files to `gmat\output\`, or pass `--handover` to the sims.
- **Check convergence after every run:** search the log for `did NOT converge`. GMAT keeps running after a targeter fails, and every burn after that point is invalid.

## 2. MuJoCo: mission on the CAD model

Install the dependencies:
```powershell
pip install mujoco numpy matplotlib pillow
```
Watch the mission in the viewer:
```powershell
cd mujoco; python dock200_mission_sim.py --viewer --speed 5
```
Render the video and plots:
```powershell
cd mujoco; python dock200_mission_sim.py --video --plot
```
Start from a hand-over from a GUI run of GMAT:
```powershell
cd mujoco; python dock200_mission_sim.py --handover "B:\GMAT\output\DOCK200_Handover.txt"
```

**What comes from the CAD** (`dock200_cad_model.py`):
- **Visuals:** one simplified shape per part of both halves, including the avionics stack, fluid bays, harness, sensors and fiducials.
- **Mass:**
  - Each mesh gets its CAD mass. Purchased BOM parts are lumped on the mesh they sit in.
  - MuJoCo integrates the inertia from the mesh volumes.
  - The active half weighs 1.561 kg (the capture ring with latches is 261 g). The passive half weighs 0.992 kg.
  - The bus masses are reduced by the dock mass, so the GMAT dry masses still hold.
- **Kinematics:**
  - The capture ring sits on the 6-DOF compliant Stewart mount.
  - The 6 legs run between the CAD ball-joint centres. Their lengths are checked against the CAD actuator's 60.4–90.6 mm, with 1 mm of tolerance (the mission peaks at 91.5 mm).
  - The hook gang-drive ring is a hinge; it turns 8° to close the 6 hooks.
  - The fuel probe is a 10 mm slide.
- **Collision:**
  - Generated from the same `design/dock200_design.json` that the CAD uses: capture rings, slotted petals (V entry plus smooth rails) and guide pins.
  - The concave CAD meshes can't be used directly as contact geometry, because MuJoCo only collides convex hulls.

**Sequence:**
- **Approach:** HOLD_ACQUIRE → APPROACH (capture ring stowed) → GATE (2 m: the ring extends 40 mm on the Stewart platform; final approach waits for it) → FINAL (10 mm/s; the fuel probe extends 10 mm once the client is within 0.30 m, set with `--probe-at`) → CONTACT (thrusters off).
- **Old behaviour:** `--ring-always-out` keeps the ring extended from the start, and `--probe-at 0` extends the fuel probe only after hard capture.
- **Capture:** SOFT_CAPTURE (6 latches) → RETRACT (1.5° roll gate) → HARD_CAPTURE (hook drive closes).
- **Mated:** probe engages → leak check → 12 kg transfer → purge → probe retracts → hooks open.
- **Departure:** UNDOCK (ring push-off, then the ring stows once 0.5 m clear) → DONE (5 m).

The latches and hooks turn green in the viewer when they close.

**Verified:**
- **Nominal docking:** 6 of 6 noise seeds succeed with no retries.
  - First contact is at 9.9 mm/s, about 3 mm off-centre.
  - The latches close 0.2–0.3 mm off-centre.
  - Peak ring load is 12.5–12.7 N.
  - Soft capture at 549.4 s, hard capture at 576.2 s; 12 kg transferred; 0.014 kg RCS propellant.
  - Fuel probe / receptacle misalignment at hard capture is 0.24 mm, inside the 0.3 mm socket clearance.
- **Capture envelope:** on the 72-case stuck-thruster test, the CAD model reaches 44/72 hard captures, the same as the optimised parametric model. To re-run it:
  ```powershell
  cd mujoco; python validate_dock200.py --cad
  ```

**Outputs** (`mujoco/output/mission/`):
- `docking_log.csv`, which also logs hook angle, probe stroke and the 6 leg lengths.
- `docking_events.txt`.
- `docking_plots.png`.
- `DOCK200_mission.mp4`: a time-lapse that slows down around contact.

## 3. MuJoCo: baselines

IDSS in the viewer:
```powershell
cd mujoco; python baseline_sim.py --system idss --viewer --speed 10
```
SPADEX in the viewer:
```powershell
cd mujoco; python baseline_sim.py --system spadex --viewer --speed 20
```
All three, with the comparison table:
```powershell
cd mujoco; python compare_baselines.py
```

- **Same framework as the mission:** the baselines use the same GNC, rel-nav Kalman filter, Clohessy-Wiltshire dynamics and state machine.
- **What differs:** only the dock and vehicle models. Ring and petal sizes, SCS stiffness and damping, and masses are engineering estimates from public information.
- **Comparison outputs:** `compare_baselines.py` runs all three from their GMAT hand-overs and writes `output/comparison/baseline_comparison.{md,csv,png}`.

| Metric | Dock X mission (CAD) | IDSS | SPADEX |
|---|---|---|---|
| Closing speed at contact | 9.9 mm/s | 79 mm/s | 9.8 mm/s |
| Lateral misalignment at contact | 3.1 mm | 24.8 mm | 5.0 mm |
| Peak interface force | 12.7 N | 2,478 N | 14.9 N |
| Peak force per tonne of chaser | 69 N/t | 200 N/t | 68 N/t |
| First contact → capture | 0.8 s | 0.2 s | 19.7 s |
| Final-approach RCS propellant | 0.014 kg | 3.39 kg | 0.028 kg |
| Propellant transferred | 12.0 kg | none | none |

The IDSS capture envelope is the nominal IDD envelope. For SPADEX and Dock X the envelopes are assumed design targets.

## 4. CAD: Dock X (200 mm IDSS-derived dock with fuel coupling)

The real CAD is not included. The meshes here are simple tubes and blocks. Each has the mass, centre of mass and inertia of the real part, so the simulation gives the same results, but they do not show the real geometry. The screenshots, video and FEA images show the real design.

| File | Contents |
|---|---|
| `cad/out/stl/` | Simplified shapes that the MuJoCo mission model loads |
| `cad/out/dock200_summary.json` | Masses, Stewart leg requirement (60.4 to 90.6 mm joint to joint) and keep-out zone |
| `screenshots/` | SolidWorks screenshots |

**Main dimensions:**
- **Hard-capture ring:** Ø200 mm, with 6 hooks and 6 strikers.
- **Mounting flange:** Ø216 mm with 8 × M4 holes, which fits a 12U face.
- **Overall height:** 60 mm per half.
- **Soft-capture ring:**
  - Ø160 mm, with 3 slotted conical petals interleaved at 60°.
  - Each petal spans 44.8°, is 38.6 mm tall and leans 14.4° inward.
  - These are the final optimum values, from `design/dock200_design.json`.
- **Stewart platform:** 6 legs sized for NEMA-8 captive linear steppers, with 40 mm of extension.
- **Centre:** the fuel coupling (Ø24 mm body, Ø8 mm probe) on the axis, surrounded by 3 concentric contact-pad rings that the pogo pins land on.

Because the coupling and pads are concentric, the electrical and fluid connections mate at any of the three possible roll positions. In the mated pose no two parts overlap.

**Electronics and mechanisms in the CAD**:
- **Hollow central pedestal:** holds a 4-board avionics stack (power, controller with IMU, motor drivers, fluid I/O with ADCs). Below it is a fluid bay with valves, pressure transducer, flow sensor and tubing.
- **Latch gearmotors:** sit under the capture ring.
- **Hook gang drive:** one motor and a linkage ring outside the wall.
- **Stewart legs:** in-line load cells on each leg.
- **Outboard sensors:** camera, IR LEDs and 3 ToF sensors at the 12U-face diagonals.
- **Passive half:** asymmetric IR fiducials, plus Micro-D harness connectors and fluid ports through each flange.

**Mechanisms document:** `docs/Mechanisms.md` lists the mechanisms, the placed electronics, the optimisation record and the validation results.

**Mass:** after lightening, the machined parts total 1.82 kg for both halves (was 2.83 kg). Purchased parts add 0.73 kg.

**Slotted petals and guide pins (SPADEX-style):**
- Each petal has a central slot: a V entry at the tip, then a 5 mm parallel section, ending in a snap detent at the seat.
- Each ring carries 3 Ø4 mm pins that ride down the other half's slots. They lock roll and shear after soft capture.
- There are 6 soft-capture latches, so the dock still holds with any 3 failed.

**Materials in SolidWorks:**

| Material | Parts |
|---|---|
| 6061-T6 | structure, pedestals, posts, hook-drive ring, standoffs, actuator bodies |
| 7075-T6 | capture rings (petals) |
| Ti-6Al-4V | hooks, strikers, latches |
| AISI 316 | dry-break coupling, fuel probe, receptacle, fluid bay, actuator rods |
| Chrome stainless steel | ball joints |
| PBT | Hall-switch housings |
| PTFE | harness |
| PC | IR fiducials |

**Design values:** `design/dock200_design.json` holds the optimised petal, slot and compliance values. `mujoco/peripheral_model.py` and `mujoco/dock200_cad_model.py` read it. To load an optimiser result into it:
```powershell
python design\apply_design.py --from mujoco\output\dock200\optimisation_r4.json
```

**FEA:** `fea/run_studies.py` runs ten static load cases in SOLIDWORKS Simulation. Results are in `fea/FEA_Results.md`. Re-running them needs the SolidWorks part files.

## 5. Optimiser and validation tools (parametric Dock X model)

`mujoco/peripheral_model.py` builds a fast parametric Dock X (no meshes) from the same design JSON. The optimiser and the envelope sweeps use it.

**Envelope sweep:**
```powershell
cd mujoco; python capture_envelope.py --system dock200
```

**Optimiser:**
- `optimize_dock200.py` runs rounds 1–2.
- `optimize_dock200_r3.py` runs the evolution-strategy refinement (rounds 3–4).
- The record is in `docs/Mechanisms.md`.

**Final validation:**
```powershell
cd mujoco; python validate_dock200.py
```
- Compares slotted and plain petals on 72 cases with a stuck-thruster disturbance: slotted 44/72 hard captures, plain 9/72.
- Runs 5 nominal seeds.
- `--cad` runs the same envelope on the CAD mission model.

## Notes and simplifications
- Orbits, masses and tank sizes are representative, not flight data. The client and servicer are generic smallsats.
- In GMAT, docking is represented by co-locating the two spacecraft. The contact physics runs only in MuJoCo.
- The MuJoCo world frame is the target's LVLH frame (x = R-bar, y = V-bar, z = H-bar). That is the same frame as GMAT's `ClientLVLH`, `ISSLVLH` and `SDX02LVLH`.
- The legacy GSAT-10 probe/drogue case (`mujoco/docking_sim.py`) still runs:
  ```powershell
  cd mujoco; python compare_baselines.py --include-gsat
  ```
