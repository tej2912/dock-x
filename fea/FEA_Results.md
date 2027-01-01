# Dock X: linear static FEA (SOLIDWORKS Simulation)

Ten load cases, each a linear static study in SOLIDWORKS Simulation 2027 (solid mesh, high-quality quadratic tetrahedra, FFEPlus/automatic solver). The studies live in copies of the parts in `fea/models/*_FEA.SLDPRT` (the CAD originals are untouched) and are rebuilt by `fea/run_studies.py`.

This is a first-pass check: linear elastic, small displacement, rigid fixtures, loads that do not move. Contact, bolt preload, fatigue, vibration and buckling are not modelled.

## Results

| Case | Part (material) | Load | Peak von Mises (MPa) | Yield (MPa) | FoS | Max displacement (mm) | Mesh (nodes) |
|---|---|---|---|---|---|---|---|
| **S1** Capture contact: radial load on one petal tip | capture_ring_passive (7075-T6 (SN)) | 71.1 N radially outward on both finger tips of the 180 deg petal | 123.8 | 505 | **4.1** | 0.5005 | 1.0 mm (392,186) |
| **S2** Roll keying: tangential load on one guide pin | capture_ring_passive (7075-T6 (SN)) | 71.1 N tangential on the 0 deg guide pin (whole roll/lateral load on one pin) | 86.8 | 505 | **5.8** | 0.0423 | 1.0 mm (392,186) |
| **S3** Roll keying: pin bearing on the petal slot | capture_ring_passive (7075-T6 (SN)) | 71.1 N on one side of the slot seat of the 180 deg petal | 9.8 | 505 | **51.6** | 0.0024 | 1.0 mm (392,186) |
| **S4** Hard capture: hook under preload | hook (Ti-6Al-4V STA (SS)) | 100.0 N on the hook lip (preload per hook) | 43.5 | 827 | **19.0** | 0.0126 | 0.6 mm (105,442) |
| **S5** Hard capture: striker under preload | striker (Ti-6Al-4V STA (SS)) | 100.0 N from the hook lip | 8.1 | 827 | **102.3** | 0.0002 | 0.5 mm (25,433) |
| **S6** Hard capture: face and 3 mm web under full preload | structure_passive (6061-T6 (SS)) | 600 N on the hard-capture face, reacted at the bolts | 18.9 | 275 | **14.6** | 0.0207 | 2.5 mm (168,467) |
| **S7** Push-off / retraction: active ring at the leg load-cell limit | capture_ring_active (7075-T6 (SN)) | 300 N axial on the ring face (6 legs x 50 N) | 34.1 | 505 | **14.8** | 0.0718 | 1.2 mm (257,168) |
| **S8** Soft capture: latch lip holding the other ring | latch (Ti-6Al-4V STA (SS)) | 71.1 N on the latch lip (whole separation load on one latch) | 35.8 | 827 | **23.1** | 0.0141 | 0.6 mm (57,109) |
| **S9** Launch: 20 g axial | structure_active (6061-T6 (SS)) | 20 g on the structure + 190 N from the carried 0.97 kg on the web | 15.1 | 275 | **18.2** | 0.0710 | 2.5 mm (168,381) |
| **S10** Launch: 20 g lateral | structure_active (6061-T6 (SS)) | 20 g on the structure + 190 N lateral from the carried mass | 1.8 | 275 | **149.8** | 0.0005 | 2.5 mm (168,381) |

FoS = yield / peak nodal von Mises. Because the model is linear, the load that would just reach yield is FoS × the applied load.

## Load cases and assumptions

- **S1_petal_tip**: Capture contact: radial load on one petal tip. Fixed: ring underside (seat on the structure). Load: 71.1 N radially outward on both finger tips of the 180 deg petal.
- **S2_pin_shear**: Roll keying: tangential load on one guide pin. Fixed: ring underside. Load: 71.1 N tangential on the 0 deg guide pin (whole roll/lateral load on one pin).
- **S3_slot_bearing**: Roll keying: pin bearing on the petal slot. Fixed: ring underside. Load: 71.1 N on one side of the slot seat of the 180 deg petal.
- **S4_hook_preload**: Hard capture: hook under preload. Fixed: hook shank base and inner face. Load: 100.0 N on the hook lip (preload per hook).
- **S5_striker_preload**: Hard capture: striker under preload. Fixed: striker face on the structure wall. Load: 100.0 N from the hook lip.
- **S6_structure_preload**: Hard capture: face and 3 mm web under full preload. Fixed: 8 bolt holes in the flange. Load: 600 N on the hard-capture face, reacted at the bolts.
- **S7_ring_pushoff**: Push-off / retraction: active ring at the leg load-cell limit. Fixed: three leg-joint pads. Load: 300 N axial on the ring face (6 legs x 50 N).
- **S8_latch_hold**: Soft capture: latch lip holding the other ring. Fixed: latch base and back face. Load: 71.1 N on the latch lip (whole separation load on one latch).
- **S9_launch_axial**: Launch: 20 g axial. Fixed: 8 bolt holes in the flange. Load: 20 g on the structure + 190 N from the carried 0.97 kg on the web.
- **S10_launch_lateral**: Launch: 20 g lateral. Fixed: 8 bolt holes in the flange. Load: 20 g on the structure + 190 N lateral from the carried mass.

- **Contact loads (S1, S2, S3, S8):** 71.1 N, the worst single contact peak in the 72-case validation (plain petals). It is applied to one feature at a time. The final design's CAD-model maximum is 22.8 N, so the real margin is about 3× higher than shown.
- **Hook preload (S4, S5, S6):** 100 N per hook (600 N total) is an **assumed** value. It is sized to compress the face seal (groove r 92–94 mm, about 584 mm long) and seat the pogo pins. The design files do not yet define it.
- **Push-off (S7):** 300 N, the six leg load cells at their 50 N rating. The simulated undock push-off is only 12.7 N.
- **Launch (S9, S10):** **assumed** 20 g quasi-static, applied once axially and once laterally. It acts on the structure's own mass plus the 0.97 kg it carries (pedestal, avionics, fluid bay, legs, ring), applied as a load on the web.
- **Materials** come from the SOLIDWORKS library:
  - 7075-T6: yield 505 MPa
  - 6061-T6: yield 275 MPa
  - Ti-6Al-4V STA: yield 827 MPa
  - The guide pins are modelled as part of the 7075 ring. The design calls for hardened steel, so the pin result is conservative.
- **Peaks at fixtures and sharp inside corners** are partly mesh singularities. The stress a little away from them is lower.

## Plots

Plots show the deformed shape at true scale (1:1, "Deformation scale: 1" on each plot); at these loads the deformation is too small to see, so read the colours, not the shape.

### S1_petal_tip: Capture contact: radial load on one petal tip

![S1_petal_tip stress](results/S1_petal_tip_stress.png)

### S2_pin_shear: Roll keying: tangential load on one guide pin

![S2_pin_shear stress](results/S2_pin_shear_stress.png)

### S3_slot_bearing: Roll keying: pin bearing on the petal slot

![S3_slot_bearing stress](results/S3_slot_bearing_stress.png)

### S4_hook_preload: Hard capture: hook under preload

![S4_hook_preload stress](results/S4_hook_preload_stress.png)

### S5_striker_preload: Hard capture: striker under preload

![S5_striker_preload stress](results/S5_striker_preload_stress.png)

### S6_structure_preload: Hard capture: face and 3 mm web under full preload

![S6_structure_preload stress](results/S6_structure_preload_stress.png)

### S7_ring_pushoff: Push-off / retraction: active ring at the leg load-cell limit

![S7_ring_pushoff stress](results/S7_ring_pushoff_stress.png)

### S8_latch_hold: Soft capture: latch lip holding the other ring

![S8_latch_hold stress](results/S8_latch_hold_stress.png)

### S9_launch_axial: Launch: 20 g axial

![S9_launch_axial stress](results/S9_launch_axial_stress.png)

### S10_launch_lateral: Launch: 20 g lateral

![S10_launch_lateral stress](results/S10_launch_lateral_stress.png)
