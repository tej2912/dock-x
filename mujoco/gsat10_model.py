"""
MJCF generator for the GSAT-10 refuelling / passive-docking scene.

World frame = GSAT-10 LVLH (same as GMAT's GSAT10LVLH):
    x : radial (R-bar, away from Earth)
    y : along-track (V-bar)
    z : orbit normal (H-bar)   -> solar wings point along +/-z (north/south)

Docking interface (passive, probe-and-drogue):
    * GSAT-10 is a NON-cooperative client.  Its 440 N Liquid Apogee Motor
      (LAM) nozzle acts as the drogue: a cone of 24 staves funnels the probe
      tip to the nozzle throat; behind the throat is the combustion chamber.
    * The servicer carries a compliant probe: 2-axis gimbal (springs) and an
      axial spring-damper stroke.  No actuators are used during capture.
    * Spring-loaded latch fingers at the probe tip pop open once the tip has
      passed the throat -> modelled by a weld equality ("latch") that the sim
      enables when the tip reaches the chamber (purely geometric trigger).

Run this file directly to write `gsat10_docking.xml` for inspection.
"""
from dataclasses import dataclass, field
import math


@dataclass
class ModelParams:
    # --- initial servicer state relative to GSAT-10 (LVLH, metres) ---
    svc_pos: tuple = (0.6, -50.0, -0.4)
    svc_quat: tuple = (1.0, 0.0, 0.0, 0.0)
    cli_quat: tuple = (1.0, 0.0, 0.0, 0.0)
    # --- masses [kg] ---
    cli_dry: float = 1500.0          # GSAT-10 dry mass (I-3K bus)
    cli_prop: float = 40.0           # GSAT-10 residual propellant
    svc_dry: float = 900.0           # servicer dry mass (incl. probe)
    svc_prop: float = 520.0          # servicer own propellant at hand-over
    svc_xfer: float = 500.0          # propellant payload for GSAT-10
    # --- probe / drogue geometry [m] ---
    probe_len: float = 0.93          # probe base -> tip centre
    tip_radius: float = 0.035
    throat_r: float = 0.057          # stave axis radius at throat (aperture 0.045)
    exit_r: float = 0.32
    cone_len: float = 0.45
    n_staves: int = 24
    stave_r: float = 0.012
    # --- probe compliance ---
    stroke_k: float = 300.0          # N/m
    stroke_c: float = 450.0          # N s/m
    gimbal_k: float = 60.0           # N m/rad
    gimbal_c: float = 25.0           # N m s/rad
    # --- thrusters ---
    fmax: float = 40.0               # N per axis (RCS cluster)
    tmax: float = 30.0               # N m per axis
    timestep: float = 0.002


def _sphere_inertia(m, r):
    i = 0.4 * max(m, 1e-3) * r * r
    return f"{i:.6g} {i:.6g} {i:.6g}"


def _fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


def _nozzle_geoms(p: ModelParams) -> str:
    """Drogue = LAM nozzle cone + throat ring + combustion chamber.
    Nozzle-body frame: +z points OUT of the nozzle (towards the servicer)."""
    g = []
    n = p.n_staves
    for k in range(n):
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        # divergent cone stave
        g.append(f'<geom class="dock_col" type="capsule" size="{p.stave_r}" material="nozzle" '
                 f'fromto="{p.throat_r*c:.5f} {p.throat_r*s:.5f} 0 '
                 f'{p.exit_r*c:.5f} {p.exit_r*s:.5f} {p.cone_len:.5f}"/>')
        # convergent back-face (throat -> chamber wall)
        g.append(f'<geom class="dock_col" type="capsule" size="{p.stave_r}" material="nozzle" '
                 f'fromto="{p.throat_r*c:.5f} {p.throat_r*s:.5f} -0.01 '
                 f'{0.10*c:.5f} {0.10*s:.5f} -0.04"/>')
    for k in range(16):
        a = 2 * math.pi * k / 16
        c, s = math.cos(a), math.sin(a)
        # combustion-chamber wall
        g.append(f'<geom class="dock_col" type="capsule" size="0.015" material="metal" '
                 f'fromto="{0.11*c:.5f} {0.11*s:.5f} -0.04 {0.11*c:.5f} {0.11*s:.5f} -0.24"/>')
    # injector plate (chamber back wall) and mounting flange
    g.append('<geom class="dock_col" type="cylinder" size="0.13 0.01" pos="0 0 -0.25" material="metal"/>')
    g.append('<geom class="visual" type="cylinder" size="0.18 0.012" pos="0 0 -0.26" material="metal"/>')
    return "\n          ".join(g)


def build_xml(p: ModelParams = ModelParams()) -> str:
    # --- client (GSAT-10) solar wings: 3 panels per wing along +/- z ---
    wings = []
    for sgn in (+1, -1):
        wings.append(f'<geom class="visual" type="capsule" size="0.03" material="metal" '
                     f'fromto="0 0 {sgn*0.885} 0 0 {sgn*1.6}"/>')
        for k in range(3):
            zc = sgn * (1.6 + 1.12 + k * 2.27)
            wings.append(f'<geom class="visual" type="box" size="0.015 0.9 1.1" pos="0 0 {zc:.3f}" material="solar"/>')
    cli_wings = "\n      ".join(wings)

    svc_w = []
    for sgn in (+1, -1):
        svc_w.append(f'<geom class="visual" type="capsule" size="0.025" material="metal" '
                     f'fromto="0 0 {sgn*0.8} 0 0 {sgn*1.2}"/>')
        for k in range(2):
            zc = sgn * (1.2 + 0.9 + k * 1.82)
            svc_w.append(f'<geom class="visual" type="box" size="0.012 0.6 0.88" pos="0 0 {zc:.3f}" material="solar"/>')
    svc_wings = "\n      ".join(svc_w)

    # RCS thruster pods (visual) at 8 bus corners
    pods = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                pods.append(f'<geom class="visual" type="cylinder" size="0.04 0.05" '
                            f'pos="{sx*0.8:.2f} {sy*0.8:.2f} {sz*0.8:.2f}" material="metal"/>')
    svc_pods = "\n      ".join(pods)

    # Nozzle body sits 0.25 m proud of the -y (anti-earth, rotated) deck.
    noz_y = -1.55 - 0.25
    sp = p.svc_pos

    return f"""<mujoco model="gsat10_refuelling">
  <compiler angle="degree" autolimits="true"/>
  <option timestep="{p.timestep}" gravity="0 0 0" integrator="implicitfast"
          cone="elliptic" impratio="5" density="0" viscosity="0"/>
  <size memory="64M"/>

  <visual>
    <global offwidth="1600" offheight="900" fovy="40"/>
    <map znear="0.005" zfar="400"/>
    <quality shadowsize="4096"/>
    <headlight ambient="0.25 0.25 0.25" diffuse="0.7 0.7 0.7" specular="0.2 0.2 0.2"/>
  </visual>

  <asset>
    <texture name="space" type="skybox" builtin="gradient" rgb1="0.0 0.0 0.03" rgb2="0 0 0" width="512" height="512" mark="random" markrgb="1 1 1" random="0.002"/>
    <material name="mli_gold"  rgba="0.85 0.65 0.18 1" specular="0.9" shininess="0.7"/>
    <material name="solar"     rgba="0.08 0.12 0.42 1" specular="0.7" shininess="0.9"/>
    <material name="white"     rgba="0.92 0.92 0.92 1"/>
    <material name="metal"     rgba="0.62 0.62 0.68 1" specular="0.9" shininess="0.8"/>
    <material name="nozzle"    rgba="0.30 0.27 0.26 1" specular="0.5"/>
    <material name="svc_body"  rgba="0.80 0.80 0.86 1" specular="0.6"/>
    <material name="probe"     rgba="0.95 0.35 0.10 1" specular="0.8"/>
    <material name="tank"      rgba="0.20 0.75 0.30 0.35"/>
  </asset>

  <default>
    <geom contype="0" conaffinity="0" condim="3" friction="0.25 0.005 0.0001"
          solref="0.01 1" solimp="0.95 0.99 0.001" margin="0.002"/>
    <default class="visual">
      <geom contype="0" conaffinity="0" group="1"/>
    </default>
    <default class="bus_col">
      <geom contype="1" conaffinity="1" group="2"/>
    </default>
    <default class="dock_col">
      <geom contype="2" conaffinity="2" group="2"/>
    </default>
    <default class="probe_col">
      <geom contype="2" conaffinity="3" group="2" material="probe"/>
    </default>
    <site size="0.02" rgba="1 0 0 1" group="4"/>
  </default>

  <worldbody>
    <light name="sun" directional="true" pos="0 0 50" dir="0.3 0.5 -1" diffuse="0.9 0.9 0.85" castshadow="true"/>
    <camera name="lvlh_overview" pos="12 -30 10" xyaxes="0.93 0.37 0 -0.12 0.3 0.95" mode="fixed"/>

    <!-- ============================ GSAT-10 (client) ============================ -->
    <body name="gsat10" pos="0 0 0" quat="{_fmt(p.cli_quat)}">
      <freejoint name="gsat10_free"/>
      <inertial pos="0 0 0" mass="{p.cli_dry}" diaginertia="4100 3400 1700"/>
      <geom name="gsat10_bus" class="bus_col" type="box" size="1.0 1.55 0.885" material="mli_gold"/>
      {cli_wings}
      <!-- Earth deck (-x): feeds & deployable reflectors on +y side -->
      <geom class="visual" type="cylinder" size="0.12 0.15" pos="-1.12 0.6 0.3" euler="0 90 0" material="white"/>
      <geom class="visual" type="cylinder" size="0.12 0.15" pos="-1.12 -0.6 -0.3" euler="0 90 0" material="white"/>
      <geom class="visual" type="cylinder" size="1.1 0.03" pos="-0.4 2.3 0" euler="90 0 0" material="white"/>
      <geom class="visual" type="capsule" size="0.03" fromto="-0.4 1.55 0 -0.4 2.27 0" material="metal"/>
      <site name="gsat10_cm" pos="0 0 0"/>

      <body name="gsat10_tank" pos="0 0 0">
        <inertial pos="0 0 0" mass="{max(p.cli_prop, 0.1)}" diaginertia="{_sphere_inertia(p.cli_prop, 0.5)}"/>
        <geom class="visual" type="sphere" size="0.5" material="tank"/>
      </body>

      <!-- LAM nozzle = passive drogue.  Local +z points out (world -y). -->
      <body name="lam_nozzle" pos="0 {noz_y:.3f} 0" euler="90 0 0">
        <inertial pos="0 0 0" mass="6" diaginertia="0.2 0.2 0.1"/>
        <site name="nozzle_throat" pos="0 0 0"/>
        <site name="nozzle_exit" pos="0 0 {p.cone_len}"/>
        {_nozzle_geoms(p)}
      </body>
    </body>

    <!-- ============================ SERVICER ============================ -->
    <body name="servicer" pos="{sp[0]} {sp[1]} {sp[2]}" quat="{_fmt(p.svc_quat)}">
      <freejoint name="servicer_free"/>
      <inertial pos="0 0 0" mass="{p.svc_dry - 8.0}" diaginertia="560 470 420"/>
      <geom name="servicer_bus" class="bus_col" type="box" size="0.8 0.8 0.8" material="svc_body"/>
      {svc_wings}
      {svc_pods}
      <site name="svc_cm" pos="0 0 0"/>
      <!-- rendezvous sensors: lidar + docking camera on +y face -->
      <geom class="visual" type="box" size="0.08 0.05 0.08" pos="0.35 0.85 0.3" material="metal"/>
      <geom class="visual" type="cylinder" size="0.05 0.06" pos="-0.35 0.86 0.3" euler="90 0 0" material="white"/>
      <site name="relnav_sensor" pos="0.35 0.9 0.3"/>
      <camera name="docking_cam" pos="-0.35 0.95 0.3" xyaxes="-1 0 0 0 0 1" fovy="35"/>
      <camera name="chase" pos="3.5 -6 2.5" xyaxes="0.86 0.5 0 -0.17 0.3 0.94" mode="trackcom"/>

      <body name="svc_prop_tank" pos="0 -0.3 0">
        <inertial pos="0 0 0" mass="{max(p.svc_prop, 0.1)}" diaginertia="{_sphere_inertia(p.svc_prop, 0.45)}"/>
        <geom class="visual" type="sphere" size="0.45" material="tank"/>
      </body>
      <body name="svc_xfer_tank" pos="0 0.35 0">
        <inertial pos="0 0 0" mass="{max(p.svc_xfer, 0.1)}" diaginertia="{_sphere_inertia(p.svc_xfer, 0.4)}"/>
        <geom class="visual" type="sphere" size="0.4" rgba="0.9 0.5 0.1 0.35"/>
      </body>

      <!-- Compliant capture probe (passive) -->
      <body name="probe" pos="0 0.8 0">
        <joint name="probe_pitch" type="hinge" axis="1 0 0" range="-12 12" stiffness="{p.gimbal_k}" damping="{p.gimbal_c}" armature="0.05"/>
        <joint name="probe_yaw"   type="hinge" axis="0 0 1" range="-12 12" stiffness="{p.gimbal_k}" damping="{p.gimbal_c}" armature="0.05"/>
        <joint name="probe_stroke" type="slide" axis="0 1 0" range="-0.22 0.02" stiffness="{p.stroke_k}" damping="{p.stroke_c}" armature="1"/>
        <inertial pos="0 0.45 0" mass="8" diaginertia="0.6 0.03 0.6"/>
        <geom class="visual" type="cylinder" size="0.09 0.04" pos="0 0.04 0" euler="90 0 0" material="metal"/>
        <geom name="probe_rod" class="probe_col" type="capsule" size="0.02" fromto="0 0.08 0 0 {p.probe_len - 0.03:.3f} 0"/>
        <geom name="probe_tip" class="probe_col" type="sphere" size="{p.tip_radius}" pos="0 {p.probe_len} 0"/>
        <site name="probe_tip" pos="0 {p.probe_len} 0"/>
      </body>
    </body>
  </worldbody>

  <!-- Passive latch: spring-loaded fingers behind the nozzle throat.
       Disabled at start; the sim enables it when the tip is in the chamber. -->
  <equality>
    <weld name="latch" body1="probe" body2="lam_nozzle" active="false" solref="0.05 1" solimp="0.95 0.99 0.001"/>
  </equality>

  <!-- 6-DOF thruster/RCS + reaction-wheel equivalent, body-frame -->
  <actuator>
    <general name="Fx" site="svc_cm" gear="1 0 0 0 0 0" ctrlrange="-{p.fmax} {p.fmax}"/>
    <general name="Fy" site="svc_cm" gear="0 1 0 0 0 0" ctrlrange="-{p.fmax} {p.fmax}"/>
    <general name="Fz" site="svc_cm" gear="0 0 1 0 0 0" ctrlrange="-{p.fmax} {p.fmax}"/>
    <general name="Tx" site="svc_cm" gear="0 0 0 1 0 0" ctrlrange="-{p.tmax} {p.tmax}"/>
    <general name="Ty" site="svc_cm" gear="0 0 0 0 1 0" ctrlrange="-{p.tmax} {p.tmax}"/>
    <general name="Tz" site="svc_cm" gear="0 0 0 0 0 1" ctrlrange="-{p.tmax} {p.tmax}"/>
  </actuator>

  <sensor>
    <framepos  name="tip_in_throat"   objtype="site" objname="probe_tip" reftype="site" refname="nozzle_throat"/>
    <framepos  name="exit_in_sensor"  objtype="site" objname="nozzle_exit" reftype="site" refname="relnav_sensor"/>
    <jointpos  name="stroke"  joint="probe_stroke"/>
    <jointpos  name="gimbal_pitch" joint="probe_pitch"/>
    <jointpos  name="gimbal_yaw"   joint="probe_yaw"/>
  </sensor>
</mujoco>
"""


if __name__ == "__main__":
    import os
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gsat10_docking.xml")
    with open(out, "w") as f:
        f.write(build_xml())
    print("wrote", out)
