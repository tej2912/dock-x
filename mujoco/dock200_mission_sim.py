"""
Dock X MISSION - MuJoCo docking + refuelling on the CAD model.

    python dock200_mission_sim.py                          # GMAT hand-over from gmat/output if present
    python dock200_mission_sim.py --handover B:\\GMAT\\output\\DOCK200_Handover.txt --viewer --speed 5
    python dock200_mission_sim.py --video                  # also writes output/mission/DOCK200_mission.mp4

Chain:  gmat/DOCK200_Mission.script  ->  DOCK200_Handover.txt (relative state at 10 m
        + servicer/client/tank masses)  ->  this sim  ->  output/mission/

Model:  dock200_cad_model.py (every CAD mesh with its CAD/BOM mass; Stewart ring,
        hook gang-drive ring and fuel probe as joints; collision from the same
        design/dock200_design.json the CAD is built from).

Sequence
  HOLD_ACQUIRE -> APPROACH (capture ring stowed) -> GATE (2 m: ring extends 40 mm)
  -> FINAL (10 mm/s) -> CONTACT (thrusters off)
  -> SOFT_CAPTURE (6 latches) -> RETRACT (Stewart ring drawn in, 1.5 deg roll gate)
  -> HARD_CAPTURE (hook gang-drive turns 8 deg, 6 hooks close)
  (fuel probe extends 10 mm once the client is within 0.30 m, --probe-at)
  -> MATED: probe seated -> pressure-decay leak check -> transfer -> purge
            -> probe retracts -> hooks open
  -> UNDOCK (latches release, ring push-off) -> DONE (5 m)
"""
import argparse
import dataclasses
import math
import os
import shutil
import subprocess
import sys

import numpy as np
import mujoco

from docking_sim import read_handover
from dock200_cad_model import (HOOK_CLOSE_DEG, LEG_LIMITS_MM, PROBE_STROKE, build_cad_xml, cad_ready,
                               dock_masses)
from peripheral_docking_sim import PHASES, PeripheralDockingSim
from peripheral_model import BASELINES

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
DEFAULT_HANDOVER = os.path.join(ROOT, "gmat", "output", "DOCK200_Handover.txt")
GREEN = np.array([0.10, 0.80, 0.25, 1.0])


def find_ffmpeg():
    ff = shutil.which("ffmpeg")
    if ff:
        return ff
    base = os.path.expandvars(r"%LOCALAPPDATA%\Microsoft\WinGet\Packages")
    if os.path.isdir(base):
        for d in os.listdir(base):
            if d.startswith("Gyan.FFmpeg"):
                for root, _, files in os.walk(os.path.join(base, d)):
                    if "ffmpeg.exe" in files:
                        return os.path.join(root, "ffmpeg.exe")
    return None


class Dock200MissionSim(PeripheralDockingSim):
    def __init__(self, args):
        if not cad_ready():
            sys.exit("CAD meshes missing: cad/out/stl and cad/out/dock200_summary.json are needed")
        # args.cfg (optional): a candidate design from the optimiser; collision geometry and
        # compliance follow it, the meshes/masses are those of the current CAD build
        cfg = getattr(args, "cfg", None) or BASELINES["dock200"]
        if args.handover:
            h = read_handover(args.handover)
            if "svc_mass" in h:     # masses from GMAT (tanks after the rendezvous burns)
                cfg = dataclasses.replace(
                    cfg, chs_prop=h["svc_mass"] - cfg.chs_dry - h["svc_xfer"], chs_xfer=h["svc_xfer"],
                    tgt_prop=h["cli_tank"], tgt_mass=h["cli_mass"] - h["cli_tank"],
                    xfer_mass=min(cfg.xfer_mass, h["svc_xfer"]))
                print(f"[handover] masses: servicer {h['svc_mass']:.2f} kg (RCS {cfg.chs_prop:.2f}, transfer tank "
                      f"{cfg.chs_xfer:.2f}), client {h['cli_mass']:.2f} kg (tank {cfg.tgt_prop:.2f})")
        args.cfg = cfg
        super().__init__(args)
        m = self.m
        self.j_hook, self.j_probe = m.joint("hook_drive").id, m.joint("probe").id
        self.a_hook, self.a_probe = m.actuator("hook_motor").id, m.actuator("probe_drive").id
        self.chs_bodies += [m.body("hook_ring").id, m.body("fuel_probe").id]
        self.g_latch, self.g_hooks = m.geom("a_latches").id, m.geom("a_hooks").id
        self.rgba0 = {g: m.geom_rgba[g].copy() for g in (self.g_latch, self.g_hooks)}
        self.legs = [m.tendon(f"leg{i}").id for i in range(6)]
        self.hook_cmd = 0.0
        self.probe_cmd = 0.0
        self.xfer_sub = "PROBE_IN"
        self.probe_engaged_mm = None
        # fuel probe is pushed out while the client is still approaching (default 0.30 m ring-to-ring);
        # 0 = keep it stowed until the hooks have closed (previous behaviour)
        self.probe_at = getattr(args, "probe_at", 0.30)
        self.probe_ready = False
        self.probe_misalign_mm = None
        # capture ring stowed on the Stewart platform during the approach; it extends 40 mm only
        # when the client is near (2 m hold point) and stows again after the push-off
        self.stow_ring = getattr(args, "stow_ring", False)
        self.ring_state_ = "EXTENDED"
        if self.stow_ring:
            self.d.qpos[self.m.jnt_qposadr[self.j_scs["z"]]] = 0.0
            self.drive_cmd = 0.0
            self.ring_state_ = "STOWED"
            mujoco.mj_forward(self.m, self.d)
        self.leg_min, self.leg_max = 1e9, 0.0
        self.dock_mass = dock_masses(cfg)
        self.frames = None

    def make_xml(self, cfg, pos, chs_q, tgt_q):
        return build_cad_xml(cfg, pos, chs_q, tgt_q)

    # ----------------------------------------------------------- mechanisms
    def hook_angle(self):
        return math.degrees(self.d.qpos[self.m.jnt_qposadr[self.j_hook]])

    def probe_pos(self):
        return float(self.d.qpos[self.m.jnt_qposadr[self.j_probe]])

    def goto(self, ph, msg=""):
        super().goto(ph, msg)
        m = self.m
        if ph == "SOFT_CAPTURE":
            m.geom_rgba[self.g_latch] = GREEN
        elif ph == "HARD_CAPTURE":
            self.hook_cmd = math.radians(HOOK_CLOSE_DEG)
            self.event(f"hook gang-drive: turning {HOOK_CLOSE_DEG:.0f} deg to close 6 hooks")
            # probe / receptacle alignment: socket bore 8.6 mm on a 8.0 mm nose -> 0.3 mm radial clearance
            d = self.d
            Rt = d.xmat[self.b_tport].reshape(3, 3)
            p = Rt.T @ (d.xpos[self.m.body("scs_base").id] - d.xpos[self.b_tport])
            self.probe_misalign_mm = math.hypot(p[0], p[1]) * 1e3
            self.event(f"probe/receptacle misalignment {self.probe_misalign_mm:.3f} mm "
                       f"({'within' if self.probe_misalign_mm < 0.3 else 'OUTSIDE'} the 0.3 mm socket clearance)")
        elif ph == "ABORT" and self.probe_ready:
            self.probe_cmd, self.probe_ready = 0.0, False
            self.event("fuel probe retracted for the retreat")
        elif ph == "UNDOCK":
            m.geom_rgba[self.g_latch] = self.rgba0[self.g_latch]
            m.geom_rgba[self.g_hooks] = self.rgba0[self.g_hooks]

    RING_RATE = 0.004            # m/s: 40 mm extension in 10 s (Stewart legs 60.4 -> 90.6 mm)

    def ring_drive(self, dt):
        ext = self.cfg.mech.ext
        if self.ring_state_ == "STOWED" and self.phase == "GATE":
            self.ring_state_ = "EXTENDING"
            self.event(f"client within {self.est['s']:.1f} m: capture ring extending {ext*1e3:.0f} mm on the Stewart platform")
        if self.ring_state_ == "EXTENDING":
            self.drive_cmd = min(ext, self.drive_cmd + self.RING_RATE * dt)
            if self.jq("z") > 0.98 * ext:
                self.ring_state_ = "EXTENDED"
                self.event(f"capture ring extended ({self.jq('z')*1e3:.1f} mm), ready for final approach")
        if self.ring_state_ == "EXTENDED" and self.phase == "UNDOCK" and self.est["s"] > 0.5 and self.stow_ring:
            self.ring_state_ = "STOWING"
            self.event("clear of the client: capture ring stowing")
        if self.ring_state_ == "STOWING":
            self.drive_cmd = max(0.0, self.drive_cmd - self.RING_RATE * dt)
            if self.drive_cmd == 0.0 and self.jq("z") < 0.002:
                self.ring_state_ = "STOWED"
                self.event("capture ring stowed")

    def update_phase(self, dt):
        if self.stow_ring:
            self.ring_drive(dt)
            if self.phase == "GATE" and self.ring_state_ != "EXTENDED":
                self.t_phase = min(self.t_phase, 19.0)      # hold at the gate until the ring is out
        if (self.probe_at > 0 and not self.probe_ready and self.phase in ("FINAL", "CONTACT")
                and self.est["s"] < self.probe_at):
            self.probe_cmd, self.probe_ready = PROBE_STROKE, True
            self.event(f"client within {self.est['s']:.2f} m: fuel probe extending "
                       f"({PROBE_STROKE*1e3:.0f} mm, behind the extended capture ring)")
        if self.phase == "HARD_CAPTURE":
            self.t_phase += dt
            if abs(self.hook_angle() - HOOK_CLOSE_DEG) < 0.3 and self.t_phase > 2.0:
                self.m.geom_rgba[self.g_hooks] = GREEN
                self.goto("MATED", f"(6 hooks closed at {self.hook_angle():.1f} deg, interface sealed)")
            elif self.t_phase > 30.0:
                self.goto("ABORT", "(hooks failed to close)")
                self.retries = 99
            return
        super().update_phase(dt)

    def transfer_step(self, dt):
        """Probe in -> leak check -> transfer -> purge -> probe out -> hooks open."""
        cfg = self.cfg
        self.xfer_t += dt
        if self.xfer_sub == "PROBE_IN":
            self.probe_cmd = PROBE_STROKE
            if self.probe_pos() > 0.98 * PROBE_STROKE:
                self.probe_engaged_mm = self.probe_pos() * 1e3
                self.xfer_sub, self.xfer_t = "LEAK_CHECK", 0.0
                how = "seated by the ring retraction (pre-extended)" if self.probe_ready else "engaged"
                self.event(f"fuel probe {how} ({self.probe_engaged_mm:.1f} mm stroke), dry-break coupling open")
            elif self.xfer_t > 30.0:
                self.event("fuel probe failed to engage")
                self.xfer_sub, self.xfer_t = "PROBE_OUT", 0.0
        elif self.xfer_sub in ("LEAK_CHECK", "TRANSFER", "PURGE"):
            was = self.xfer_sub
            self.xfer_t -= dt                      # the base class adds dt itself
            super().transfer_step(dt)
            if was == "PURGE" and self.xfer_sub == "DONE":
                self.xfer_sub, self.xfer_t = "PROBE_OUT", 0.0
                self.t_phase = 0.0                  # base set it past mated_time; hold until hooks open
        elif self.xfer_sub == "PROBE_OUT":
            self.probe_cmd = 0.0
            if self.probe_pos() < 0.0005:
                self.hook_cmd = 0.0
                self.xfer_sub, self.xfer_t = "HOOKS_OPEN", 0.0
                self.event("probe retracted; hook gang-drive opening")
        elif self.xfer_sub == "HOOKS_OPEN":
            if abs(self.hook_angle()) < 0.3 and self.xfer_t > 1.0:
                self.xfer_sub = "DONE"
                self.t_phase = cfg.mated_time + 1.0     # base class releases the latches -> UNDOCK
                self.event(f"hooks open ({self.hook_angle():.1f} deg)")

    # ------------------------------------------------------------------ run
    def step(self):
        d = self.d
        d.ctrl[self.a_hook] = self.hook_cmd
        d.ctrl[self.a_probe] = self.probe_cmd
        fc = super().step()
        L = d.ten_length[self.legs] * 1e3
        self.leg_min, self.leg_max = min(self.leg_min, L.min()), max(self.leg_max, L.max())
        if self.frames is not None:
            self.frames.maybe_capture(self)
        return fc

    def record(self, fc):
        super().record(fc)
        self.log[-1] += [self.hook_angle(), self.probe_pos() * 1e3,
                         *(self.d.ten_length[self.legs] * 1e3)]

    def summary(self):
        ok = super().summary()
        lo, hi = LEG_LIMITS_MM
        legs_ok = self.leg_min >= lo - 1.0 and self.leg_max <= hi + 1.0
        dm = self.dock_mass
        print(" --- CAD model checks ---")
        print(f" dock mass (CAD + BOM) : active {dm['active_total']:.3f} kg (ring {dm['scs_ring']*1e3:.0f} g), "
              f"passive {dm['passive']:.3f} kg")
        print(f" Stewart leg length    : {self.leg_min:.1f} .. {self.leg_max:.1f} mm "
              f"(CAD actuator {lo} .. {hi} mm) {'OK' if legs_ok else 'OUT OF RANGE'}")
        print(f" fuel probe            : {'engaged %.1f mm' % self.probe_engaged_mm if self.probe_engaged_mm else 'NOT engaged'}"
              f" of {PROBE_STROKE*1e3:.0f} mm"
              + (f", extended at {self.probe_at:.2f} m" if self.probe_at > 0 else ", extended after hard capture")
              + (f", misalignment {self.probe_misalign_mm:.3f} mm (clearance 0.3)" if self.probe_misalign_mm is not None else ""))
        self.cad_checks = dict(legs_ok=legs_ok, leg_min=self.leg_min, leg_max=self.leg_max,
                               probe_engaged=self.probe_engaged_mm is not None)
        return ok and legs_ok and self.probe_engaged_mm is not None

    def save(self, outdir):
        super().save(outdir)
        import csv
        p = os.path.join(outdir, "docking_log.csv")
        rows = list(csv.reader(open(p)))
        rows[0] += ["hook_deg", "probe_mm"] + [f"leg{i}_mm" for i in range(6)]
        with open(p, "w", newline="") as f:
            csv.writer(f).writerows(rows)


class Frames:
    """Time-lapse video: slow near contact, fast during the approach and transfer."""

    def __init__(self, sim, path, w=1280, h=720, fps=25):
        self.ff = find_ffmpeg()
        if not self.ff:
            raise RuntimeError("ffmpeg not found (winget install Gyan.FFmpeg)")
        self.r = mujoco.Renderer(sim.m, h, w)
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        self.cam.trackbodyid = sim.b_tport
        self.opt = mujoco.MjvOption()
        self.next_t, self.n = 0.0, 0
        self.p = subprocess.Popen([self.ff, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                   "-s", f"{w}x{h}", "-r", str(fps), "-i", "-", "-c:v", "libx264",
                                   "-pix_fmt", "yuv420p", "-crf", "21", path], stdin=subprocess.PIPE)
        self.path = path
        try:
            from PIL import Image, ImageDraw
            self.Image, self.Draw = Image, ImageDraw
        except ImportError:
            self.Image = None

    def maybe_capture(self, sim):
        d = sim.d
        if d.time < self.next_t:
            return
        ph = sim.phase
        s = sim.est["s"]
        if ph in ("CONTACT", "SOFT_CAPTURE", "RETRACT", "HARD_CAPTURE") or (ph == "FINAL" and s < 0.25):
            dt, dist = 0.04, 0.75
        elif ph == "MATED":
            dt, dist = 0.4, 0.75
        elif ph in ("UNDOCK", "DONE"):
            dt, dist = 0.5, 1.2 + 0.4 * max(s, 0)
        else:
            dt, dist = 1.0, max(0.8, 0.6 * s + 0.6)
        self.next_t = d.time + dt
        self.cam.distance = dist
        # side-on (docking axis = world y): the camera stays outside both buses
        self.cam.azimuth, self.cam.elevation = 12.0, -14.0
        self.cam.lookat[:] = 0.5 * (d.site_xpos[sim.s_tring] + d.site_xpos[sim.s_cring])
        self.r.update_scene(d, self.cam, self.opt)
        img = self.r.render()
        if self.Image is not None:
            im = self.Image.fromarray(img)
            dr = self.Draw.Draw(im)
            txt = (f"t = {d.time:7.1f} s   {ph:13s}   range {max(s, 0):6.3f} m   "
                   f"stroke {sim.jq('z')*1e3:4.1f} mm   hooks {sim.hook_angle():5.1f} deg   "
                   f"probe {sim.probe_pos()*1e3:4.1f} mm   transferred {sim.transferred:5.2f} kg")
            dr.rectangle([0, 0, im.width, 34], fill=(0, 0, 0))
            dr.text((12, 10), "Dock X mission (CAD model)   " + txt, fill=(255, 255, 255))
            img = np.asarray(im)
        self.p.stdin.write(img.tobytes())
        self.n += 1

    def close(self):
        self.p.stdin.close()
        self.p.wait()
        print(f" video                 : {self.path} ({self.n} frames)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--handover", help="GMAT DOCK200_Handover.txt (default: gmat/output/ if present)")
    ap.add_argument("--no-handover", action="store_true", help="ignore GMAT, use the built-in 10 m start state")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--speed", type=float, default=5.0)
    ap.add_argument("--max-time", type=float, default=4000.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--video", action="store_true", help="write a time-lapse MP4 (needs ffmpeg)")
    ap.add_argument("--ring-always-out", action="store_true",
                    help="start with the capture ring already extended (old behaviour)")
    ap.add_argument("--probe-at", type=float, default=0.30,
                    help="extend the fuel probe when the client is this close [m] (0 = after hard capture)")
    ap.add_argument("--out", default=os.path.join(HERE, "output", "mission"))
    args = ap.parse_args()
    args.system = "dock200"
    args.stow_ring = not args.ring_always_out
    if args.no_handover:
        args.handover = None
    elif args.handover is None and os.path.isfile(DEFAULT_HANDOVER):
        args.handover = DEFAULT_HANDOVER
    if args.handover is None:
        print("[handover] none - starting from the built-in state 10 m behind the client")
    sim = Dock200MissionSim(args)
    os.makedirs(args.out, exist_ok=True)
    if args.video:
        sim.frames = Frames(sim, os.path.join(args.out, "DOCK200_mission.mp4"))
    ok = sim.run()
    if sim.frames is not None:
        sim.frames.close()
    sim.save(args.out)
    if args.plot:
        sim.plot(args.out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
