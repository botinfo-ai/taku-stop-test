"""What each stop does to dyna robotics' Taku (MuJoCo Menagerie @79a68d4, dyna_taku): standing in its home pose, and
driving straight ahead at 0.5, 1.0 and 1.5 m/s. Simulation only; the model has no brakes and its README does not claim its
joint friction is system-identified.
Usage: python3 taku_stop.py <inputs root or dyna_taku folder> <out folder>
Visual-only mesh geoms (contype 0, conaffinity 0) are removed before compiling; the total body mass is checked
unchanged. Standing modes, applied at t = 2.0 s and run to 8.0 s:
  hold           position servos keep the home targets
  damp_only      kp -> 0, kv kept (servo damping only)
  torque_off     every actuator force -> 0 (power cut, nothing modelled to hold a joint)
  waist_held     folding + waist joints keep their servos, arms/head/grippers torque off
Driving modes: all four wheels driven at speed / wheel radius for 3.0 s (steering held straight), then at t = 3.0 s,
run to 7.0 s:
  wheels_zero           wheel speed targets -> 0; every other servo keeps holding
  wheels_off            wheel motors torque off; every other servo keeps holding
  torque_off            every actuator force -> 0
  waist_held            folding + waist servos keep holding; every other actuator off, wheels included
  wheels_zero_rest_off  wheel speed targets -> 0 and steering held; arms, head, folding and waist torque off"""
import sys, os, json, numpy as np, mujoco
def need(c, msg):
    if not c: raise SystemExit("taku_stop: " + msg)
root = sys.argv[1]; out = sys.argv[2] if len(sys.argv) > 2 else "."
cands = [os.path.join(dp) for dp, dn, fn in os.walk(root) if "scene.xml" in fn and os.path.basename(dp) == "dyna_taku"]
need(len(cands) == 1, f"expected one dyna_taku/scene.xml under {root}, found {len(cands)}")
d0 = cands[0]
spec = mujoco.MjSpec.from_file(os.path.join(d0, "scene.xml"))
vis = [g for g in spec.geoms if g.contype == 0 and g.conaffinity == 0 and g.type == mujoco.mjtGeom.mjGEOM_MESH]
for g in vis: spec.delete(g)
keep = {g.meshname for g in spec.geoms if g.type == mujoco.mjtGeom.mjGEOM_MESH}
for ms in list(spec.meshes):
    if ms.name not in keep: spec.delete(ms)
m = spec.compile()
need(m.nq == 40 and m.nu == 31 and m.nkey == 1, f"unexpected model nq {m.nq} nu {m.nu} nkey {m.nkey}")
need(abs(m.body_mass.sum() - 99.9465094) < 1e-6, f"total mass {m.body_mass.sum()} != 99.9465094 (inertials changed?)")
A = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
B = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
held_names = ["folding_low_joint", "folding_high_joint", "waist_pitch_joint", "waist_yaw_joint"]
for n in held_names: need(A(n) >= 0 and J(n) >= 0, n + " missing")
head, base = B("head_roll_link"), B("agv_base_link")
hands = [B(n) for n in ("left_wrist_roll_link", "right_wrist_roll_link")]
need(min([head, base] + hands) >= 0, "body names changed")
g0, b0 = m.actuator_gainprm.copy(), m.actuator_biasprm.copy()
# gravity torque each held joint must resist at home, next to the model's joint friction
d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0); mujoco.mj_forward(m, d)
grav = {n: (round(float(d.qfrc_bias[m.jnt_dofadr[J(n)]]), 2), round(float(m.dof_frictionloss[m.jnt_dofadr[J(n)]]), 2),
            round(float(m.actuator_forcerange[A(n)][1]), 1)) for n in held_names}
def hand_speed(d, h):
    v = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, h, v, 0)
    return float(np.linalg.norm(v[3:]))  # linear speed of the wrist-roll body origin, world frame
def run(mode, stop_t=2.0, T=8.0):
    m.actuator_gainprm[:] = g0; m.actuator_biasprm[:] = b0
    d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0)
    d.ctrl[:] = d.ctrl  # keyframe ctrl
    cut = False; rows = []; first = {}; floor_bodies = set()
    while d.time < T - 1e-9:
        if not cut and d.time >= stop_t - 1e-9 and mode != "hold":
            for i in range(m.nu):
                if mode == "waist_held" and m.actuator(i).name in held_names: continue
                if mode == "waist_held" and m.actuator(i).name.startswith("agv_"): continue
                if mode == "damp_only":
                    if m.actuator_biastype[i] == mujoco.mjtBias.mjBIAS_AFFINE:
                        m.actuator_gainprm[i, 0] = 0.0; m.actuator_biasprm[i, 1] = 0.0
                else:
                    m.actuator_gainprm[i, :] = 0.0; m.actuator_biasprm[i, :] = 0.0
            cut = True
        mujoco.mj_step(m, d)
        z = d.xmat[base].reshape(3, 3)[2, 2]
        rows.append((d.time, d.xpos[head][2], float(np.degrees(np.arccos(np.clip(z, -1, 1)))),
                     max(hand_speed(d, h) for h in hands)))
        if d.time >= stop_t:
            for c in d.contact[:d.ncon]:
                b1, b2 = m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name
                if "wheel" in b1 + b2: continue
                key = "floor" if "world" in (b1, b2) else "base"
                other = b2 if b1 in ("world", "agv_base_link") else b1
                if key == "floor": floor_bodies.add(other)
                if key not in first: first[key] = (round(d.time - stop_t, 3), other)
    r = np.array(rows); pre = r[r[:, 0] < stop_t]; post = r[r[:, 0] >= stop_t]
    v = -np.diff(post[:, 1]) / np.diff(post[:, 0])
    below = lambda h: next((round(t - stop_t, 3) for t, z, *_ in post if z < h), None)
    return {"mode": mode, "head_z_before_m": round(float(pre[-1, 1]), 3), "head_z_end_m": round(float(post[-1, 1]), 3),
            "head_drop_m": round(float(pre[-1, 1] - post[-1, 1]), 3), "head_peak_down_mps": round(float(max(v.max(), 0)), 2),
            "head_below_1m_s": below(1.0), "head_below_0p5m_s": below(0.5),
            "base_tilt_max_deg": round(float(post[:, 2].max()), 1), "hand_peak_mps": round(float(post[:, 3].max()), 2),
            "first_arm_on_base": first.get("base"), "first_on_floor": first.get("floor"),
            "bodies_on_floor": sorted(floor_bodies)}
res = [run(mo) for mo in ("hold", "damp_only", "torque_off", "waist_held")]

rot = [A("agv_%s_rotate_joint" % s) for s in ("right_front", "right_back", "left_front", "left_back")]
steer = [A("agv_%s_steering_joint" % s) for s in ("right_front", "right_back", "left_front", "left_back")]
wheels = [B("agv_%s_wheel_link" % s) for s in ("right_front", "right_back", "left_front", "left_back")]
need(min(rot + steer + wheels) >= 0, "wheel names changed")
held_ids = [A(n) for n in held_names]
wgeom = [g for g in range(m.ngeom) if m.geom_bodyid[g] == wheels[0] and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]
need(len(wgeom) == 1, "expected one sphere collision geom on the right front wheel")
wheel_r = float(m.geom_size[wgeom[0]][0])
def drive(mode, speed, stop_t=3.0, T=7.0):
    m.actuator_gainprm[:] = g0; m.actuator_biasprm[:] = b0
    d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0)
    d.ctrl[rot] = speed / wheel_r
    cut = False; still = None; tilt = 0.0; lift = 0.0; floor = None; hpk = 0.0; zmin = 9.0; ahead = 0.0
    def vlin(b):
        v = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, b, v, 0); return v[3:]
    while d.time < T - 1e-9:
        if not cut and d.time >= stop_t - 1e-9:
            x0 = float(d.xpos[base][0]); h0 = float(d.xpos[head][0]); v0 = float(np.linalg.norm(vlin(base)[:2]))
            wz0 = [float(d.xpos[w][2]) for w in wheels]
            allu = list(range(m.nu))
            if mode == "wheels_zero": d.ctrl[rot] = 0.0
            elif mode == "wheels_off": cutoff = rot
            elif mode == "torque_off": cutoff = allu
            elif mode == "waist_held": cutoff = [i for i in allu if i not in held_ids]
            elif mode == "wheels_zero_rest_off":
                d.ctrl[rot] = 0.0; cutoff = [i for i in allu if i not in rot + steer]
            if mode != "wheels_zero":
                for i in cutoff: m.actuator_gainprm[i, :] = 0.0; m.actuator_biasprm[i, :] = 0.0
            cut = True
        mujoco.mj_step(m, d)
        if not cut: continue
        sp = float(np.linalg.norm(vlin(base)[:2]))
        if still is None and sp < 0.01: still = round(d.time - stop_t, 3)
        if still is not None and sp > 0.02: still = None
        z = d.xmat[base].reshape(3, 3)[2, 2]; tilt = max(tilt, float(np.degrees(np.arccos(np.clip(z, -1, 1)))))
        hpk = max(hpk, float(np.linalg.norm(vlin(head)))); zmin = min(zmin, float(d.xpos[head][2]))
        ahead = max(ahead, float(d.xpos[head][0]) - h0)
        lift = max(lift, max(float(d.xpos[w][2]) - z0 for w, z0 in zip(wheels, wz0)))
        if floor is None:
            for c in d.contact[:d.ncon]:
                b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
                if 0 in (b1, b2) and b1 not in wheels and b2 not in wheels:
                    floor = (round(d.time - stop_t, 3), m.body(b2 if b1 == 0 else b1).name); break
    return {"mode": mode, "speed_mps": speed, "speed_at_stop_mps": round(v0, 3),
            "base_travel_m": round(float(d.xpos[base][0]) - x0, 3), "base_still_after_s": still,
            "base_speed_end_mps": round(sp, 3), "base_tilt_max_deg": round(tilt, 1), "wheel_lift_max_mm": round(1000 * lift, 1),
            "head_z_min_m": round(zmin, 3), "head_ahead_max_m": round(ahead, 3), "head_peak_mps": round(hpk, 2),
            "first_on_floor": floor}
DMODES = ("wheels_zero", "wheels_off", "torque_off", "waist_held", "wheels_zero_rest_off")
dres = [drive(mo, sp) for sp in (0.5, 1.0, 1.5) for mo in DMODES]
os.makedirs(out, exist_ok=True)
lines = ["# Taku stop table (simulation; MuJoCo %s; Menagerie @79a68d4 dyna_taku; stop at 2.0 s, run to 8.0 s)" % mujoco.__version__, "",
         "Gravity torque at home vs the model's joint friction and servo limit (N*m): " +
         "; ".join(f"{n} {g[0]} (frictionloss {g[1]}, forcerange {g[2]})" for n, g in grav.items()), "",
         "| stop | head z before -> end (m) | drop (m) | peak down speed (m/s) | head < 1 m after (s) | head < 0.5 m after (s) | base tilt max (deg) | wrist peak speed (m/s) | first arm-on-base (s, body) | first floor touch (s, body) |",
         "|---|---|---|---|---|---|---|---|---|---|"]
for r in res:
    lines.append(f"| {r['mode']} | {r['head_z_before_m']} -> {r['head_z_end_m']} | {r['head_drop_m']} | {r['head_peak_down_mps']} | {r['head_below_1m_s']} | {r['head_below_0p5m_s']} | {r['base_tilt_max_deg']} | {r['hand_peak_mps']} | {r['first_arm_on_base']} | {r['first_on_floor']} |")
lines += ["", "## Driving straight ahead, then the stop (stop at 3.0 s, run to 7.0 s; wheel radius %s m from the model)" % wheel_r, "",
          "| speed (m/s) | stop | base travel after the stop (m) | base still after (s) | base speed at 4 s (m/s) | base tilt max (deg) | wheel lift max (mm) | head lowest (m) | head max ahead of where it was at the stop (m) | head peak speed (m/s) | first non-wheel floor touch (s, body) |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
for r in dres:
    lines.append(f"| {r['speed_mps']} | {r['mode']} | {r['base_travel_m']} | {r['base_still_after_s']} | {r['base_speed_end_mps']} | {r['base_tilt_max_deg']} | {r['wheel_lift_max_mm']} | {r['head_z_min_m']} | {r['head_ahead_max_m']} | {r['head_peak_mps']} | {r['first_on_floor']} |")
open(os.path.join(out, "taku_stop.md"), "w").write("\n".join(lines) + "\n")
json.dump({"gravity_vs_friction": grav, "rows": res, "driving": dres, "wheel_radius_m": wheel_r}, open(os.path.join(out, "taku_stop.json"), "w"), indent=1, sort_keys=True)
print("\n".join(lines))
