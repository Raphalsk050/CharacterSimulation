"""Writes assets/animsets/novo.json: the default set (uefn.json) with every slot the new pack
(animacoes_fbx) has a clip for played from that pack.

A slot whose old clip was read for the knee and elbow axes the ragdoll is built on keeps that clip
under "cal_<slot>" (never played): taking it out would move the axes and change how the body
falls. The new clips are not read for the axes ("hinges": false).

Usage: python scripts/animset_novo.py
"""
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "assets", "animsets", "uefn.json")
OUT = os.path.join(ROOT, "assets", "animsets", "novo.json")
PACK = "source/animacoes_fbx/"
G = PACK + "movimentacao/locomotion_generic/"
# The player's own gait (style_b, 2026-12-07): stand, walk, run, sprint and the run's starts. The
# rest of the moving (walk starts, stops, turns round) has no style_b clip and stays generic.
B = PACK + "movimentacao/locomotion_style_b/"
C = PACK + "movimentacao/locomotion_crouch/"
F = PACK + "jump/fall/"
U = PACK + "get-up/get_up_standard/"
S = PACK + "movimentacao/locomotion_strafe_generic/"
K = PACK + "movimentacao/locomotion_stealth_generic_core/"
W = PACK + "combate/"
V = PACK + "jump/climb_vault/"
J = PACK + "jump/jump/"
# Climbing and vaulting: played as the clip has the body (no floor fix), the obstacle it was
# made against, and the second part where the source split the move in two.
CLIMB = '"about": "turn", "floor": "none", "rootYaw": false'

# The strafing set (and the crouched one) was saved facing the other way, its hips turned across
# the way it goes: each clip is turned half round as a whole ("about": "turn"), not judged from its
# hips; starts, stops and side changes keep the facing (the aim's) and move the hips under it.
STRAFE = '"about": "turn"'
STRAFE_MOVE = '"about": "turn", "rootYaw": false'
INPLACE = '"rootYaw": false'
# The pack's angles go clockwise (90 is to the right): the eight ways, as the slots name them.
WAY = {"0": "f", "45": "fr", "90": "r", "135": "br", "180": "b", "-45": "fl", "-90": "l", "-135": "bl", "-180": "b"}

# The pace the pack's clips are made at (loco_tests inspect): the gaits go at it.
SPEEDS = {"walk": 1.71, "jog": 4.64, "sprint": 6.8, "crouch": 1.15, "crouchRun": 2.5}

# slot -> (file, loop[, extra settings as JSON text])
REPLACE = {
    "idle": (B + "idle.fbx", True),
    "walk_f": (B + "walk.fbx", True),
    "jog_f": (B + "run.fbx", True),
    "sprint_f": (B + "sprint.fbx", True),
    # Setting off straight on, either foot, and turning round as it sets off.
    "mm_start_walk_lf": (G + "wstart_l_0.fbx", False),
    "mm_start_walk_rf": (G + "wstart_r_0.fbx", False),
    "mm_reface_walk_l090": (G + "wstart_l_-90.fbx", False),
    "mm_reface_walk_l180": (G + "wstart_l_-180.fbx", False),
    "mm_reface_walk_r090": (G + "wstart_r_90.fbx", False),
    "mm_reface_walk_r180": (G + "wstart_r_180.fbx", False),
    "mm_start_jog_lf": (B + "rstart_l_0.fbx", False),
    "mm_start_jog_rf": (B + "rstart_r_0.fbx", False),
    "mm_reface_jog_l090": (G + "rstart_l_-90.fbx", False),
    "mm_reface_jog_l180": (G + "rstart_l_-180.fbx", False),
    "mm_reface_jog_r090": (G + "rstart_r_90.fbx", False),
    "mm_reface_jog_r180": (G + "rstart_r_180.fbx", False),
    # Coming to a stand off either foot.
    "mm_stop_walk_lf": (G + "wstop_l_0.fbx", False),
    "mm_stop_walk_rf": (G + "wstop_r_0.fbx", False),
    "mm_stop_jog_lf": (G + "rstop_l.fbx", False),
    "mm_stop_jog_rf": (G + "rstop_r.fbx", False),
    # Crouched.
    "crouch_idle": (C + "idle.fbx", True),
    "crouch_f": (C + "walk.fbx", True),
    "crouch_run_f": (C + "run.fbx", True),
    # In the air and landing: the body as the clip has it, the capsule where physics takes it.
    # In the air and landing: the clip's own travel (the take-off leaps 2.7 m ahead) goes to its
    # root, which the game does not play there; the capsule carries the body.
    "jump_loop": (F + "fall_med.fbx", True, INPLACE),
    "jump_land": (F + "low_land_stand.fbx", False, INPLACE),
    "land_heavy": (F + "high_land_stand.fbx", False, INPLACE),
    # Getting up as the body lies: on its back, face down, on either side (Character::ChooseGetUp
    # tries every "getup" and "getup_" slot against the ragdoll and plays the nearest).
    "getup": (U + "left.fbx", False),
    "getup_back": (U + "back.fbx", False),
    "getup_front": (U + "front.fbx", False),
    # Strafing, the aim held: each way at a walk and at a run (the hips back, going back and to
    # the sides on the left; ahead, going ahead and to the right).
    "walk_b": (S + "walk_bwd_180_loop.fbx", True, STRAFE),
    "walk_l": (S + "walk_bwd_-90_loop.fbx", True, STRAFE),
    "walk_r": (S + "walk_fwd_90_loop.fbx", True, STRAFE),
    "walk_fl": (S + "walk_fwd_-45_loop.fbx", True, STRAFE),
    "walk_fr": (S + "walk_fwd_45_loop.fbx", True, STRAFE),
    "walk_bl": (S + "walk_bwd_-135_loop.fbx", True, STRAFE),
    "walk_br": (S + "walk_bwd_135_loop.fbx", True, STRAFE),
    "run_b": (S + "run_bwd_180_loop.fbx", True, STRAFE),
    "run_l": (S + "run_bwd_-90_loop.fbx", True, STRAFE),
    "run_r": (S + "run_fwd_90_loop.fbx", True, STRAFE),
    "run_fl": (S + "run_fwd_-45_loop.fbx", True, STRAFE),
    "run_fr": (S + "run_fwd_45_loop.fbx", True, STRAFE),
    "run_bl": (S + "run_bwd_-135_loop.fbx", True, STRAFE),
    "run_br": (S + "run_bwd_135_loop.fbx", True, STRAFE),
    # Weapons: the hold when not aiming, the aim level, up and down (the body turns it to the
    # sides), the shot, the reload; the run that carries the rifle; the rifle crouched. The aims,
    # shots and reloads were saved facing the other way (the hands behind the back as read).
    # (The pack's pistol idle, walk and run move the gun arm alone, the other in the bind pose:
    # the pistol is held as the one-handed armed idle holds it, down at the side.)
    # The tactical pistol idle and walk: the whole body (the pistol "base" and "generic" clips move
    # the arms alone), the chest 20 degrees off ahead (the 1h idle stood 51 off).
    "pistol_idle": (W + "locomotion_armed_pistol_style_tactical/idle.fbx", True),
    "pistol_aim": (W + "weapons_pistol_base/aim_med_loop.fbx", True, STRAFE),
    "pistol_aim_up": (W + "weapons_pistol_base/aim_high_loop.fbx", True, STRAFE),
    "pistol_aim_down": (W + "weapons_pistol_base/aim_low_loop.fbx", True, STRAFE),
    "pistol_shoot": (W + "weapons_pistol_base/fire_med.fbx", False, STRAFE),
    "pistol_reload": (W + "weapons_pistol_standard_2/reload_aim.fbx", False, STRAFE),
    "pistol_walk_f": (W + "locomotion_armed_pistol_style_tactical/walk.fbx", True),
    "rifle_lower": (W + "weapons_rifle_base/idle.fbx", True),
    "rifle_aim": (W + "weapons_rifle_high_base/aim_med_loop.fbx", True, STRAFE),
    "rifle_aim_up": (W + "weapons_rifle_high_base/aim_high_loop.fbx", True, STRAFE),
    "rifle_aim_down": (W + "weapons_rifle_high_base/aim_low_loop.fbx", True, STRAFE),
    "rifle_shoot": (W + "weapons_rifle_high_base/fire_med.fbx", False, STRAFE),
    "rifle_reload": (W + "weapons_rifle_high_assault_rifle_2/reload_aim.fbx", False, STRAFE),
    "rifle_walk_f": (W + "locomotion_armed_rifle_generic/walk.fbx", True),
    "rifle_carry_run": (W + "locomotion_armed_rifle_generic/run.fbx", True),
    "rifle_crouch_idle": (W + "locomotion_armed_rifle_generic/idle_crouch.fbx", True),
    "shotgun_shoot": (W + "weapons_rifle_low_shotgun_assault/fire_med.fbx", False, STRAFE),
    "shotgun_reload": (W + "weapons_rifle_low_pump_2/reload_aim.fbx", False, STRAFE),
    # Over a wall to 0.8 m from a stand: up, down the far side, the landing. Onto a ledge: the
    # pack makes each climb for one height (0.8, 1.4, 1.8, 2.2, 2.95 m) and ends crouched on the
    # top, but for the 0.8 m step; the standing up is a second clip. Up at the very edge, the
    # pack's own standing up leaves the body over it: it stands up and steps in, walking.
    # The character picks the one nearest the real height ("_140": another height, same move).
    # The pack saves these facing away from its forward: turned about, every one goes ahead.
}
STAND_UP, WALK_ON, RUN_ON = V + "standclimbup_exit.fbx", V + "standclimbup_exit_walk.fbx", V + "run_climbup_exit_l.fbx"
CLAMBER_STAND, CLAMBER_WALK, CLAMBER_RUN = V + "clamberpose_stand.fbx", V + "clamberpose_walk.fbx", V + "clamberpose_run.fbx"
TRAV_ADD = {}  # the other heights: slots uefn.json does not have
TRAV = [
    # slot,                  file,                           obstacle, then
    ("trav_hurdle_stand",    V + "standvault_80.fbx",        0.8,  [V + "standvault_exit.fbx", F + "low_land_stand.fbx"]),
    ("trav_hurdle_run",      V + "runclimbup_80_low.fbx",    0.8,  [V + "standvault_exit.fbx", F + "low_land_run.fbx"]),
    ("trav_mantle_stand",    V + "standclimbup_80_low.fbx",  0.8,  [WALK_ON]),
    ("trav_mantle_stand_140", V + "standclimbup_140_low.fbx", 1.4, [CLAMBER_STAND]),
    ("trav_mantle_walk",     V + "walkclimbup_80.fbx",       0.8,  [CLAMBER_WALK]),
    ("trav_mantle_walk_140", V + "walkclimbup_140_low.fbx",  1.4,  [CLAMBER_WALK]),
    ("trav_mantle_run",      V + "runclimbup_80_low.fbx",    0.8,  [RUN_ON]),
    ("trav_climb_stand_180", V + "standclimbup_180_low.fbx", 1.8,  [CLAMBER_WALK]),
    ("trav_climb_stand",     V + "standclimbup_220_high.fbx", 2.2, [CLAMBER_STAND]),
    ("trav_climb_stand_295", V + "standclimbup_295_low.fbx", 2.95, [CLAMBER_STAND]),
    ("trav_climb_run_180",   V + "runclimbup_180_low.fbx",   1.8,  [CLAMBER_RUN]),
    ("trav_climb_run",       V + "runclimbup_220_high.fbx",  2.2,  [CLAMBER_RUN]),
    ("trav_climb_run_295",   V + "runclimbup_295_low.fbx",   2.95, [CLAMBER_RUN]),
]
for slot, f, h, then in TRAV:
    # Both lead feet get the same clip ("trav_mantle_stand_l", "trav_mantle_stand_l_140").
    for side in "lr":
        parts = slot.split("_")
        name = "_".join(parts[:3]) + "_" + side + ("_" + "_".join(parts[3:]) if len(parts) > 3 else "")
        opts = CLIMB + ', "obstacle": %g' % h
        if then:
            opts += ', "then": [' + ", ".join('"%s"' % t for t in then) + "]"
        (REPLACE if len(parts) == 3 else TRAV_ADD)[name] = (f, False, opts)
REPLACE.update({
    # The jump's take-off; a bullet's flinch, from the front.
    "jump_start": (J + "jump_launch_l.fbx", False, INPLACE),
    "hit_chest": (W + "combat_bullet_reactions/front_1.fbx", False, '"root": "none"'),
    "hit_head": (W + "combat_bullet_reactions/front_2.fbx", False, '"root": "none"'),
})

# Old slots taken out: the pack has no clip for them, and what the game does without them (the
# matching's other clips, the procedural turn) is what the pack's motion gives. Those read for the
# ragdoll's axes stay as "cal_<slot>".
DROP_PREFIX = ("trav_", "turn_", "mma_", "wmm_", "rifle_ao_", "pistol_ao_", "rifle_hip_ao_", "pistol_hip", "mm_start_sprint", "mm_stop_sprint", "mm_reface_sprint", "mm_refacestop_jog")
DROP = {"rifle_run", "rifle_dryfire", "pistol_dryfire", "pistol_crouch_idle", "pistol_carry_run",
        "rifle_walk_b", "rifle_walk_l", "rifle_walk_r", "pistol_walk_b", "pistol_walk_l", "pistol_walk_r",
        "rifle_crouch_walk_f", "rifle_crouch_walk_b", "rifle_crouch_walk_l", "rifle_crouch_walk_r",
        "pistol_crouch_walk_f", "pistol_crouch_walk_b", "pistol_crouch_walk_l", "pistol_crouch_walk_r",
        "rifle_carry_run_b", "rifle_carry_run_l", "rifle_carry_run_r", "pistol_carry_run_b", "pistol_carry_run_l", "pistol_carry_run_r",
        "crouch_idle_epic", "roll", "climb_1m", "knockback", "death", "pickup_table", "interact", "crouch_run_b", "crouch_run_l", "crouch_run_r", "crouch_run_fl", "crouch_run_fr", "crouch_run_bl", "crouch_run_br"}

# New slots (the code finds them by prefix: mm_, turn_).
# Ramps (CharacterSlope.cpp): the walk and the run up and down a slope, their climb taken out of the
# pose ("grade"), laid over the gait by what they do that the level walk and run of the same take
# ("_ref") do not.
SLOPE = '"grade": true, "floor": "none"'
# Fists (CharacterMelee.cpp): the three punches that follow one another, what the one punched does
# on each, and the fighting stance between them.
M = W + "melee_unarmed_core/"
ADD = {
    "punch_a": (M + "heavy_punch_a.fbx", False),
    "punch_b": (M + "heavy_punch_b.fbx", False),
    "punch_c": (M + "heavy_punch_c.fbx", False),
    "punch_hit_a": (M + "hit_heavy_punch_a.fbx", False),
    "punch_hit_b": (M + "hit_heavy_punch_b.fbx", False),
    "punch_hit_c": (M + "hit_heavy_punch_c.fbx", False),
    "punch_hit_left": (M + "melee_damage_left.fbx", False),
    "punch_hit_right": (M + "melee_damage_right.fbx", False),
    "punch_hit_back": (M + "melee_damage_back.fbx", False),
    "punch_short": (M + "short_0_punch.fbx", False),
    "punch_walk": (M + "walking_punch.fbx", False),
    "melee_idle": (W + "melee_unarmed_background/idle.fbx", True),
    "slope_walk_up": (G + "walk_up_slope.fbx", True, SLOPE),
    "slope_walk_down": (G + "walk_down_slope.fbx", True, SLOPE),
    "slope_run_up": (G + "run_up_slope.fbx", True, SLOPE),
    "slope_run_down": (G + "run_down_slope.fbx", True, SLOPE),
    "slope_walk_ref": (G + "walk.fbx", True),
    "slope_run_ref": (G + "run.fbx", True),
    "mm_stop_walk_quick_lf": (G + "wstop_quick_l_0.fbx", False),
    "mm_stop_walk_quick_rf": (G + "wstop_quick_r_0.fbx", False),
    "mm_stop_jog_quick_lf": (G + "rstop_quick_l.fbx", False),
    "mm_stop_jog_quick_rf": (G + "rstop_quick_r.fbx", False),
    # Stopping and turning round to face back the way it came, or to one side.
    "mm_refacestop_walk_l090_lf": (G + "wstop_l_-90.fbx", False),
    "mm_refacestop_walk_l180_lf": (G + "wstop_l_-180.fbx", False),
    "mm_refacestop_walk_r090_lf": (G + "wstop_l_90.fbx", False),
    "mm_refacestop_walk_r180_lf": (G + "wstop_l_180.fbx", False),
    "mm_refacestop_walk_l090_rf": (G + "wstop_r_-90.fbx", False),
    "mm_refacestop_walk_l180_rf": (G + "wstop_r_-180.fbx", False),
    "mm_refacestop_walk_r090_rf": (G + "wstop_r_90.fbx", False),
    "mm_refacestop_walk_r180_rf": (G + "wstop_r_180.fbx", False),
    "getup_right": (U + "right.fbx", False),
    # Crouched, every way: the sneaking walk (the pack has no crouched run but ahead).
    "crouch_walk_b": (K + "walk_bwd_180_loop.fbx", True, STRAFE),
    "crouch_walk_l": (K + "walk_bwd_-90_loop.fbx", True, STRAFE),
    "crouch_walk_r": (K + "walk_fwd_90_loop.fbx", True, STRAFE),
    "crouch_walk_fl": (K + "walk_fwd_-45_loop.fbx", True, STRAFE),
    "crouch_walk_fr": (K + "walk_fwd_45_loop.fbx", True, STRAFE),
    "crouch_walk_bl": (K + "walk_bwd_-135_loop.fbx", True, STRAFE),
    "crouch_walk_br": (K + "walk_bwd_135_loop.fbx", True, STRAFE),
}


def strafe_moves():
    """The strafing set's starts, stops and changes of side, as matching slots ("mma_")."""
    out = {}
    names = sorted(f[:-4] for f in os.listdir(os.path.join(ROOT, "assets", S)) if f.endswith(".fbx"))
    for n in names:
        m = re.match(r"^(walk|run)_(fwd|bwd)_(-?\d+)_(start|stop_l|stop_r)$", n)
        if m:
            gait, stance, ang, what = m.groups()
            kind = "start" if what == "start" else "stop"
            foot = "" if what == "start" else "_" + what[-1]
            out["mma_%s_%s_%s_%s%s" % (gait, kind, WAY[ang], stance, foot)] = (S + n + ".fbx", False, STRAFE_MOVE)
            continue
        m = re.match(r"^(walk|run)_trans_(fwd|bwd)_(-?\d+)_(lf|rf)_(fwd|bwd)_(-?\d+)$", n)
        if m:
            gait, s0, a0, foot, s1, a1 = m.groups()
            out["mma_%s_pivot_%s_%s_to_%s_%s_%s" % (gait, WAY[a0], s0, WAY[a1], s1, foot)] = (S + n + ".fbx", False, STRAFE_MOVE)
    return out


ADD.update(strafe_moves())
ADD.update(TRAV_ADD)

# Getting into a car and out of it (CharacterVehicle.cpp): the pack's clips for three kinds of car,
# each side. They are all saved in the car's own space (the car's middle on the ground, its front
# towards -Z, the driver's side -X): played as saved, no root taken out, no floor fix; the game
# turns that space onto the car and puts the clip's seat on the car's seat. A car takes the kind
# whose seat height is nearest its own ("car_<kind>_<d|p>_<step>").
CAR = '"root": "none", "about": "keep", "floor": "none"'
VEH = PACK + "veiculos/"
CAR_KINDS = {"std": "car_standard", "sports": "car_sports", "van": "van"}
CAR_STEPS = {
    "open": "enter_exit/d_open_out", "in": "enter_exit/get_in", "close_in": "enter_exit/d_close_in",
    "out": "enter_exit/get_out", "close_out": "enter_exit/d_close_out", "jump_out": "enter_exit/jump_out",
    "jack": "enter_exit/jack_base_attacker", "jacked": "enter_exit/jack_base_victim", "sit": "sit_drive/sit",
}
for kind, folder in CAR_KINDS.items():
    for side, who in (("d", "driver"), ("p", "passenger")):
        for step, f in CAR_STEPS.items():
            sub, name = f.split("/")
            ADD["car_%s_%s_%s" % (kind, side, step)] = (VEH + "%s_%s_%s/%s.fbx" % (folder, who, sub, name), step == "sit", CAR)
        # The driver leaning with the wheel, either way (mixed in by how far it is turned).
        if side == "d":
            ADD["car_%s_d_steer_l" % kind] = (VEH + "%s_driver_sit_drive/steer_lean_left.fbx" % folder, True, CAR)
            ADD["car_%s_d_steer_r" % kind] = (VEH + "%s_driver_sit_drive/steer_lean_right.fbx" % folder, True, CAR)

# Swimming (the character in water deeper than it stands in): treading water, the slow stroke, the
# crawl and its sprint; under water after a dive. Saved facing back the way they swim: turned about.
# Wading, waist deep: the walk and the stand of someone pushing through water.
SWIM = '"about": "turn", "floor": "none"'
N = PACK + "nadar/"
ADD.update({
    "swim_idle": (N + "swim_base/idle.fbx", True, SWIM),
    "swim_walk": (N + "swim_surface_and_dive/walk.fbx", True, SWIM),
    "swim_run": (N + "swim_surface_and_dive/run.fbx", True, SWIM),
    "swim_sprint": (N + "swim_surface_and_dive/sprint.fbx", True, SWIM),
    "swim_dive_idle": (N + "swim_surface_and_dive/dive_idle.fbx", True, SWIM),
    "swim_dive_run": (N + "swim_surface_and_dive/dive_run.fbx", True, SWIM),
    "swim_fall_in": (N + "swim_surface_and_dive/fall_to_dive_idle.fbx", False, SWIM),
    "swim_surfacing": (N + "swim_surface_and_dive/dive_surfacing.fbx", False, SWIM),
    "wade_idle": (N + "water_wading/idle.fbx", True, SWIM),
    "wade_walk": (N + "water_wading/walk.fbx", True, SWIM),
})

HEADER = """// The new pack (animacoes_fbx, the UEFN skeleton, saved from Blender with Y up) played wherever
// it has the motion; the rest as in uefn.json. Written by scripts/animset_novo.py: edit that, not
// this. "cal_<slot>": the old clip of a slot, kept only for the knee and elbow axes of the ragdoll.
"""

SLOT = re.compile(r'^(\s*)"([a-z0-9_]+)":(\s*)\{(.*)\},?\s*$')


def entry(name, file, loop, more="", indent="    "):
    # (Every clip of the pack: raised onto the floor at its first frame where it was saved under
    # it, then at each frame that still goes under; none of these climbs or goes down stairs.)
    extra = ("" if loop else ', "loop": false') + ("" if '"floor"' in more else ', "floor": "keep"') + (", " + more if more else "")
    return '%s"%s": { "file": "%s", "hinges": false%s },' % (indent, name, file, extra)


def main():
    src = open(SRC, encoding="utf-8").read().splitlines()
    out, seen = [], set()
    for line in src:
        m = SLOT.match(line)
        if m and m.group(2) not in REPLACE and (m.group(2) in DROP or m.group(2).startswith(DROP_PREFIX)):
            if '"hinges": false' not in m.group(4):
                out.append('%s"cal_%s": {%s},' % (m.group(1), m.group(2), m.group(4)))
            continue
        if not m or m.group(2) not in REPLACE:
            out.append(line)
            if line.strip().startswith('"hinges": "clean"'):
                out.append('  "speeds": { %s },' % ", ".join('"%s": %s' % kv for kv in SPEEDS.items()))
            if line.strip() == '"clips": {':
                out.extend(entry(n, *spec) for n, spec in ADD.items())
            continue
        name = m.group(2)
        seen.add(name)
        spec = REPLACE[name]
        out.append(entry(name, spec[0], spec[1], spec[2] if len(spec) > 2 else "", m.group(1)))
        if '"hinges": false' not in m.group(4):
            out.append('%s"cal_%s": {%s},' % (m.group(1), name, m.group(4)))
    missing = set(REPLACE) - seen
    if missing:
        raise SystemExit("slots not in uefn.json: %s" % ", ".join(sorted(missing)))
    for _, spec in list(REPLACE.items()) + list(ADD.items()):
        path = os.path.normpath(os.path.join(ROOT, "assets", spec[0]))
        if not os.path.isfile(path):
            raise SystemExit("missing clip: " + path)
    body = "\n".join(l for l in out if not l.startswith("//"))
    open(OUT, "w", encoding="utf-8", newline="\n").write(HEADER + body + "\n")
    print("wrote", OUT, "replaced", len(REPLACE), "added", len(ADD))


if __name__ == "__main__":
    main()
