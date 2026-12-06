"""Writes the body-carrying clips of the new pack (animacoes_fbx/carregar_corpos) as a test set:
  assets/animsets/corpos.json       the clips alone, for "include"
  assets/animsets/novo_corpos.json  novo.json + cover.json + corpos.json (LOCO_ANIMSET=animsets/novo_corpos.json)

Only the clips that passed the audit of 2026-12-06 (animacoes_fbx/_pendentes.txt). Left out: the
ko_* (frozen, the body_search pose), support_injured_*, pull_from_trunk_*, drag_into_vehicle_*.

Pairs are named body_<action>_carrier / body_<action>_victim. Both clips of a pair were saved from
one scene: with "root": "none" and "about": "keep" each keeps the scene's origin (the root bone
stays there in every file; the bodies move on the pelvis), so the two played at the same place and
time hold each other as they did in the scene. No floor fix on pairs: it would move one partner
and not the other (victims dip 2-7 cm under the floor).

Usage: python scripts/animset_corpos.py
"""
import json
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SETS = os.path.join(ROOT, "assets", "animsets")
P = "source/animacoes_fbx/carregar_corpos/"

# slot suffix: (carrier file, victim file)
PAIRS = {
    "carry_back_a": ("body_carry_on_back/carry_on_back_a_carrier", "body_carry_on_back/carry_on_back_a_carried"),
    "carry_back_b": ("body_carry_on_back/carry_on_back_b_carrier", "body_carry_on_back/carry_on_back_b_carried"),
    "drag": ("body_drag_and_pickup/drag_body_carrier", "body_drag_and_pickup/drag_body_victim"),
    "pickup_back": ("body_drag_and_pickup/pickup_body_back_carrier", "body_drag_and_pickup/pickup_body_back_victim"),
    "pickup_front": ("body_drag_and_pickup/pickup_body_front_carrier", "body_drag_and_pickup/pickup_body_front_victim"),
    "pickup_left": ("body_drag_and_pickup/pickup_body_left_carrier", "body_drag_and_pickup/pickup_body_left_victim"),
    "pickup_right": ("body_drag_and_pickup/pickup_body_right_carrier", "body_drag_and_pickup/pickup_body_right_victim"),
    "putdown": ("body_drag_and_pickup/putdown_body_carrier", "body_drag_and_pickup/putdown_body_victim"),
    "lift_ally": ("body_lift_ally/lift_ally_carrier", "body_lift_ally/lift_ally_lifted"),
    "lift_ground": ("body_lift_up_from_ground/lift_up_from_ground_carrier", "body_lift_up_from_ground/lift_up_from_ground_victim"),
    # The body is one held pose (0.33 s) on the shoulder; the carrier stands with it for 103 s.
    "fireman": ("body_fireman_carry_carrier/fireman_carry_shoulder_carrier", "body_fireman_carry_victim/fireman_carry_shoulder_body"),
    # The body lies still about 1 m up (on a table or a car's bonnet); the searcher reaches it there.
    "search": ("body_search_and_collapse/character_search", "body_search_and_collapse/body_search"),
}

# Single clips: slot -> (file, extra options)
SINGLES = {
    # Walking up to a body, ending where a pickup starts: root motion as any start or stop.
    "body_approach_back_a": ("body_pickup_approach/pickup_approach_back_a", {}),
    "body_approach_back_b": ("body_pickup_approach/pickup_approach_back_b", {}),
    "body_approach_front": ("body_pickup_approach/pickup_approach_front", {}),
    "body_approach_left": ("body_pickup_approach/pickup_approach_left", {}),
    "body_approach_right": ("body_pickup_approach/pickup_approach_right", {}),
    # A body dragged along the floor with no one drawn dragging it; dips 5 cm under the floor.
    "body_floor_drag": ("body_floor_drag/floor_drag_body", {"floor": "keep"}),
    # Held poses of a body on the ground; b lies 13 cm under the floor.
    "body_dead_a": ("body_dead_ground_pose_a/dead_body_ground_idle", {"root": "none"}),
    "body_dead_b": ("body_dead_ground_pose_b/dead_body_pose", {"root": "none", "floor": "lift"}),
}


def entry(name, f, opts):
    path = os.path.join(ROOT, "assets", os.path.normpath(P + f + ".fbx"))
    if not os.path.isfile(path):
        raise SystemExit("missing clip: " + path)
    extra = "".join(', "%s": "%s"' % (k, v) for k, v in opts.items())
    return '    "%s": { "file": "%s%s.fbx", "hinges": false, "loop": false%s }' % (name, P, f, extra)


def novo_header():
    """model, hinges and speeds of novo.json: an included file gives its clips only."""
    text = open(os.path.join(SETS, "novo.json"), encoding="utf-8").read()
    text = re.sub(r"^\s*//.*$", "", text, flags=re.M)
    j = json.loads(text)
    return j["model"], j.get("hinges"), j.get("speeds", {})


def main():
    lines = []
    for action, (carrier, victim) in PAIRS.items():
        pair = {"root": "none", "about": "keep"}
        lines.append(entry("body_%s_carrier" % action, carrier, pair))
        lines.append(entry("body_%s_victim" % action, victim, pair))
    for name, (f, opts) in SINGLES.items():
        lines.append(entry(name, f, opts))
    text = ("// The body-carrying clips (animacoes_fbx/carregar_corpos), added to a set by \"include\".\n"
            "// Written by scripts/animset_corpos.py: edit that, not this.\n{\n  \"clips\": {\n" + ",\n".join(lines) + "\n  }\n}\n")
    open(os.path.join(SETS, "corpos.json"), "w", encoding="utf-8", newline="\n").write(text)

    model, hinges, speeds = novo_header()
    head = {"model": model}
    if hinges:
        head["hinges"] = hinges
    if speeds:
        head["speeds"] = speeds
    body = ",\n".join('  "%s": %s' % (k, json.dumps(v)) for k, v in head.items())
    test = ("// Test set: novo.json with the body-carrying clips (corpos.json). Written by\n"
            "// scripts/animset_corpos.py. LOCO_ANIMSET=animsets/novo_corpos.json\n{\n" + body +
            ',\n  "include": ["novo.json", "cover.json", "corpos.json"]\n}\n')
    open(os.path.join(SETS, "novo_corpos.json"), "w", encoding="utf-8", newline="\n").write(test)
    print("wrote corpos.json", len(lines), "clips, and novo_corpos.json")


if __name__ == "__main__":
    main()
