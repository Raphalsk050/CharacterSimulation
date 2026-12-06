"""Writes assets/animsets/cover.json: the cover clips of the new pack (animacoes_fbx/cobertura),
added to a set by "include": ["cover.json"] (uefn.json and novo.json have it).

Slots: cover_<hold>_<height>_<what>_<side>
  hold    u (empty hands, the pack's "core"/"unarmed"), 1h (pistol), 2h (rifle)
  height  high (stand behind it), low (crouch behind it)
  what    idle, walk (along the wall), corner (at the cover's end)
  side    l, r: the way the body looks along the wall
How the pack has them (loco_tests clips -bones <slot>): the idles and corners stand with the back to
the wall, the wall at the root's +X, looking along -Z (l) or +Z (r); the walks go along the root's
+Z facing the way they go. The 1h clips move the arms alone (the legs and spine rest): they are laid
over the empty-handed ones. Police use the same slots.

Usage: python scripts/animset_cover.py
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "assets", "animsets", "cover.json")
P = "source/animacoes_fbx/cobertura/"

HOLDS = {"u": "core", "1h": "1h", "2h": "2h"}
IDLES = {"u": "unarmed", "1h": "1h", "2h": "2h"}


def clips():
    out = {}
    for hold, pack in HOLDS.items():
        for h in ("high", "low"):
            for s in "lr":
                base = "cover_%s_%s_%%s_%s" % (hold, h, s)
                out[base % "idle"] = ("cover_move_base_%s/%s_idle_%s.fbx" % (pack, h, s), True)
                out[base % "walk"] = ("cover_move_base_%s/%s_walk_%s.fbx" % (pack, h, s), True)
                out[base % "corner"] = ("cover_idles_%s_%s_a/idle_%s_corner.fbx" % (IDLES[hold], h, s), True)
    return out


def main():
    lines = []
    for name, (f, loop) in clips().items():
        path = os.path.normpath(os.path.join(ROOT, "assets", P + f))
        if not os.path.isfile(path):
            raise SystemExit("missing clip: " + path)
        extra = "" if loop else ', "loop": false'
        lines.append('    "%s": { "file": "%s%s", "hinges": false%s, "floor": "keep" }' % (name, P, f, extra))
    text = ("// The cover clips (animacoes_fbx/cobertura), added to a set by \"include\". Written by\n"
            "// scripts/animset_cover.py: edit that, not this.\n{\n  \"clips\": {\n" + ",\n".join(lines) + "\n  }\n}\n")
    open(OUT, "w", encoding="utf-8", newline="\n").write(text)
    print("wrote", OUT, len(lines), "clips")


if __name__ == "__main__":
    main()
