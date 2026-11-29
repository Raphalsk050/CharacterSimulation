#!/usr/bin/env python3
"""Breaks one check down by joint / part and by what was happening: python bodylab_break.py <check> <tag> [<tag> ...]"""
import collections
import os
import re
import sys

import bodylab as B


def main():
    code, tags = sys.argv[1], sys.argv[2:]
    for tag in tags:
        d = os.path.join(B.TRACES, tag)
        who, when = collections.Counter(), collections.Counter()
        for f in sorted(os.listdir(d)):
            if not f.endswith(".trc"):
                continue
            tr = B.Trace(os.path.join(d, f))
            tr.ch()
            for x in B.check(tr):
                if x.code != code:
                    continue
                who[x.text.split()[0] if code != "swing_too_fast" else "foot"] += 1
                m = re.search(r"at '([^']+)'|in (\w+)", x.text)
                when[(m.group(1) or m.group(2)) if m else f"{x.t0:.1f}"[:3]] += 1
        print(f"{tag}: {code} by joint: " + " ".join(f"{k}:{v}" for k, v in who.most_common(14)))
        print(f"{tag}: {code} by moment: " + " ".join(f"{k}:{v}" for k, v in when.most_common(12)))


if __name__ == "__main__":
    main()
