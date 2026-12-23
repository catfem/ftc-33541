"""Makes 33541_biobuzz.fmap, a BIOBUZZ field map for Limelight:   python tools/limelight/make_fmap.py

There is no official one (23 Dec 2026): the tags are under the hive cells and move when a hive tips. A map can hold each tag in one
place only, so this one has ALL FOUR CELLS UP. That is right for every tag a camera sees that looks up at a hive from its raised end; a
cell that is down is shown (and used by Limelight) in the wrong place. The robot's code doesn't need the map: it reads each tag
and finds out by its height whether the cell is up (subsystems/HiveTags, the same numbers as here).

Limelight's format: metres, middle of the field = 0; the matrix's first column is the way the tag faces, the third its upper edge.
FTC coordinates: +x towards the audience, +y towards blue.
"""
import json, math, os

IN = 0.0254
PIVOT, OUT, BELOW, TILT = 43.95, 42.91 / 2 - (9.938 - 2.75), 1.42, math.radians(30)
ALONG, HIVE_Y = [-6.5, -2.75, 2.75, 6.5], 12.75

def tag(i):
    side = 1 if 34 <= i <= 41 else -1
    c, s = math.cos(TILT), math.sin(TILT)
    x, y, z = side * (OUT * c + BELOW * s), (-HIVE_Y if i < 38 else HIVE_Y) + side * ALONG[(i - 30) % 4], PIVOT + OUT * s - BELOW * c
    face, top = (side * s, 0, -c), (side * c, 0, s)                    # down and out; the bottom edge is towards the middle
    left = (top[1] * face[2] - top[2] * face[1], top[2] * face[0] - top[0] * face[2], top[0] * face[1] - top[1] * face[0])
    m = [[face[k], left[k], top[k], (x, y, z)[k] * IN] for k in range(3)] + [[0, 0, 0, 1]]
    return {"family": "apriltag3_36h11_classic", "id": i, "size": 82.55, "transform": [round(v, 6) + 0.0 for r in m for v in r], "unique": 1}

if __name__ == "__main__":
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "33541_biobuzz.fmap")
    with open(path, "w", newline="\n") as f:
        json.dump({"type": "ftc", "fieldlength": 3.5814, "fieldwidth": 3.5814, "fiducials": [tag(i) for i in range(30, 46)]}, f, indent=1)
    print(path)
    for i in (30, 34, 38, 42):
        print(i, [round(v / IN, 2) for v in tag(i)["transform"][3::4][:3]])
