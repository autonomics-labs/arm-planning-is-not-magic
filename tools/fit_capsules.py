"""Fit capsule collision proxies to a UR arm's collision meshes, with the method #86 used for the UR5.

    python tools/fit_capsules.py robots/ur3e/ur3e.urdf            # print the fit
    python tools/fit_capsules.py robots/ur3e/ur3e.urdf --write    # write it into the URDF's <collision> elements

One method for every arm. It works in the zero pose: capsules move with their links, so a fit there holds everywhere.
1. Chain capsules, one radius per link: the tube around the link's bone segment. On a long segment (the upper arm,
   the forearm) only the middle 60 % counts, because the joint housings at its ends are step 3's job. That is how #86
   measured the UR5's upper-arm tube (58.7 mm mid-span). ``fit(urdf, chain_radii=...)`` takes given radii instead,
   as #86 kept the UR5's other radii.
2. Where a link's mesh sticks out by at most 3 mm at a joint, the neighbouring capsule's end ball there grows to cover
   it, instead of a housing, which would face a link two joints away and can make ordinary poses self-collide.
3. Joint housings: whatever still sticks out is grouped by its nearest joint, and each group gets the smallest-volume
   capsule that holds it (#86's search, from arm-simplify-2's housings.py: axes from PCA and the link's x, y and z,
   through the group's centroid or the joint, 46 lengths).
Radii round up to the next millimetre. "Inside" means every vertex, face centre and edge midpoint of the mesh: the set
tests/test_ur5_meshes.py checks for every arm, with this file's ``uncovered``.

The UR5's capsules are #86's committed values. Given those chain radii, this tool finds the same six housings on the
same joints and axes, with radii within 3 mm (#86 searched sampled surface points with a 0.5 mm tolerance, then
rounded radii up by hand; tests/test_fit_capsules.py pins the comparison). Refitting the UR5 would re-baseline every
number #86 regenerated, so --write refuses robots/ur5/ur5.urdf.
"""

import argparse
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.kinematics.urdf_kinematics import URDFKinematics, _origin, connector_radius  # noqa: E402
from core.robot_model import URDFRobotModel  # noqa: E402

CAPSULE_LINKS = URDFRobotModel.CAPSULE_LINKS   # which link each of the 8 chain capsules rides on (3 = the connector)
OWN_CAPSULE = {0: 0, 1: 1, 2: 2, 3: 4, 4: 5, 5: 6, 6: 7}   # the chain capsule whose radius each link's tube sets
MID_SPAN = 0.2                                 # on a long segment, the tube is measured on t in [0.2, 0.8]
LONG = 0.2                                     # metres: what counts as a long segment
GROW_MAX = 0.003                               # step 2: grow a neighbour's end ball by at most 3 mm
UR5_URDF = Path(__file__).resolve().parents[1] / "robots" / "ur5" / "ur5.urdf"


def read_stl(path):
    """Triangles ``(N, 3, 3)`` of a binary STL: 80-byte header, uint32 count, then 50 bytes per triangle."""
    raw = Path(path).read_bytes()
    count = int(np.frombuffer(raw, np.uint32, 1, 80)[0])
    record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    return np.frombuffer(raw, record, count, 84)["vertices"].astype(float)


def mesh_points(urdf, link):
    """Vertices, face centres and edge midpoints of the link's collision mesh, in the link frame."""
    visual = ET.parse(urdf).getroot().find(f"link[@name='{link}']/visual")
    mesh = Path(visual.find("geometry/mesh").get("filename"))
    if mesh.suffix.lower() != ".stl":                 # a display-only DAE: its collision STL, in the same frame
        mesh = Path("meshes/collision") / (mesh.stem + ".stl")
    triangles = read_stl(Path(urdf).parent / mesh)
    local = np.vstack([triangles.reshape(-1, 3), triangles.mean(axis=1)]
                      + [(triangles[:, i] + triangles[:, (i + 1) % 3]) / 2 for i in range(3)])
    T = _origin(visual.find("origin"))
    return local @ T[:3, :3].T + T[:3, 3]


def segment_distance(points, a, b):
    """Distance of each point to segment ab, and each point's projection parameter t (unclamped)."""
    d = b - a
    t = (points - a) @ d / max(d @ d, 1e-300)
    return np.linalg.norm(points - (a + np.clip(t, 0, 1)[:, None] * d), axis=1), t


def link_capsules(P, radii, housings, link):
    """The capsules rigidly attached to ``link`` (index 0-6), as world segments ``(a, b, r)`` in the pose P was taken
    in: its chain capsules, the end balls its neighbours' chain capsules put on its joints, and its housings."""
    own = [k for k, owner in enumerate(CAPSULE_LINKS) if owner == link]
    joints = [P[k + e] for k in own for e in (0, 1)]
    capsules = [(P[k], P[k + 1], radii[k]) for k in own]
    for k, owner in enumerate(CAPSULE_LINKS):
        if abs(owner - link) == 1:
            capsules += [(end, end, radii[k]) for end in (P[k], P[k + 1]) if any(np.allclose(end, j) for j in joints)]
    return capsules + [(a, b, r) for owner, a, b, r in housings if owner == link]


def uncovered(points, capsules):
    """How far each point is outside the nearest capsule [m]: <= 0 means inside one."""
    gap = np.full(len(points), np.inf)
    for a, b, r in capsules:
        gap = np.minimum(gap, segment_distance(points, a, b)[0] - r)
    return gap


def ceil_mm(r):
    return math.ceil(r * 1000 - 1e-9) / 1000


def fit(urdf, chain_radii=None):
    """Fit an arm. Returns ``(frames, P, radii, housings)`` in the zero pose; housings are ``(link, a, b, r)``."""
    kin = URDFKinematics(urdf)
    frames = kin.link_transforms(np.zeros(6))
    P = np.asarray(kin.link_positions(np.zeros(6)))
    names = list(frames)[:7]
    world = {name: mesh_points(urdf, name) @ frames[name][:3, :3].T + frames[name][:3, 3] for name in names}
    if chain_radii is not None:
        radii = np.array(chain_radii, dtype=float)
    else:                                                       # step 1: the tube of each link
        radii = np.zeros(8)
        for link, k in OWN_CAPSULE.items():
            dist, t = segment_distance(world[names[link]], P[k], P[k + 1])
            lo, hi = (MID_SPAN, 1 - MID_SPAN) if np.linalg.norm(P[k + 1] - P[k]) > LONG else (0.0, 1.0)
            radii[k] = ceil_mm(dist[(t >= lo) & (t <= hi)].max())
        radii[3] = connector_radius(radii)

    housings = []
    for link, name in enumerate(names):
        W = world[name]
        own = [k for k, owner in enumerate(CAPSULE_LINKS) if owner == link]
        joints = np.unique(np.array([P[k + e] for k in own for e in (0, 1)]).round(9), axis=0)
        for _ in range(6):                                      # a few rounds, until nothing sticks out
            out = W[uncovered(W, link_capsules(P, radii, housings, link)) > 0]
            if not len(out):
                break
            grown = False                                       # step 2
            for k, owner in enumerate(CAPSULE_LINKS):
                if abs(owner - link) != 1 or k == 3:            # the connector follows its neighbours
                    continue
                for end in (P[k], P[k + 1]):
                    need = np.linalg.norm(out - end, axis=1).max()
                    if any(np.allclose(end, j) for j in joints) and need <= radii[k] + GROW_MAX:
                        radii[k] = ceil_mm(need)
                        radii[3] = connector_radius(radii)
                        grown = True
                        break
                if grown:
                    break
            if grown:
                continue
            nearest = np.linalg.norm(out[:, None] - joints[None], axis=2).argmin(axis=1)
            for j in np.unique(nearest):                        # step 3
                U = out[nearest == j]
                axes = [frames[name][:3, i] for i in range(3)]
                if len(U) >= 3:
                    axes.append(np.linalg.svd(U - U.mean(axis=0))[2][0])
                best = None
                for centre in (U.mean(axis=0), joints[j]):
                    for u in axes:
                        s = (U - centre) @ u
                        for shrink in np.linspace(0, 0.9, 46):
                            lo = s.min() + shrink * (s.max() - s.min()) / 2
                            hi = s.max() - shrink * (s.max() - s.min()) / 2
                            a, b = centre + lo * u, centre + hi * u
                            r = segment_distance(U, a, b)[0].max()
                            volume = math.pi * r * r * (hi - lo) + 4 / 3 * math.pi * r ** 3
                            if best is None or volume < best[0]:
                                best = (volume, a, b, r)
                _, a, b, r = best
                if np.linalg.norm(b - a) < 1e-4:                # a ball: give it a 0.1 mm axis
                    b = a + 1e-4 * axes[2]
                housings.append((link, a, b, ceil_mm(r)))
        left = uncovered(W, link_capsules(P, radii, housings, link)).max()
        assert left <= 0, f"{name}: mesh still sticks out by {left * 1000:.2f} mm"
    return frames, P, radii, housings


def _cylinder(T_link, a, b, r, name=None):
    """A <collision> cylinder along world segment ab (zero pose), expressed in the link frame."""
    inv = np.linalg.inv(T_link)
    a, b = inv[:3, :3] @ a + inv[:3, 3], inv[:3, :3] @ b + inv[:3, 3]
    u = (b - a) / np.linalg.norm(b - a)
    # Build the frame so its x axis has no z component (or nearly none): then pitch stays away from +-90 degrees,
    # where roll and yaw can't be told apart, and the rpy below reads back as exactly this axis.
    x = np.cross(u, [0, 0, 1] if abs(u[2]) < 0.9 else [1, 0, 0])
    x /= np.linalg.norm(x)
    R = np.column_stack((x, np.cross(u, x), u))
    roll, pitch, yaw = (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))),
                        math.atan2(R[1, 0], R[0, 0]))
    c = (a + b) / 2
    fmt = lambda v: f"{0.0 if abs(v) < 5e-10 else round(v, 6):.6g}"  # noqa: E731
    tag = f' name="{name}"' if name else ""
    return (f'    <collision{tag}>\n      <origin xyz="{" ".join(fmt(v) for v in c)}" rpy="{" ".join(fmt(v) for v in (roll, pitch, yaw))}"/>\n'
            f'      <geometry>\n        <cylinder radius="{r:.3f}" length="{fmt(np.linalg.norm(b - a))}"/>\n      </geometry>\n'
            f'    </collision>\n')


def collision_xml(frames, P, radii, housings):
    """``{link: xml}``: each link's chain cylinder, then its housings."""
    xml = {}
    for link, name in enumerate(list(frames)[:7]):
        k = OWN_CAPSULE[link]
        parts = ["    <!-- Capsules fitted by tools/fit_capsules.py: every vertex of the collision mesh is inside -->\n",
                 _cylinder(frames[name], P[k], P[k + 1], radii[k])]
        for n, (_, a, b, r) in enumerate([h for h in housings if h[0] == link]):
            parts.append(_cylinder(frames[name], a, b, r, f"housing_{name.removesuffix('_link')}_{n + 1}"))
        xml[name] = "".join(parts)
    return xml


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("urdf")
    parser.add_argument("--write", action="store_true", help="replace the links' <collision> elements in the URDF")
    args = parser.parse_args(argv)
    if args.write and Path(args.urdf).resolve() == UR5_URDF:
        parser.error("robots/ur5/ur5.urdf keeps #86's committed capsules: refitting it would re-baseline every "
                     "number #86 regenerated (see this file's docstring)")
    frames, P, radii, housings = fit(args.urdf)
    names = list(frames)[:7]
    print("chain radii [m]:", radii.round(3).tolist())
    for link, a, b, r in housings:
        print(f"housing on {names[link]:15s} length {np.linalg.norm(b - a) * 1000:6.1f} mm, radius {r * 1000:.0f} mm")
    if not args.write:
        return
    text = Path(args.urdf).read_text()
    for name, block in collision_xml(frames, P, radii, housings).items():
        link = re.search(rf'<link name="{name}">.*?</link>', text, re.S)
        body = re.sub(r"[ \t]*<!-- (COLLISION:|Capsules fitted)[^>]*-->\n|[ \t]*<collision[^>]*>.*?</collision>\n", "",
                      link.group(0), flags=re.S)
        if "    </visual>\n" not in body:
            raise ValueError(f"{name}: expected a <visual> element to put the capsules after")
        body = body.replace("    </visual>\n", "    </visual>\n" + block, 1)
        text = text.replace(link.group(0), body)
    Path(args.urdf).write_text(text)
    print("wrote", args.urdf)


if __name__ == "__main__":
    main()
