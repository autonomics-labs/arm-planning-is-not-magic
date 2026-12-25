"""Forward kinematics and collision proxies from the bundled URDF.

Parse static geometry once, then walk the chain with ordinary matrix products.
FK, analytic IK, joint limits and visualizers all use these same joint frames.
"""

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from functools import cached_property, lru_cache
from itertools import product
from pathlib import Path

import numpy as np

DEFAULT_URDF_PATH = Path(__file__).resolve().parents[2] / 'robots/ur5/ur5.urdf'


def _rpy_to_matrix(roll, pitch, yaw):
    """URDF rotation convention: Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cx, cy, cz = np.cos(roll), np.cos(pitch), np.cos(yaw)
    sx, sy, sz = np.sin(roll), np.sin(pitch), np.sin(yaw)
    return np.array([
        [cz*cy, cz*sy*sx - sz*cx, cz*sy*cx + sz*sx],
        [sz*cy, sz*sy*sx + cz*cx, sz*sy*cx - cz*sx],
        [-sy, cy*sx, cy*cx],
    ])


def _axis_rotation(axis, angle):
    """Rodrigues' rotation formula for a unit axis."""
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    t = 1-c
    return np.array([
        [t*x*x+c, t*x*y-s*z, t*x*z+s*y],
        [t*x*y+s*z, t*y*y+c, t*y*z-s*x],
        [t*x*z-s*y, t*y*z+s*x, t*z*z+c],
    ])


def _transform(xyz, rotation):
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = xyz
    return transform


def _vector(element, name, default='0 0 0'):
    value = np.fromstring(element.get(name, default) if element is not None else default, sep=' ')
    if value.shape != (3,) or not np.isfinite(value).all():
        raise ValueError(f'URDF {name} must contain three finite numbers')
    return tuple(value)


def _origin(element):
    return _transform(_vector(element, 'xyz'), _rpy_to_matrix(*_vector(element, 'rpy')))


@dataclass(frozen=True)
class Joint:
    """A static URDF joint record shared by FK and analytic IK."""

    name: str
    child: str
    xyz: tuple
    rpy: tuple
    axis: tuple
    lower: float
    upper: float
    origin: np.ndarray


@lru_cache(maxsize=16)
def _read_urdf(path):
    root = ET.parse(path).getroot()
    # Follow parent links rather than relying on XML element order.
    chain = []
    parent = 'base_link'
    while parent != 'ee_link':
        candidates = [joint for joint in root.findall('joint')
                      if joint.find('parent').get('link') == parent]
        if len(candidates) != 1 or len(chain) >= 7:
            raise ValueError('Expected one UR joint chain from base_link to ee_link')
        element = candidates[0]
        kind = element.get('type')
        if kind != ('revolute' if len(chain) < 6 else 'fixed'):
            raise ValueError('Expected six revolute joints followed by a fixed tool joint')
        origin = element.find('origin')
        axis = _vector(element.find('axis'), 'xyz', '1 0 0')
        if not np.isclose(np.linalg.norm(axis), 1):
            raise ValueError('URDF joint axes must be unit vectors')
        limit = element.find('limit')
        lower = float(limit.get('lower')) if limit is not None else 0.
        upper = float(limit.get('upper')) if limit is not None else 0.
        if kind == 'revolute' and (not np.isfinite([lower, upper]).all() or lower >= upper):
            raise ValueError('Revolute joints need finite ordered limits')
        transform = _origin(origin)
        transform.setflags(write=False)
        parent = element.find('child').get('link')
        chain.append(Joint(element.get('name'), parent, _vector(origin, 'xyz'),
                           _vector(origin, 'rpy'), axis, lower, upper, transform))
    if len(chain) != 7:
        raise ValueError('Expected six revolute joints and a fixed tool joint')
    return root, tuple(chain)


@lru_cache(maxsize=16)
def _read_chain(path, tip_link):
    """Any serial chain of revolute joints, from the URDF's root link to ``tip_link`` (#157).

    Fixed joints fold into the next revolute joint's origin, or into the tool transform after the last one, so the
    chain is the revolute joints plus a final fixed "tool" record whose child is ``tip_link``. Branches off the chain
    (a gripper's jaw) are not part of it. Returns ``(root, base_link, chain)``.
    """
    root = ET.parse(path).getroot()
    links = [link.get('name') for link in root.findall('link')]
    if tip_link not in links:
        raise ValueError(f'{Path(path).name} has no link {tip_link!r}; its links are: {", ".join(links)}')
    parent_joint = {joint.find('child').get('link'): joint for joint in root.findall('joint')}
    path_joints, link = [], tip_link
    while link in parent_joint:
        path_joints.append(parent_joint[link])
        link = parent_joint[link].find('parent').get('link')
    base_link = link
    chain, pending = [], np.eye(4)
    for element in reversed(path_joints):
        kind, name = element.get('type'), element.get('name')
        transform = pending @ _origin(element.find('origin'))
        if kind == 'fixed':
            pending = transform
            continue
        if kind not in ('revolute', 'continuous'):
            raise ValueError(f'Joint {name!r} is {kind}: only revolute, continuous and fixed joints are supported')
        axis = _vector(element.find('axis'), 'xyz', '1 0 0')
        if not np.isclose(np.linalg.norm(axis), 1):
            raise ValueError('URDF joint axes must be unit vectors')
        if kind == 'continuous':
            lower, upper = -np.pi, np.pi
        else:
            limit = element.find('limit')
            lower = float(limit.get('lower')) if limit is not None else np.nan
            upper = float(limit.get('upper')) if limit is not None else np.nan
            if not np.isfinite([lower, upper]).all() or lower >= upper:
                raise ValueError(f'Joint {name!r}: revolute joints need finite ordered limits')
        transform.setflags(write=False)
        chain.append(Joint(name, element.find('child').get('link'), tuple(transform[:3, 3]), None, axis,
                           lower, upper, transform))
        pending = np.eye(4)
    if not chain:
        raise ValueError(f'No revolute joint between {base_link!r} and {tip_link!r}')
    pending.setflags(write=False)
    return root, base_link, tuple(chain) + (Joint('tool', tip_link, tuple(pending[:3, 3]), None, (0., 0., 0.),
                                                  0., 0., pending),)


class URDFKinematics:
    """A robot arm's joint chain (the UR5 by default), including the literal RPY precision stored in the URDF.

    Without ``tip_link``, the URDF must have the UR layout: six revolute joints from ``base_link`` to a fixed
    ``ee_link`` (robots/ur5/, robots/ur3e/, robots/ur10e/, or a teaching copy with changed lengths or limits). With
    ``tip_link``, it may be any serial chain of revolute joints from the URDF's root link to that link (the SO-101:
    five joints to ``gripper_frame_link``, #157). Static XML records are cached per resolved path; configurations
    are not.
    """

    def __init__(self, urdf_path=None, tip_link=None):
        self.urdf_path = Path(urdf_path or DEFAULT_URDF_PATH).resolve()
        self.tip_link = tip_link
        if tip_link is None:                                 # the UR layout
            _, chain = _read_urdf(self.urdf_path)
            base_link = 'base_link'
        else:
            _, base_link, chain = _read_chain(self.urdf_path, tip_link)
        self.joints = chain[:-1]
        self._tool = chain[-1]
        self._frame_names = [base_link, *(joint.child for joint in chain)]
        self._identity = np.eye(4)
        self._origins = np.array([joint.origin for joint in self.joints])
        self._sine_terms = np.zeros_like(self._origins)
        self._cosine_terms = np.zeros_like(self._origins)
        # Rodrigues: R(q) = I + sin(q) K + (1-cos(q)) (aa^T-I),
        # where K v = a cross v. Absorb the fixed URDF origin rotations
        # now, so each collision query only evaluates sin/cos once per joint.
        for i, joint in enumerate(self.joints):
            x, y, z = joint.axis
            cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            origin_rotation = joint.origin[:3, :3]
            self._sine_terms[i, :3, :3] = origin_rotation @ cross
            self._cosine_terms[i, :3, :3] = origin_rotation @ (np.outer(joint.axis, joint.axis)-np.eye(3))
        if tip_link is None:
            elbow_xyz = self.joints[2].xyz
            self._upper_arm_end = np.array([elbow_xyz[0], 0, elbow_xyz[2], 1])
        else:
            self._point_frames, self._point_offsets, self.capsule_links = _chain_point_plan(self._origins,
                                                                                            self._tool.origin)

    @property
    def is_ur_layout(self):
        """True for the UR joint chain, which the closed-form IK (URKinematics) solves exactly."""
        return self.tip_link is None

    @property
    def robot_name(self):
        """The ``<robot name="...">`` of the URDF, e.g. 'ur5'."""
        if self.tip_link is not None:
            return _read_chain(self.urdf_path, self.tip_link)[0].get('name')
        return _read_urdf(self.urdf_path)[0].get('name')

    @property
    def tool_transform(self):
        return self._tool.origin.copy()

    def joint_limits(self):
        return (np.array([joint.lower for joint in self.joints]),
                np.array([joint.upper for joint in self.joints]))

    def _chain_transforms(self, q):
        """Walk the chain once; callers choose frames, positions or just EE."""
        q = np.asarray(q, dtype=float)
        if q.shape != (len(self.joints),) or not np.isfinite(q).all():
            raise ValueError(f'Joint configuration must be a finite ({len(self.joints)},) vector')
        local = (self._origins + np.sin(q)[:, None, None]*self._sine_terms
                 + (1-np.cos(q))[:, None, None]*self._cosine_terms)
        frames = np.empty((len(self._frame_names), 4, 4))
        frames[0] = self._identity
        # out= writes each product straight into its slot: no temporary 4x4 per joint.
        for i, transform in enumerate(local, start=1):
            np.matmul(frames[i-1], transform, out=frames[i])
        np.matmul(frames[-2], self._tool.origin, out=frames[-1])
        return frames

    def link_transforms(self, q):
        """Return world transforms keyed by the URDF link names."""
        return dict(zip(self._frame_names, self._chain_transforms(q)))

    def forward_kinematics(self, q):
        return self._chain_transforms(q)[-1]

    def jacobian(self, q, frames=None):
        """The 6 x n geometric Jacobian at ``q``: rows are the tool's linear then angular velocity (world frame),
        column i is joint i's axis z_i and z_i x (p_tool - p_i): chapter 02's construction, for any revolute chain."""
        frames = self._chain_transforms(q) if frames is None else frames
        tool = frames[-1, :3, 3]
        J = np.empty((6, len(self.joints)))
        for i, joint in enumerate(self.joints):
            z = frames[i + 1, :3, :3] @ np.asarray(joint.axis)
            J[:3, i] = np.cross(z, tool - frames[i + 1, :3, 3])
            J[3:, i] = z
        return J

    def link_positions(self, q):
        """Nine capsule points: base through EE, including the elbow connector.

        The extra upper-arm end separates the long arm from the lateral elbow
        offset. Its length comes from the elbow origin, not another dimension.
        """
        return self._chain_points(self._chain_transforms(q))

    def _chain_points(self, frames):
        """The nine chain points from the chain's frames: the one place they are built, so the
        collision checker (capsule_segments) and everything else always agree."""
        if self.tip_link is not None:                        # any other chain: the points _chain_point_plan chose
            return np.einsum('kij,kj->ki', frames[self._point_frames], self._point_offsets)[:, :3]
        arm_end = frames[2] @ self._upper_arm_end
        # Insert the extra upper-arm end between upper_arm and forearm.
        return np.concatenate((frames[:3, :3, 3], arm_end[None, :3], frames[3:, :3, 3]))

    @property
    def link_radii(self):
        """Capsule radii enclosing Universal Robots' collision meshes, together with the
        housings (tests/test_ur5_meshes.py checks every vertex). Fitted via the URDF's collision
        primitives, which were made to cover the meshes (#86).

        These are collision proxies, not visual mesh dimensions. Return a copy
        so one caller cannot change every robot's cached geometry.
        """
        if self.tip_link is not None:
            return _chain_capsule_radii(self.urdf_path, self.tip_link).copy()
        return _capsule_radii(self.urdf_path).copy()

    @property
    def housings(self):
        """The joint housings: ``(link names, radii)``, one short extra capsule each.

        A long chain capsule can't also cover a joint housing that sticks out sideways (the
        elbow, the wrists) without becoming fat everywhere, so the URDF models each housing as
        its own collision cylinder named ``housing_*``, read here as a capsule (#86).
        """
        housings = _housing_capsules(self.urdf_path)
        return [h[0] for h in housings], np.array([h[3] for h in housings])

    def housing_capsules(self, q):
        """World-frame ``(starts, ends)`` of the housing capsules, each ``(H, 3)``."""
        return self._housing_ends(self._chain_transforms(q))

    def capsule_segments(self, q):
        """``(starts, ends)`` of every capsule, the 8 along the chain then the housings, from one
        forward-kinematics pass (the collision checker calls this for every configuration)."""
        frames = self._chain_transforms(q)
        points = self._chain_points(frames)
        h_starts, h_ends = self._housing_ends(frames)
        return np.concatenate((points[:-1], h_starts)), np.concatenate((points[1:], h_ends))

    def capsule_segments_batch(self, Q):
        """``capsule_segments`` for many configurations at once: ``Q`` is (B, dof), the result two (B, K, 3) arrays.

        The same Rodrigues walk, with a leading batch axis, so NumPy's call overhead is paid once for all B
        configurations (chapter 15). Only the UR layout is batched; another chain loops over ``capsule_segments``.
        """
        Q = np.asarray(Q, dtype=float)
        if Q.ndim != 2 or Q.shape[1] != len(self.joints) or not np.isfinite(Q).all():
            raise ValueError(f'Joint configurations must be a finite (B, {len(self.joints)}) array')
        if self.tip_link is not None:
            pairs = [self.capsule_segments(q) for q in Q]
            return (np.array([p[0] for p in pairs]).reshape(len(Q), -1, 3),
                    np.array([p[1] for p in pairs]).reshape(len(Q), -1, 3))
        q = Q[:, :, None, None]
        local = self._origins + np.sin(q) * self._sine_terms + (1 - np.cos(q)) * self._cosine_terms   # (B, n, 4, 4)
        frames = np.empty((len(Q), len(self._frame_names), 4, 4))
        frames[:, 0] = self._identity
        for i in range(len(self.joints)):
            np.matmul(frames[:, i], local[:, i], out=frames[:, i + 1])
        np.matmul(frames[:, -2], self._tool.origin, out=frames[:, -1])
        arm_end = frames[:, 2] @ self._upper_arm_end
        points = np.concatenate((frames[:, :3, :3, 3], arm_end[:, None, :3], frames[:, 3:, :3, 3]), axis=1)
        links, ends = self._housing_table
        world = frames[:, links] @ ends                                    # (B, H, 4, 2)
        return (np.concatenate((points[:, :-1], world[:, :, :3, 0]), axis=1),
                np.concatenate((points[:, 1:], world[:, :, :3, 1]), axis=1))

    def _housing_ends(self, frames):
        """Both ends of every housing in world coordinates, from the chain's frames: one matrix product."""
        links, ends = self._housing_table
        world = frames[links] @ ends                       # (H, 4, 2): each housing's two ends, as columns
        return world[:, :3, 0], world[:, :3, 1]

    @cached_property
    def _housing_table(self):
        """Per housing: the index of its link's frame, and its two ends as homogeneous columns (H, 4, 2)."""
        housings = _housing_capsules(self.urdf_path)
        links = np.array([self._frame_names.index(link) for link, *_ in housings], dtype=int)
        ends = np.array([np.column_stack((np.append(a, 1.0), np.append(b, 1.0))) for _, a, b, _ in housings])
        return links, ends.reshape(-1, 4, 2)


MERGE_TOL = 1e-6   # [m] two chain points closer than this are one point


def _chain_point_plan(origins, tool):
    """Where a non-UR chain's capsule points sit: ``(frames, offsets, capsule_links)``.

    One point at each joint frame's origin and at the tool's, as chapter 04's capsules run joint to joint. Where the
    offset from one joint to the next has two or more components, an extra corner point goes in between, along the
    longest component first: the general form of the UR's upper-arm end, which keeps a capsule along the link instead
    of across the diagonal (more-robots prototype: it reproduces the UR5's capsules exactly). A joint origin on top of
    the previous point is merged into it. ``capsule_links[k]`` is the frame capsule k is rigid in: a segment ending at
    a joint's origin rides on the frame before that joint; one ending at a corner, on the corner's own frame.
    """
    offsets = [origin[:3, 3] for origin in origins] + [tool[:3, 3]]
    points = [(0, np.zeros(3), False)]
    for i, step in enumerate(offsets, start=1):      # frame i (the last is the tool), offset given in frame i-1
        if np.linalg.norm(step) <= MERGE_TOL:
            continue
        big = int(np.argmax(np.abs(step)))
        if np.linalg.norm(np.delete(step, big)) > MERGE_TOL:
            corner = np.zeros(3)
            corner[big] = step[big]
            points.append((i - 1, corner, True))
        points.append((i, np.zeros(3), False))
    frames = np.array([frame for frame, _, _ in points], dtype=int)
    local = np.array([np.append(offset, 1.0) for _, offset, _ in points])
    links = tuple(frame if corner else frame - 1 for frame, _, corner in points[1:])
    return frames, local, links


def _primitive_radius(transform, geometry, start, end):
    """The smallest radius around segment start-end that holds this URDF box, cylinder or sphere (placed by
    ``transform``): the bounds #86 used for the UR, the tightest of a corner, sphere and axis bound."""
    signs = np.array(list(product([-1, 1], repeat=3)))
    cylinder, box, sphere = (geometry.find(kind) for kind in ['cylinder', 'box', 'sphere'])
    center = transform[:3, 3]
    if sphere is not None:
        return _point_segment_distances(center, start, end) + float(sphere.get('radius'))
    if box is not None:
        half = np.asarray(_vector(box, 'size')) / 2
    elif cylinder is not None:
        half = np.array([float(cylinder.get('radius'))]*2 + [float(cylinder.get('length'))/2])
    else:
        raise ValueError('Capsule proxies support URDF boxes, cylinders and spheres')
    corners = (signs*half) @ transform[:3, :3].T + center
    radius = _point_segment_distances(corners, start, end).max()
    if cylinder is not None:
        sphere_bound = _point_segment_distances(center, start, end) + np.hypot(half[0], half[2])
        axis_ends = center + np.array([-1, 1])[:, None]*half[2]*transform[:3, 2]
        axis_bound = _point_segment_distances(axis_ends, start, end).max() + half[0]
        radius = min(radius, sphere_bound, axis_bound)
    return radius


@lru_cache(maxsize=16)
def _chain_capsule_radii(path, tip_link):
    """A non-UR chain's capsule radii, from the cylinders tools/fit_capsules.py writes (one per link, plus housings):
    each link's own capsule takes its link's primitives, and a corner's connector capsule is part of the same tube,
    so it takes its link's radius (the UR's elbow connector instead takes its neighbours', connector_radius)."""
    kinematics = URDFKinematics(path, tip_link)
    root = _read_chain(path, tip_link)[0]
    frames = kinematics._chain_transforms(np.zeros(len(kinematics.joints)))
    points = kinematics._chain_points(frames)
    links = kinematics.capsule_links
    radii = np.zeros(len(links))
    own = {}
    for k, frame in enumerate(links):
        own.setdefault(frame, k)
    for frame, k in own.items():
        name = kinematics._frame_names[frame]
        for collision in root.findall(f"link[@name='{name}']/collision"):
            if collision.get('name', '').startswith('housing') or collision.find('geometry/mesh') is not None:
                continue
            radius = _primitive_radius(frames[frame] @ _origin(collision.find('origin')), collision.find('geometry'),
                                       points[k], points[k + 1])
            radii[k] = max(radii[k], radius)
    for k in range(len(links)):
        if own[links[k]] != k:                       # a corner's connector: its link's tube
            radii[k] = radii[own[links[k]]]
    radii.setflags(write=False)
    return radii


def connector_radius(radii):
    """Radius of chain capsule 3, the virtual elbow connector. It has no URDF body of its own, so it takes the
    larger of its two neighbours' radii (capsule 2 on the upper arm, capsule 4 on the forearm)."""
    return max(radii[2], radii[4])


def _point_segment_distances(points, start, end):
    direction = end-start
    length_squared = direction @ direction
    t = np.clip((points-start) @ direction / length_squared, 0, 1) if length_squared else 0.
    closest = start + np.asarray(t)[..., None]*direction
    return np.linalg.norm(points-closest, axis=-1)


@lru_cache(maxsize=16)
def _capsule_radii(path):
    kinematics = URDFKinematics(path)
    root, _ = _read_urdf(path)
    frames = kinematics.link_transforms(np.zeros(6))
    points = kinematics.link_positions(np.zeros(6))
    links = ['base_link', 'shoulder_link', 'upper_arm_link', None,
             'forearm_link', 'wrist_1_link', 'wrist_2_link', 'wrist_3_link']
    radii = np.zeros(8)
    for i, name in enumerate(links):
        if name is None:
            continue
        for collision in root.findall(f"link[@name='{name}']/collision"):
            if collision.get('name', '').startswith('housing'):
                continue                           # a separate capsule: see _housing_capsules
            # A capsule is convex: containing all bounding-box corners encloses the entire primitive, in every
            # joint configuration; a cylinder's bounding sphere or axis can give a tighter valid bound.
            transform = frames[name] @ _origin(collision.find('origin'))
            radii[i] = max(radii[i], _primitive_radius(transform, collision.find('geometry'), *points[i:i+2]))
    radii[3] = connector_radius(radii)
    radii.setflags(write=False)
    return radii


@lru_cache(maxsize=16)
def _housing_capsules(path):
    """Collision cylinders named ``housing_*``, as capsules in their link's frame:
    ``(link, start, end, radius)`` with the segment along the cylinder's axis."""
    root = ET.parse(path).getroot()
    housings = []
    for link in root.findall('link'):
        for collision in link.findall('collision'):
            if not collision.get('name', '').startswith('housing'):
                continue
            cylinder = collision.find('geometry/cylinder')
            if cylinder is None:
                raise ValueError('A housing must be a URDF cylinder')
            transform = _origin(collision.find('origin'))
            half = float(cylinder.get('length')) / 2 * transform[:3, 2]
            housings.append((link.get('name'), transform[:3, 3] - half, transform[:3, 3] + half,
                             float(cylinder.get('radius'))))
    return tuple(housings)


@dataclass(frozen=True)
class Visual:
    """One <visual> of a URDF link: what to draw, where in the link frame, and in which colour.

    `shape` is "mesh", "box", "cylinder" or "sphere"; only that shape's fields are set. `filename` is relative to
    the URDF file. `rgba` is the visual's own colour, else its named material's colour, else None.
    """

    link: str
    shape: str
    origin: np.ndarray
    rgba: tuple | None = None
    filename: str | None = None
    size: tuple | None = None
    radius: float | None = None
    length: float | None = None


def urdf_visuals(path=DEFAULT_URDF_PATH):
    """Every link's visuals, in the order the URDF lists them (what a visualizer draws)."""
    root = ET.parse(path).getroot()
    named_colors = {m.get('name'): m.find('color').get('rgba')
                    for m in root.findall('material') if m.find('color') is not None}
    visuals = []
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            geometry = visual.find('geometry')
            shape = next((child for child in geometry if child.tag in ('mesh', 'box', 'cylinder', 'sphere')), None)
            if shape is None:
                continue
            material = visual.find('material')
            rgba = None
            if material is not None:
                color = material.find('color')
                rgba = color.get('rgba') if color is not None else named_colors.get(material.get('name'))
            if shape.tag == 'mesh':
                dimensions = {'filename': shape.get('filename')}
            elif shape.tag == 'box':
                dimensions = {'size': _vector(shape, 'size')}
            else:
                dimensions = {'radius': float(shape.get('radius'))}
                if shape.tag == 'cylinder':
                    dimensions['length'] = float(shape.get('length'))
            visuals.append(Visual(link.get('name'), shape.tag, _origin(visual.find('origin')),
                                  tuple(float(v) for v in rgba.split()) if rgba else None, **dimensions))
    return visuals
