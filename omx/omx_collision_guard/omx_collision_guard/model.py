"""OMX-F follower kinematics and the capsules that enclose the arm.

Joint origins and axes are those of open_manipulator_description/urdf/omx_f.
The link capsules enclose every vertex of the upstream OMX-F meshes, with the
radii rounded up to the next millimetre. Lengths are in metres.
"""
import math

import numpy as np

ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5')
JOINTS = ARM_JOINTS + ('gripper_joint_1',)

# (parent frame, xyz origin, rotation axis) of each moving frame, in URDF order.
# Frame 0 is link0 (the base). Frames 1-7 are link1-link7. Frame 8 is the wrist
# frame used for held objects: link5 moved back onto the joint 4 axis.
_X, _Y, _Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
JOINT1_ORIGIN = (-0.01125, 0.0, 0.034)
_FRAMES = (
    # parent, origin, axis, joint index (into JOINTS), sign
    (0, JOINT1_ORIGIN, _Z, 0, 1.0),           # link1
    (1, (0.0, 0.0, 0.0635), _Y, 1, 1.0),      # link2
    (2, (0.0415, 0.0, 0.11315), _Y, 2, 1.0),  # link3
    (3, (0.162, 0.0, 0.0), _Y, 3, 1.0),       # link4
    (4, (0.0287, 0.0, 0.0), _X, 4, 1.0),      # link5
    (5, (0.0295, 0.0075, 0.0), _Z, 5, 1.0),   # link6, gripper_joint_1
    (5, (0.0295, -0.0108, 0.0), _Z, 5, -1.0),  # link7, mimics gripper_joint_1 x -1
    (5, (-0.0287, 0.0, 0.0), None, None, 0.0),  # wrist
)
WRIST = 8
FRAME_COUNT = 9

# name, frame, end a, end b, radius
LINK_CAPSULES = (
    ('base', 0, (-0.030, -0.067, 0.029), (-0.030, 0.067, 0.029), 0.042),
    ('base', 0, (0.030, -0.067, 0.029), (0.030, 0.067, 0.029), 0.042),
    ('shoulder', 1, (0.0, 0.0, 0.026), (0.0, 0.0, 0.058), 0.026),
    ('upper_arm', 2, (0.0212, 0.0, -0.0015), (0.0212, 0.0, 0.1173), 0.039),
    ('forearm', 3, (0.0024, 0.0, -0.0062), (0.1507, 0.0, -0.0062), 0.029),
    ('wrist', 4, (0.0042, 0.0, 0.0075), (0.0246, 0.0, 0.0075), 0.025),
    ('gripper', 5, (0.0315, 0.0, -0.013), (0.0315, 0.0, 0.0479), 0.025),
    ('finger', 6, (-0.0014, 0.0, 0.0), (0.0459, 0.0, 0.0), 0.023),
    ('finger', 7, (0.0, 0.0, 0.0), (0.0458, 0.0, 0.0), 0.023),
)


def _rotation(axis, angles):
    """Rotation matrices (N, 3, 3) about a unit axis."""
    c, s = np.cos(angles), np.sin(angles)
    n = len(angles)
    r = np.zeros((n, 3, 3))
    if axis == _X:
        r[:, 0, 0] = 1.0
        r[:, 1, 1], r[:, 1, 2], r[:, 2, 1], r[:, 2, 2] = c, -s, s, c
    elif axis == _Y:
        r[:, 1, 1] = 1.0
        r[:, 0, 0], r[:, 0, 2], r[:, 2, 0], r[:, 2, 2] = c, s, -s, c
    else:
        r[:, 2, 2] = 1.0
        r[:, 0, 0], r[:, 0, 1], r[:, 1, 0], r[:, 1, 1] = c, -s, s, c
    return r


def base_transform(base, yaw_deg):
    """World pose (4, 4) of link0.

    base is the point where the joint 1 axis meets the surface the arm stands
    on. yaw_deg is the direction the arm points when joint 1 reads 0,
    counter-clockwise from the world x axis.
    """
    yaw = math.radians(yaw_deg)
    rot = _rotation(_Z, np.array([yaw]))[0]
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = np.asarray(base, float) - rot @ np.array([JOINT1_ORIGIN[0], 0.0, 0.0])
    return t


def frames(base_t, q):
    """World poses (N, FRAME_COUNT, 4, 4) of every frame for joint positions q (N, 6)."""
    q = np.atleast_2d(np.asarray(q, float))
    n = len(q)
    out = np.empty((n, FRAME_COUNT, 4, 4))
    out[:, 0] = base_t
    for index, (parent, origin, axis, joint, sign) in enumerate(_FRAMES, start=1):
        local = np.tile(np.eye(4), (n, 1, 1))
        local[:, :3, 3] = origin
        if axis is not None:
            local[:, :3, :3] = _rotation(axis, sign * q[:, joint])
        out[:, index] = out[:, parent] @ local
    return out


class Shape:
    """A capsule fixed to one frame. A sphere is a capsule with a == b."""

    def __init__(self, name, frame, a, b, radius):
        self.name = name
        self.frame = frame
        self.a = np.asarray(a, float)
        self.b = np.asarray(b, float)
        self.radius = float(radius)


def bowl_spheres(name, center, rim_radius, depth, sphere_radius, frame=WRIST):
    """Spheres that cover the shell of a round bowl.

    center is the centre of the rim circle in the wrist frame. The bowl opens
    towards +z of that frame and its bottom is depth below the rim plane.
    """
    if rim_radius <= 0 or depth <= 0 or sphere_radius <= 0:
        raise ValueError(f'{name}: rim radius, depth and sphere radius must be positive.')
    shell = (rim_radius ** 2 + depth ** 2) / (2 * depth)   # radius of the bowl's sphere
    top = np.asarray(center, float) + np.array([0.0, 0.0, shell - depth])
    rim_angle = math.asin(min(1.0, rim_radius / shell))
    step = 1.4 * sphere_radius / shell                      # angular spacing on the shell
    rings = max(1, math.ceil(rim_angle / step))
    shapes = [Shape(name, frame, top - [0, 0, shell], top - [0, 0, shell], sphere_radius)]
    for ring in range(1, rings + 1):
        polar = rim_angle * ring / rings
        around = max(3, math.ceil(2 * math.pi * shell * math.sin(polar) / (1.4 * sphere_radius)))
        for k in range(around):
            azimuth = 2 * math.pi * k / around
            point = top + shell * np.array([
                math.sin(polar) * math.cos(azimuth),
                math.sin(polar) * math.sin(azimuth),
                -math.cos(polar),
            ])
            shapes.append(Shape(name, frame, point, point, sphere_radius))
    return shapes


class Arm:
    """One follower placed in the shared world frame, with what it holds."""

    def __init__(self, name, base, yaw_deg, attachments=()):
        self.name = name
        self.base = np.asarray(base, float)
        self.yaw_deg = float(yaw_deg)
        self.base_t = base_transform(base, yaw_deg)
        self.shapes = [Shape(*c) for c in LINK_CAPSULES] + list(attachments)
        self.names = [s.name for s in self.shapes]
        self.fixed = np.array([s.frame == 0 for s in self.shapes])
        self._frame = np.array([s.frame for s in self.shapes])
        self._a = np.array([np.append(s.a, 1.0) for s in self.shapes])
        self._b = np.array([np.append(s.b, 1.0) for s in self.shapes])
        self.radii = np.array([s.radius for s in self.shapes])

    def segments(self, q):
        """World capsule ends (N, S, 3) and (N, S, 3) for joint positions q (N, 6)."""
        poses = frames(self.base_t, q)[:, self._frame]          # (N, S, 4, 4)
        a = np.einsum('nsij,sj->nsi', poses, self._a)[..., :3]
        b = np.einsum('nsij,sj->nsi', poses, self._b)[..., :3]
        return a, b

    def heading_deg(self, q):
        """Direction the arm points in the world, in degrees."""
        t = frames(self.base_t, q)[0, 1]
        return math.degrees(math.atan2(t[1, 0], t[0, 0]))

    def point(self, q, frame, xyz=(0.0, 0.0, 0.0)):
        """World position of a point fixed to a frame."""
        return (frames(self.base_t, q)[0, frame] @ np.append(np.asarray(xyz, float), 1.0))[:3]
