"""Read the physical outcome of one episode at 50 Hz."""

import numpy as np


_DESK = 0.7694
_CUBE_HALF = 0.042 * 0.986
_LETTER_Y = -0.3064127933784686 + 0.165 - 0.11 * np.arange(4)

# Moving joints have their own contact body. Their motion is measured by
# the joint coordinate, independently of the parent body's world pose.
_SCENES = {
    "jepa": (tuple("JEPA"), None),
    "cube": (("cube", "slice"), "turn"),
    "airpods": (("bud", "case", "lid"), "hinge"),
    "marker": (("marker", "cup", "pen_red", "pen_black"), None),
}


def _in_cup(pos, rot):
    frame = rot[1]
    if frame[2, 2] <= 0.98 or rot[0, 2, 0] <= 0.90:
        return False

    # The new marker runs along local X. The two existing pens run along Z.
    offset = pos - pos[1]
    tip = (offset[0] - 0.075 * rot[0, :, 0]) @ frame
    if not (0.002 < tip[2] < 0.023 and np.hypot(*tip[:2]) < 0.036):
        return False

    axes = rot[2:, :, 2] @ frame
    feet = offset[2:] @ frame - 0.071 * axes
    height = feet[:, 2]
    crosses = (height > 0.002) & (height < 0.023) & (height + 0.142 * axes[:, 2] > 0.084)
    if not crosses.all():
        return False
    rim = feet[:, :2] + ((0.084 - height) / axes[:, 2])[:, None] * axes[:, :2]
    # 42.5 mm inside radius, with 1 mm of compliance at each contact.
    return (np.hypot(*feet[:, :2].T) < 0.0356).all() and (np.hypot(*rim.T) < 0.036).all()


def _placed(task, pos, rot, angle):
    if task == "jepa":
        error = np.hypot(pos[:, 0] - 0.349, pos[:, 1] - _LETTER_Y)
        yaw = np.arctan2(rot[:, 0, 0], -rot[:, 1, 0])
        flat = (rot[:, 2, 2] > 0.98) & (abs(pos[:, 2] - _DESK - 0.0115) < 0.003)
        return (flat & (error < 0.01) & (abs(yaw) < 0.12)).all()
    if task == "cube":
        return (
            abs(angle - np.pi / 2) < 0.09
            and rot[0, 2, 2] > 0.98
            and abs(pos[0, 2] - _DESK - _CUBE_HALF) < 0.004
        )
    if task == "marker":
        return _in_cup(pos, rot)
    x, y, z = (pos[0] - pos[1]) @ rot[1]
    return (
        abs(angle) < 0.105
        and np.hypot(x, y + 0.019) < 0.012
        and 0.025 < z < 0.068
        and rot[0, 2, 0] > 0.85
    )


class Judge:
    """Use a fresh instance for each reset. A disturbed result loses its pass."""

    def __init__(self, task, model):
        names, self._joint = _SCENES[task]
        self._task = task
        self._objects = np.array([model.body(name).id for name in names])
        self._owner = model.geom_bodyid
        sides = ("left", "right")
        self._pads = np.array([[model.body(f"{a}_tip_{b}").id for b in sides] for a in sides])
        self._touch = np.zeros((model.nbody, model.nbody), dtype=bool)
        self._carried = np.zeros(4 if task == "jepa" else 1, dtype=bool)
        self._lift_z = _DESK + (_CUBE_HALF + 0.003 if task == "cube" else 0.045)
        self._operated = self._joint is None
        self._last = None
        self._count = 0

    @property
    def passed(self):
        return self._count >= 20

    def update(self, data):
        # Contacts are unordered, and each pad can have many collision shapes.
        links = self._touch
        links.fill(False)
        i, j = self._owner[data.contact.geom].T
        links[i, j] = links[j, i] = True
        fingers = links[self._pads[:, :, None], self._objects]
        grip = fingers.all(axis=1)  # arm by object, both pads on the same body

        tracked = self._objects if self._joint is None else self._objects[:-1]
        pos = data.xpos[tracked]
        rot = data.xmat[tracked].reshape(-1, 3, 3)
        angle = float(data.joint(self._joint).qpos[0]) if self._joint else 0.0
        n = len(self._carried)
        self._carried |= grip[:, :n].any(axis=0) & (pos[:n, 2] > self._lift_z)
        if self._task == "cube" and 0.2 < angle < 1.5:
            if (grip[0] & grip[1, ::-1]).any():
                self._operated = True
        if self._task == "airpods" and angle < 1.7 and fingers[:, :, -1].any():
            self._operated = True

        # At a 40 mm lever arm the same displacement limit covers rotation.
        sample = np.concatenate((pos.ravel(), 0.04 * rot.ravel(), [0.04 * angle]))
        still = self._last is not None and abs(sample - self._last).max() < 0.00035
        self._last = sample
        ready = still and self._operated and self._carried.all() and not fingers.any()
        if ready and _placed(self._task, pos, rot, angle):
            self._count += 1
        else:
            self._count = 0
