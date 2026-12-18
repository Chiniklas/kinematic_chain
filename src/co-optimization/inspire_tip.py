"""Fit Mecha2 to a registered InspireHand free-motion tip curve, starting at V8."""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from optimizer import ROOT, LKEYS

VERSIONS = ROOT / 'designs/mechanism_2/candidates'
ROBOT = ROOT / 'assets/forgeultra/fr3_inspirehand/urdf/inspirehand_right.urdf'
NORMAL_DEG = 3.0


def robot_tip(finger, reach, phase):
    """Project about the proximal hinge, register open ray and scale uniformly."""
    model = ET.parse(ROBOT)
    j0, j1, tip = [model.find(f".//joint[@name='{finger}_{k}']")
                   for k in ('joint_0', 'joint_1', 'tip_fixed')]

    def vector(j, tag, attr):
        return np.fromstring(j.find(tag).attrib[attr], sep=' ')

    axes = [vector(j, 'axis', 'xyz') for j in (j0, j1)]
    axes = [a / np.linalg.norm(a) for a in axes]
    ratio = float(j1.find('mimic').attrib['multiplier'])
    qmax = min(float(j0.find('limit').attrib['upper']), float(j1.find('limit').attrib['upper']) / ratio)
    q = np.r_[0., phase] * qmax
    second = Rotation.from_euler('xyz', vector(j1, 'origin', 'rpy'))
    p = Rotation.from_rotvec(q[:, None] * axes[0]).apply(vector(j1, 'origin', 'xyz') +
        second.apply(Rotation.from_rotvec(q[:, None] * ratio * axes[1]).apply(vector(tip, 'origin', 'xyz'))))
    x = p[0] - (p[0] @ axes[0]) * axes[0]
    x /= np.linalg.norm(x)
    plane = np.column_stack((p @ x, p @ np.cross(x, axes[0])))
    return plane[1:] * (reach / np.linalg.norm(plane[0]))


class Synthesis:
    def __init__(self, fit, seed, motor):
        self.fit, self.seed, self.motor = fit, seed, motor
        self.last = None

    def unpack(self, z):
        return self.seed + z[:9], self.motor[1:] + z[9:]

    def values(self, z):
        fit = self.fit
        coords, q = self.unpack(z)
        p, lens, circles = fit.geometry(np.r_[coords, q])
        delta = p[:, 7] - fit.r4
        # The optimizer's grouped collision output encodes max(1 - clearance, 0).
        groups = np.split(fit.collisions(p), np.cumsum(fit.collision_group_sizes)[:-1])
        proximity = np.maximum.reduce([g.reshape(fit.n, -1).max(axis=1) for g in groups])
        controls = np.r_[0., q]
        cost = .01 * np.sum((coords-self.seed)**2)
        global_constraints = []
        for key, (low, high) in fit.bounds_len.items():
            value = lens[LKEYS.index(key)]
            global_constraints.extend([value-low, high-value])
        axial = (delta * fit.tangent).sum(axis=1)
        limit = fit.rod_length * np.sin(np.deg2rad(NORMAL_DEG - .06))
        local = np.stack((np.linalg.norm(delta, axis=1) - fit.rod_length,
                          limit-axial, limit+axial, (delta*fit.normal).sum(axis=1),
                          .650001-proximity, *circles.reshape(2,-1) - .01))
        return np.r_[cost, global_constraints, local.ravel(), np.diff(controls) - .001]

    def evaluate(self, z):
        if self.last is None or not np.array_equal(self.last, z):
            self.last, self.val, self.jac = z.copy(), self.values(z), None
        return self.val

    def derivative(self, z):
        val = self.evaluate(z)
        if self.jac is None:
            n = self.fit.n
            step = 1.e-5
            jac = np.zeros((len(val), len(z)))
            for i in range(9):
                shifted = z.copy()
                shifted[i] += step
                jac[:, i] = (self.values(shifted)-val)/step
            # Each motor angle affects only its own collocation pose.
            shifted = z.copy()
            shifted[9:] += step
            slopes = (self.values(shifted)-val)/step
            first = 1 + 2 * len(self.fit.bounds_len)
            for block in range(7):
                rows = first + block*n + np.arange(1,n)
                jac[rows, np.arange(9, 9+n-1)] = slopes[rows]
            jac[-(n-1):,9:] = np.eye(n-1) - np.eye(n-1,k=-1)
            self.jac = jac
        return self.jac

if __name__ == '__main__':
    from anatomical_tip import main
    main()
