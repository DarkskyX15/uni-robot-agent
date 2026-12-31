"""Fixed-base URDF trees with bounded revolute joints and a registered TCP."""

from __future__ import annotations

import hashlib
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from uni_robot_agent.services.environment.contracts import Pose, RequestRejected

from .config import ROOT, RobotProfile, Station


def transform(xyz, rpy) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    result[:3, 3] = xyz
    return result


def origin(element: ET.Element) -> np.ndarray:
    node = element.find("origin")
    if node is None:
        return np.eye(4)
    return transform(*(np.fromstring(node.get(key, "0 0 0"), sep=" ") for key in ("xyz", "rpy")))


def as_pose(matrix: np.ndarray) -> Pose:
    xyzw = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    return Pose(position=matrix[:3, 3], quaternion=np.roll(xyzw, 1))


def as_matrix(pose: Pose) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(np.roll(pose.quaternion, -1)).as_matrix()
    matrix[:3, 3] = pose.position
    return matrix


@dataclass(frozen=True)
class Joint:
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray | None
    index: int | None


class Kinematics:
    def __init__(self, station: Station, profile: RobotProfile):
        data = (ROOT / "models" / f"{station.profile}.urdf").read_bytes()
        if hashlib.sha256(data).hexdigest() != profile.model_sha256:
            raise ValueError("Unexpected URDF revision")
        self.urdf = ET.fromstring(data)
        self.base = transform(station.base_pose[:3], station.base_pose[3:])
        self.tcp = profile.grasp_frame
        self.names = [j.joint for j in profile.joints]
        indices = {name: i for i, name in enumerate(self.names)}
        fingers = profile.gripper.fingers
        if fingers and profile.unit != "degree":
            raise ValueError("Simulated URDF fingers require a motor angle in degrees")
        self.finger_links = set()
        self.finger_range = np.deg2rad([profile.gripper.closed, profile.gripper.opened])
        links = {link.attrib["name"] for link in self.urdf.findall("link")}
        children = {j.find("child").attrib["link"] for j in self.urdf.findall("joint")}
        (self.root,) = links - children
        known = {self.root}
        self.chain: list[Joint] = []
        limits = {}
        for node in self.urdf.findall("joint"):
            parent = node.find("parent").attrib["link"]
            child = node.find("child").attrib["link"]
            if parent not in known or child in known:
                raise ValueError("Expected a parent-first URDF tree")
            known.add(child)
            name = node.attrib["name"]
            axis = None
            if node.attrib["type"] == "revolute":
                axis = np.fromstring(node.find("axis").attrib["xyz"], sep=" ")
                limit = node.find("limit").attrib
                bounds = [float(limit[k]) for k in ("lower", "upper", "velocity")]
                if name in fingers:
                    self.finger_links.add(child)
                    if min(self.finger_range) < bounds[0] or max(self.finger_range) > bounds[1]:
                        raise ValueError("Finger calibration exceeds URDF limits")
                else:
                    limits[name] = bounds
            elif node.attrib["type"] != "fixed":
                raise ValueError("Unsupported URDF joint type")
            self.chain.append(Joint(parent, child, origin(node), axis, indices.get(name)))
        if set(limits) != set(self.names) or len(self.finger_links) != len(fingers) or self.tcp not in known:
            raise ValueError("URDF and joint profile disagree")
        self.lower, self.upper, self.velocity = np.array([limits[name] for name in self.names]).T
        self.radius = float(np.linalg.norm(next(j.origin[:3, 3] for j in self.chain if j.child == self.tcp)))

    def frames(self, q: np.ndarray, opening: float) -> dict[str, np.ndarray]:
        if q.shape != self.lower.shape or not np.all((q >= self.lower) & (q <= self.upper)):
            raise RequestRejected("Invalid or out-of-range joint configuration")
        finger = self.finger_range[0] + opening * (self.finger_range[1] - self.finger_range[0])
        frames = {self.root: self.base}
        for joint in self.chain:
            frame = frames[joint.parent] @ joint.origin
            if joint.axis is not None:
                angle = finger if joint.index is None else q[joint.index]
                frame[:3, :3] = frame[:3, :3] @ Rotation.from_rotvec(joint.axis * angle).as_matrix()
            frames[joint.child] = frame
        return frames

    def forward(self, q: np.ndarray) -> np.ndarray:
        return self.frames(q, 0.0)[self.tcp]

    def inverse(self, target: np.ndarray, seed: np.ndarray) -> np.ndarray:
        """Damped least squares in world coordinates, warm-started at the previous waypoint."""
        q = seed.copy()
        for _ in range(80):
            frames = self.frames(q, 0.0)
            site = frames[self.tcp]
            dp = target[:3, 3] - site[:3, 3]
            dr = Rotation.from_matrix(target[:3, :3] @ site[:3, :3].T).as_rotvec()
            if np.linalg.norm(dp) < 1e-5 and np.linalg.norm(dr) < 1e-4:
                return q
            jac = np.empty((6, len(q)))
            for joint in self.chain:
                if joint.index is None:
                    continue
                frame = frames[joint.child]
                axis = frame[:3, :3] @ joint.axis
                jac[:3, joint.index] = np.cross(axis, site[:3, 3] - frame[:3, 3])
                jac[3:, joint.index] = axis
            # Reduce bias in the final millimetre near aligned wrist axes.
            damping = 1e-8 if np.linalg.norm(dp) < 1e-3 and np.linalg.norm(dr) < 0.01 else 1e-5
            dq = jac.T @ np.linalg.solve(jac @ jac.T + damping * np.eye(6), np.r_[dp, dr])
            q = np.clip(q + dq / max(1, np.max(np.abs(dq)) / 0.12), self.lower, self.upper)
        raise RequestRejected("No bounded IK solution from the current configuration")
