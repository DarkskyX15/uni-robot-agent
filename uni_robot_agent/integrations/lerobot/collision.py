"""Sampled self and station collision checks for the offline simulator."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from itertools import combinations

import fcl
import numpy as np
import trimesh

from uni_robot_agent.services.environment.contracts import RequestRejected

from .config import ROOT, Box
from .kinematics import Kinematics, origin


def geometry(node: ET.Element, *, solid: bool):
    if node.tag == "sphere":
        return fcl.Sphere(float(node.attrib["radius"]))
    if node.tag == "box":
        return fcl.Box(*np.fromstring(node.attrib["size"], sep=" "))
    if node.tag != "mesh":
        raise ValueError(f"Unsupported collision primitive {node.tag}")
    path = ROOT / "models" / node.attrib["filename"].removeprefix("package://")
    mesh = trimesh.load_mesh(path).apply_scale(np.fromstring(node.get("scale", "1 1 1"), sep=" "))
    if not solid:
        model = fcl.BVHModel()
        model.beginModel(len(mesh.vertices), len(mesh.faces))
        model.addSubModel(mesh.vertices, mesh.faces)
        model.endModel()
        return model
    # A solid convex hull also detects an obstacle fully contained inside a link.
    hull = mesh.convex_hull
    faces = np.column_stack((np.full(len(hull.faces), 3), hull.faces))
    return fcl.Convex(hull.vertices, len(faces), faces.ravel())


class CollisionScene:
    def __init__(self, kin: Kinematics, obstacles: tuple[Box, ...]):
        self.links = []
        self.solids = []
        for link in kin.urdf.findall("link"):
            for collision in link.findall("collision"):
                shape = geometry(collision.find("geometry")[0], solid=False)
                if obstacles:
                    solid = geometry(collision.find("geometry")[0], solid=True)
                    self.solids.append((link.attrib["name"], origin(collision), fcl.CollisionObject(solid)))
                self.links.append((link.attrib["name"], origin(collision), fcl.CollisionObject(shape)))
        adjacent = {frozenset((j.parent, j.child)) for j in kin.chain}
        # The two opposing pads may contact one another on closure.
        adjacent.add(frozenset(kin.finger_links))
        self.pairs = [
            (a, b)
            for a, b in combinations(self.links, 2)
            if a[0] != b[0] and frozenset((a[0], b[0])) not in adjacent
        ]
        self.obstacles = [
            fcl.CollisionObject(fcl.Box(*box.size_m), fcl.Transform(np.array(box.center_m)))
            for box in obstacles
        ]

    def check(self, frames: dict[str, np.ndarray]) -> None:
        for name, offset, obj in self.solids:
            frame = frames[name] @ offset
            obj.setTransform(fcl.Transform(frame[:3, :3], frame[:3, 3]))
            if any(fcl.collide(obj, obstacle) for obstacle in self.obstacles):
                raise RequestRejected(f"Obstacle collision at {name}")
        for name, offset, obj in self.links:
            frame = frames[name] @ offset
            obj.setTransform(fcl.Transform(frame[:3, :3], frame[:3, 3]))
        for (left, _, a), (right, _, b) in self.pairs:
            if fcl.collide(a, b):
                raise RequestRejected(f"Self collision between {left} and {right}")
