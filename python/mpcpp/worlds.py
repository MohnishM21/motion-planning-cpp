"""3D test worlds at Crazyflie scale (a 27 g quadrotor), in metres."""

from dataclasses import dataclass

import numpy as np

from . import World

RADIUS = 0.2  # planning radius: ~0.07 m of airframe and propellers plus 0.13 m of margin


@dataclass
class Scene:
    name: str
    lo: np.ndarray
    hi: np.ndarray
    boxes: np.ndarray  # (n, 6): lo xyz, hi xyz
    start: np.ndarray
    goal: np.ndarray

    def world(self, radius=RADIUS):
        return World(self.lo, self.hi, self.boxes, radius)


def warehouse():
    """Two rooms joined by a 0.8 m doorway. Shelves fill the left room (fly the aisles or over
    the tops), pillars, crates and a hanging duct the right one."""
    b = [
        # left room: three shelf rows, 2.2 m tall
        (1.0, 1.6, 0.0, 5.0, 2.2, 2.2), (1.0, 3.4, 0.0, 5.0, 4.0, 2.2), (1.0, 5.2, 0.0, 5.0, 5.8, 2.2),
        # dividing wall with a 0.8 m x 2.0 m door
        (5.9, 0.0, 0.0, 6.1, 3.6, 3.0), (5.9, 4.4, 0.0, 6.1, 8.0, 3.0), (5.9, 3.6, 2.0, 6.1, 4.4, 3.0),
        # right room: pillars
        (7.4, 1.9, 0.0, 7.7, 2.2, 3.0), (7.4, 5.9, 0.0, 7.7, 6.2, 3.0), (9.4, 3.9, 0.0, 9.7, 4.2, 3.0),
        (10.9, 1.9, 0.0, 11.2, 2.2, 3.0),
        # crates and a hanging duct
        (8.5, 0.8, 0.0, 9.5, 1.8, 1.0), (10.2, 3.0, 0.0, 11.2, 4.2, 1.4), (8.0, 5.0, 1.4, 12.0, 5.6, 1.9),
    ]
    return Scene("warehouse", np.array([0.0, 0.0, 0.0]), np.array([12.0, 8.0, 3.0]), np.array(b, float),
                 np.array([0.6, 0.6, 1.0]), np.array([11.3, 7.3, 1.2]))


def random_room(seed, n_pillars=14, n_boxes=10, n_beams=4, size=(10.0, 10.0, 3.0)):
    """Clutter of pillars, boxes and hanging beams; start on the left wall, goal on the right."""
    rng = np.random.default_rng(seed)
    X, Y, Z = size
    boxes = []
    for _ in range(n_pillars):
        w = rng.uniform(0.2, 0.6, 2)
        c = rng.uniform([1.5, 0.5], [X - 1.5, Y - 0.5])
        boxes.append((*(c - w / 2), 0.0, *(c + w / 2), Z))
    for _ in range(n_boxes):
        w = rng.uniform(0.5, 2.0, 2)
        c = rng.uniform([1.5, 0.5], [X - 1.5, Y - 0.5])
        boxes.append((*(c - w / 2), 0.0, *(c + w / 2), rng.uniform(0.5, 2.5)))
    for _ in range(n_beams):
        z0 = rng.uniform(0.6, 2.0)
        if rng.random() < 0.5:
            y = rng.uniform(1.0, Y - 1.0)
            x0 = rng.uniform(1.5, X / 2)
            boxes.append((x0, y, z0, x0 + rng.uniform(2.0, 4.0), y + 0.3, z0 + 0.3))
        else:
            x = rng.uniform(2.0, X - 2.0)
            y0 = rng.uniform(0.0, Y / 2)
            boxes.append((x, y0, z0, x + 0.3, y0 + rng.uniform(2.0, 4.0), z0 + 0.3))
    boxes = np.array(boxes)
    lo, hi = np.zeros(3), np.array(size)
    world = World(lo, hi, boxes, RADIUS)
    while True:
        start = np.array([0.6, rng.uniform(0.6, Y - 0.6), rng.uniform(0.6, 2.4)])
        goal = np.array([X - 0.6, rng.uniform(0.6, Y - 0.6), rng.uniform(0.6, 2.4)])
        if world.free([start, goal]).all():
            return Scene(f"room{seed}", lo, hi, boxes, start, goal)
