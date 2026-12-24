# Tests for floor_balls.py on drawn images: balls on the floor as the tilted-down Limelight would see them.
# Run on a computer, not the Limelight:   pip install numpy opencv-python   then   python test_floor_balls.py
#
# The images are ideal (even light, a plain floor), so these check the finding of balls, not the HSV ranges.

import math
import unittest

import numpy as np

import floor_balls

# The camera, as in LimelightConstants: metres and degrees
WIDTH, HEIGHT = 640, 480
FX = WIDTH / 2 / math.tan(math.radians(54.5 / 2))
FY = HEIGHT / 2 / math.tan(math.radians(42.0 / 2))
CAMERA_UP = 0.30
PITCH = math.radians(-35.0)

POLLEN, RED_NECTAR = 1, 2
RADIUS = {POLLEN: 0.0711 / 2, RED_NECTAR: 0.0914 / 2}
BGR = {POLLEN: (0, 215, 255), RED_NECTAR: (30, 30, 210)}
GAP = 0.002  # between balls that touch

# The camera's axes in the robot frame: x forward, y left, z up
OUT = np.array([math.cos(PITCH), 0.0, math.sin(PITCH)])
RIGHT = np.array([0.0, -1.0, 0.0])
DOWN = np.cross(OUT, RIGHT)


def draw(balls):
    """The image of balls (kind, x, y) on the floor."""
    u, v = np.meshgrid((np.arange(WIDTH) + 0.5 - WIDTH / 2) / FX, (np.arange(HEIGHT) + 0.5 - HEIGHT / 2) / FY)
    rays = OUT + u[..., None] * RIGHT + v[..., None] * DOWN
    rays /= np.linalg.norm(rays, axis=2, keepdims=True)
    image = np.full((HEIGHT, WIDTH, 3), 110.0)
    nearest = np.full((HEIGHT, WIDTH), np.inf)
    for kind, x, y in balls:
        r = RADIUS[kind]
        offset = np.array([-x, -y, CAMERA_UP - r])
        b = rays @ offset
        inside = b * b - (offset @ offset - r * r)
        t = np.where(inside > 0, -b - np.sqrt(np.maximum(inside, 0)), np.inf)
        seen = t < nearest
        nearest[seen] = t[seen]
        # Lit from above: darker round the bottom of the ball
        up = (CAMERA_UP + t[seen] * rays[seen][:, 2] - r) / r
        image[seen] = np.array(BGR[kind]) * (0.55 + 0.45 * np.clip(up, 0, 1))[:, None]
    noise = np.random.default_rng(0).normal(0, 4, image.shape)
    return np.clip(image + noise, 0, 255).astype(np.uint8)


def find(balls):
    """What floor_balls.py finds, as (kind, x, y) on the floor, worked out as LimelightCamera.findBalls() does."""
    out = floor_balls.runPipeline(draw(balls), None)[2]
    found = []
    for i in range(int(out[0])):
        kind, px, py, _ = out[1 + 4 * i:5 + 4 * i]
        ray = OUT + (px - WIDTH / 2) / FX * RIGHT + (py - HEIGHT / 2) / FY * DOWN
        t = (RADIUS[int(kind)] - CAMERA_UP) / ray[2]
        found.append((int(kind), t * ray[0], t * ray[1]))
    return found


def row(count, distance, degrees, kind=POLLEN):
    """A row of touching balls, its middle this far ahead, seen this many degrees from square-on."""
    step = 2 * RADIUS[kind] + GAP
    a = math.radians(degrees)
    along = [(i - (count - 1) / 2) * step for i in range(count)]
    return [(kind, distance - s * math.sin(a), s * math.cos(a)) for s in along]


class FloorBallsTest(unittest.TestCase):
    def check(self, balls, count=None, within=0.02):
        """At least count of the balls (all, if not given) are found, none twice, each within this many metres."""
        found = find(balls)
        self.assertGreaterEqual(len(found), len(balls) if count is None else count)
        matched = set()
        for kind, x, y in found:
            distance, i = min((math.dist((x, y), b[1:]), i) for i, b in enumerate(balls) if b[0] == kind)
            self.assertLess(distance, within)
            matched.add(i)
        self.assertEqual(len(matched), len(found))
        return found

    def test_lone_ball(self):
        for distance in (0.4, 0.65, 1.0):
            self.check([(POLLEN, distance, 0.05)], within=0.01)

    def test_touching_pair(self):
        for degrees in (0, 20, 45):
            for kind in (POLLEN, RED_NECTAR):
                with self.subTest(degrees=degrees, kind=kind):
                    self.check(row(2, 0.65, degrees, kind))

    def test_garden_row(self):
        """The four Pollen in a row against a Garden's wall, from square-on round to a shallow angle."""
        for degrees, count in ((0, 4), (15, 4), (30, 4), (45, 3), (60, 3)):
            with self.subTest(degrees=degrees):
                balls = row(4, 0.65, degrees)
                found = self.check(balls, count, within=0.035)  # (the far ones are partly hidden)
                nearest = min(balls, key=lambda b: b[1])
                self.assertLess(min(math.dist(f[1:], nearest[1:]) for f in found), 0.01)

    def test_triangle(self):
        self.check([(POLLEN, 0.65, -0.037), (POLLEN, 0.65, 0.037), (POLLEN, 0.713, 0.0)], within=0.04)

    def test_one_behind_another(self):
        """In line with the camera, the nearer ball is found where it is, not halfway to the one behind."""
        for further in (0.075, 0.12):
            with self.subTest(further=further):
                found = find([(POLLEN, 0.6, 0.0), (POLLEN, 0.6 + further, 0.0)])
                self.assertGreaterEqual(len(found), 1)
                self.assertLess(math.dist(found[0][1:], (0.6, 0.0)), 0.015)

    def test_camera_a_little_off(self):
        """The camera's settings needn't be exact: 5 degrees or 3 cm out still finds a lone ball and a Garden row."""
        up, pitch = floor_balls.CAMERA_UP, floor_balls.CAMERA_PITCH
        try:
            for floor_balls.CAMERA_UP, floor_balls.CAMERA_PITCH in ((up + 0.03, pitch), (up - 0.03, pitch), (up, pitch + 5), (up, pitch - 5)):
                with self.subTest(up=floor_balls.CAMERA_UP, pitch=floor_balls.CAMERA_PITCH):
                    self.check([(POLLEN, 0.65, 0.05)], within=0.01)
                    self.check(row(4, 0.65, 30))
        finally:
            floor_balls.CAMERA_UP, floor_balls.CAMERA_PITCH = up, pitch

    def test_other_colours_do_not_merge(self):
        self.check([(POLLEN, 0.65, -0.041), (RED_NECTAR, 0.65, 0.042)])

    def test_part_of_a_ball_is_not_split(self):
        """A Pollen partly hidden behind a Nectar is never reported as two, and the Nectar is still found."""
        for left in (0.0, 0.03, 0.05, 0.07):
            with self.subTest(left=left):
                kinds = [f[0] for f in find([(RED_NECTAR, 0.6, 0.0), (POLLEN, 0.69, left)])]
                self.assertEqual(kinds.count(RED_NECTAR), 1)
                self.assertLessEqual(kinds.count(POLLEN), 1)

    def test_no_more_than_max_balls(self):
        balls = row(5, 0.6, 30) + row(5, 0.9, 30)
        self.assertLessEqual(len(find(balls)), floor_balls.MAX_BALLS)

    def test_empty_floor(self):
        self.assertEqual(find([]), [])


if __name__ == "__main__":
    unittest.main()
