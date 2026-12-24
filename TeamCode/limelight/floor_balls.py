# Limelight Python (SnapScript) pipeline: finds Pollen and Nectar on the floor.
#
# Set up on the Limelight's web page as a Python pipeline at index LimelightConstants.floorPipeline
# (1), and paste this script in. TeamCode's LimelightCamera.findBalls() reads its output.
#
# Output (llpython), nearest ball first, at most MAX_BALLS:
#   [count, kind, x, y, r, kind, x, y, r, ...]
#   kind: 1 = Pollen (yellow), 2 = red Nectar, 3 = blue Nectar
#   x, y: the ball's centre in pixels (0, 0 = top left); r: its radius in pixels
#   A ball cut off by the image's bottom edge is still reported: r is half its visible width, and the
#   centre is r below the top of the blob, so the circle reaches the bottom edge.
#
# The HSV ranges are PLACEHOLDERS: tune them on the real balls under field-like lighting, using the
# Limelight's image view. OpenCV HSV: hue 0-179, saturation and value 0-255. Red wraps round hue 0,
# so it has two ranges.

import cv2
import numpy as np

POLLEN = [((20, 120, 100), (35, 255, 255))]
RED_NECTAR = [((0, 120, 80), (8, 255, 255)), ((170, 120, 80), (179, 255, 255))]
BLUE_NECTAR = [((100, 150, 60), (125, 255, 255))]

# Kind code, HSV ranges, the colour (BGR) its circles are drawn in on the Limelight's image, and its radius (m)
KINDS = [
    (1, POLLEN, (0, 255, 255), 0.0356),
    (2, RED_NECTAR, (0, 0, 255), 0.0457),
    (3, BLUE_NECTAR, (255, 0, 0), 0.0457),
]

# The camera's height (m), pitch and vertical field of view (degrees), for how big a ball on the floor looks.
# Keep them the same as cameraUp, intakePitch and verticalFovDegrees in LimelightConstants
CAMERA_UP = 0.30
CAMERA_PITCH = -35.0
VERTICAL_FOV = 42.0

# Blobs smaller than this many pixels are ignored (noise, or balls too far away to matter)
MIN_AREA = 150
# A blob is one ball if its area is at least this fraction of its enclosing circle's (a lone ball is about 0.8 or
# more), and that circle is no more than this many times the size a ball looks there. If not, it's split up
MIN_CIRCULARITY = 0.6
MAX_BALL_SIZE = 1.2
# Splitting a blob of touching balls: a circle smaller than this fraction of the size a ball looks there is a
# gap, or a ball half behind something, and is ignored
MIN_SPLIT_SIZE = 0.65
# Once a ball is found in a blob, nothing within this many of its radii can be another ball's centre
SPLIT_CLEARANCE = 1.3
# A blob whose bounding box reaches within this many pixels of the image's bottom edge is treated as a ball
# cut off by it. Half a ball scores about 0.5 for circularity, so these skip that check
BOTTOM_MARGIN = 2
# A cut-off ball is no taller than it is wide; a blob much taller than wide isn't a ball
MAX_CUTOFF_ASPECT = 1.2
# Keep the output well inside what the Limelight sends back (4 numbers per ball, plus the count)
MAX_BALLS = 7

KERNEL = np.ones((5, 5), np.uint8)


def find_blobs(hsv, ranges):
    mask = None
    for low, high in ranges:
        m = cv2.inRange(hsv, np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8))
        mask = m if mask is None else cv2.bitwise_or(mask, m)
    # Remove specks so they don't turn into blobs
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return contours


def expected_radius(y, ball_radius, height):
    """How big a ball on the floor looks (pixels), with its centre on this row of the image."""
    pitch = np.radians(CAMERA_PITCH)
    focal = height / 2.0 / np.tan(np.radians(VERTICAL_FOV) / 2.0)
    horizon = height / 2.0 + focal * np.tan(pitch)
    return max(1.0, (y - horizon) * ball_radius * np.cos(pitch) / (CAMERA_UP - ball_radius))


def split_blob(contour, ball_radius, height):
    """
    The balls in a blob of touching ones, as (x, y, r): the biggest circle that fits inside it, then the
    biggest in what's left, and so on.
    """
    left, top, w, h = cv2.boundingRect(contour)
    mask = np.zeros((h + 2, w + 2), np.uint8)
    cv2.drawContours(mask, [contour], -1, 255, -1, offset=(1 - left, 1 - top))
    # Each pixel's distance from the edge of the blob: the radius of the biggest circle centred there
    depth = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    found = []
    # A ball partly behind another leaves a small circle, so carry on past those that are too small
    for _ in range(2 * MAX_BALLS):
        _, r, _, (x, y) = cv2.minMaxLoc(depth)
        if np.pi * r * r < MIN_AREA:
            break
        if r >= MIN_SPLIT_SIZE * expected_radius(y + top, ball_radius, height):
            found.append((x + left - 1.0, y + top - 1.0, r))
        cv2.circle(depth, (x, y), int(np.ceil(SPLIT_CLEARANCE * r)), 0, -1)
    return found


def runPipeline(image, llrobot):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    height = image.shape[0]
    balls = []
    for kind, ranges, colour, ball_radius in KINDS:
        for contour in find_blobs(hsv, ranges):
            area = cv2.contourArea(contour)
            if area < MIN_AREA:
                continue
            bx, by, bw, bh = cv2.boundingRect(contour)
            if by + bh >= height - BOTTOM_MARGIN:
                # Cut off by the bottom edge, so the visible width is the ball's diameter. The centre
                # goes that far below the top of the blob, which puts the circle's bottom at or past
                # the edge (LimelightCamera reads that as "at the bottom edge")
                if bh > bw * MAX_CUTOFF_ASPECT:
                    continue
                r = bw / 2.0
                x = bx + r
                y = by + r
            else:
                (x, y), r = cv2.minEnclosingCircle(contour)
                if r <= 0:
                    continue
                if (area / (np.pi * r * r) < MIN_CIRCULARITY
                        or r > MAX_BALL_SIZE * expected_radius(y, ball_radius, height)):
                    balls += [(cy + cr, kind, cx, cy, cr, contour, colour)
                              for cx, cy, cr in split_blob(contour, ball_radius, height)]
                    continue
            balls.append((y + r, kind, x, y, r, contour, colour))

    # The camera looks down at the floor, so the lowest ball in the image is the nearest
    balls.sort(key=lambda ball: -ball[0])
    balls = balls[:MAX_BALLS]

    llpython = [float(len(balls))]
    for _, kind, x, y, r, contour, colour in balls:
        llpython += [float(kind), float(x), float(y), float(r)]
        cv2.circle(image, (int(x), int(y)), int(r), colour, 2)

    largest = balls[0][5] if balls else np.array([[]])
    return largest, image, llpython
