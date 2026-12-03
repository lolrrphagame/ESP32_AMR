"""Pi-local LiDAR coverage for straight Manual moves and in-place turns."""
import math

from amr_navigation_link import valid_pose

FOOTPRINT_RADIUS = .28
STOP_DISTANCE = .10
MAX_BEAM_GAP = math.radians(5)
# Age of the first beam in the Pi-local LaserScan, as on the previous gate.
SCAN_MAX_AGE_NS = 500_000_000


def scan_stamp(scan):
    if (scan.header.frame_id != 'laser_frame'
            or not all(map(math.isfinite, (scan.range_min, scan.range_max, scan.angle_min,
                                           scan.angle_max, scan.angle_increment)))
            or not 0 <= scan.range_min < scan.range_max
            or not 0 < scan.angle_increment <= MAX_BEAM_GAP
            or len(scan.ranges) < 2 or scan.angle_min >= scan.angle_max
            or not math.isclose(scan.angle_min + scan.angle_increment * (len(scan.ranges) - 1),
                                scan.angle_max, abs_tol=scan.angle_increment * 1.1)):
        return 0
    return scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec


def safe_directions(scan, transform):
    """Unknown rays block the sector the chassis is about to occupy."""
    p, q = transform.translation, transform.rotation
    if not valid_pose(p, q) or abs(q.x) > .01 or abs(q.y) > .01:
        return set()
    offset = math.hypot(p.x, p.y)
    horizon = FOOTPRINT_RADIUS + STOP_DISTANCE + offset
    if (offset > .10 or scan.range_min >= FOOTPRINT_RADIUS - offset
            or scan.range_max <= horizon):
        return set()

    yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
    angles, nearby = [], []
    finite = False
    for index, value in enumerate(scan.ranges):
        valid_hit = math.isfinite(value) and 0 < value and scan.range_min <= value <= scan.range_max
        if not valid_hit and value != math.inf:
            continue
        angle = scan.angle_min + index * scan.angle_increment + yaw
        angles.append(angle % math.tau)
        finite |= valid_hit
        if valid_hit and value <= horizon:
            nearby.append((p.x + value * math.cos(angle), p.y + value * math.sin(angle)))
    if not finite:
        return set()

    # From the laser, the rays tangent to the centre line at the circular
    # footprint's sides delimit the parts swept by forward and reverse motion.
    lower = math.atan2(-FOOTPRINT_RADIUS - p.y, -p.x)
    upper = math.atan2(FOOTPRINT_RADIUS - p.y, -p.x)
    clear = set()
    for direction, start, end in ((1, lower, upper), (-1, upper, lower), (0, 0., math.tau)):
        width = (end - start) % math.tau if direction else math.tau
        bearings = sorted((angle - start) % math.tau for angle in angles)
        if direction:
            bearings = [0., *(angle for angle in bearings if angle < width), width]
        else:
            bearings.append(bearings[0] + math.tau)
        if any(b - a > MAX_BEAM_GAP for a, b in zip(bearings, bearings[1:])):
            continue
        extent = direction * STOP_DISTANCE
        for x, y in nearby:
            if direction * x < 0:
                continue
            nearest = min(max(x, min(0., extent)), max(0., extent))
            if math.hypot(x - nearest, y) <= FOOTPRINT_RADIUS:
                break
        else:
            clear.add(direction)
    return clear
