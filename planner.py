"""All coordinates in table millimetres. Limits bound the centre of the carriage."""
from math import atan2, cos, sin, hypot, radians


def velocity(pos, goal, points, bounds, clearance, speed):
    x, y = pos
    dx, dy = goal[0] - x, goal[1] - y
    distance = hypot(dx, dy)
    if distance < 1 or not (0 <= x <= bounds[0] and 0 <= y <= bounds[1]):
        return 0, 0
    heading = atan2(dy, dx)
    horizon = min(distance, max(2 * clearance, speed * 0.6))
    nearby = [(px-x, py-y) for px, py in points if hypot(px-x, py-y) <= horizon + clearance]
    for degrees in (0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75, 90, -90):
        angle = heading + radians(degrees)
        ux, uy = cos(angle), sin(angle)
        if not (0 <= x + horizon*ux <= bounds[0] and 0 <= y + horizon*uy <= bounds[1]):
            continue
        for ox, oy in nearby:
            along = max(0, min(horizon, ox*ux + oy*uy))
            if hypot(ox-along*ux, oy-along*uy) <= clearance:
                break
        else:
            rate = min(speed, distance * 2)
            return ux*rate, uy*rate
    return 0, 0
