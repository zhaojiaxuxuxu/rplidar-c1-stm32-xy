import math
import unittest

from planner import velocity


class PlanningTests(unittest.TestCase):
    def run_path(self, points):
        pos = (50, 150)
        goal = (550, 150)
        for _ in range(600):
            vx, vy = velocity(pos, goal, points, (600, 300), 22, 60)
            pos = pos[0]+vx*.05, pos[1]+vy*.05
            for p in points:
                self.assertGreater(math.dist(pos, p), 22)
        self.assertLess(math.dist(pos, goal), 1)

    def test_clear(self):
        self.run_path([])

    def test_obstacle(self):
        self.run_path([(300+24*math.cos(i/10), 150+24*math.sin(i/10)) for i in range(63)])

    def test_blocked(self):
        self.assertEqual(velocity((50,50),(90,90),[(50,52)],(100,100),10,5), (0,0))
