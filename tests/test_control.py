import math
import unittest
from g9.control import Controller, Observation, Pose
from g9.simulation import run, Vehicle, ray_rectangle, overlaps


class BehaviourTests(unittest.TestCase):
    def test_follow_lead_brakes_without_collision(self):
        rows,s=run("follow")
        self.assertEqual(s["collisions"],0)
        self.assertGreater(s["min_same_lane_gap_m"],3)
        self.assertLess(rows[390]["speed"],rows[200]["speed"])
        self.assertLess(abs(s["final_y_m"]),0.05)

    def test_overtake_completes_and_returns(self):
        rows,s=run("overtake")
        self.assertEqual(s["collisions"],0)
        self.assertIn("COMPLETE",s["states"])
        self.assertGreater(max(r["y"] for r in rows),3.2)
        self.assertLess(abs(s["final_y_m"]),0.2)
        self.assertGreater(s["final_x_m"],55)

    def test_adjacent_vehicle_prevents_overtaking(self):
        _,s=run("blocked")
        self.assertNotIn("CHANGE_LEFT",s["states"])
        self.assertEqual(s["collisions"],0)
        self.assertLess(s["final_speed_mps"],0.1)

    def test_stale_inputs_stop(self):
        c=Controller()
        c.last_speed=4
        self.assertEqual(c.step(Pose(speed=4),Observation(fresh=False),.05).speed,0)
        _,s=run("dropout")
        self.assertEqual(s["collisions"],0)
        self.assertLess(s["final_speed_mps"],.01)

    def test_missing_lane_stops(self):
        self.assertEqual(Controller().step(Pose(),Observation(lane_valid=False),.05).speed,0)

    def test_ray_and_oriented_collision(self):
        self.assertAlmostEqual(ray_rectangle(0,0,1,0,Vehicle(10,0)),7.9)
        self.assertTrue(math.isinf(ray_rectangle(0,0,0,1,Vehicle(10,0))))
        self.assertFalse(overlaps(Vehicle(0,0),Vehicle(10,0)))
        self.assertTrue(overlaps(Vehicle(0,0,yaw=.2),Vehicle(1,0)))

    def test_invalid_range_and_timestep(self):
        c=Controller()
        self.assertEqual(c.step(Pose(),Observation(gap=math.nan),.05).speed,0)
        with self.assertRaises(ValueError):c.step(Pose(),Observation(),0)


if __name__ == "__main__":unittest.main()
