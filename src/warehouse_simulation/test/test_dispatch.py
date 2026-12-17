"""Exercise the assignment and wait path used at a shared intersection."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "scripts"))
from delivery_scene import ROBOT_STARTS  # noqa: E402
from dispatch import Reservations, assign  # noqa: E402
from warehouse_map import WarehouseMap  # noqa: E402


class DispatchTest(unittest.TestCase):
    def test_dispatch_minimizes_known_map_empty_travel(self):
        world = WarehouseMap(PACKAGE)
        jobs, _ = assign(world, ROBOT_STARTS, "shelf5:B,shelf2:A,shelf1:C")
        self.assertEqual(jobs, {"robot1": ("shelf1", "C"), "robot2": ("shelf2", "A"),
                                "robot3": ("shelf5", "B")})

    def test_crossing_waiter_moves_after_first_robot_clears(self):
        world = SimpleNamespace(
            planner=SimpleNamespace(rectangles=[]),
            goals={"east": (2, 0), "north": (0, 2)},
            route=lambda start, goal: [start, goal])
        waiting = threading.Event()
        events = []

        def record(phase, **fields):
            events.append((phase, fields))
            if phase == "TRAFFIC_WAIT":
                waiting.set()

        traffic = Reservations(world, ("robot1", "robot2"), record)
        traffic.update("robot1", (-2, 0))
        traffic.update("robot2", (0, -2))
        traffic.reserve("robot1", "east")
        with ThreadPoolExecutor(max_workers=1) as workers:
            future = workers.submit(traffic.reserve, "robot2", "north", 2)
            self.assertTrue(waiting.wait(1))
            self.assertFalse(future.done())
            self.assertEqual(events[-1][1]["blockers"], ["robot1"])
            traffic.update("robot1", (2, 0))
            traffic.arrived("robot1")
            self.assertEqual(future.result(timeout=1), [(0, -2), (0, 2)])
        self.assertEqual(events[-1][0], "ROUTE_RESERVED")


if __name__ == "__main__":
    unittest.main()
