"""Keep the public report and command topics outside the robot namespace."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from patrol import PatrolIO  # noqa: E402


class PatrolTest(unittest.TestCase):
    def test_topic_scope(self):
        io = PatrolIO.__new__(PatrolIO)
        io.robot = "robot1"
        self.assertEqual(io.scope("/report"), "/report")
        self.assertEqual(io.scope("/patrol/command"), "/patrol/command")
        self.assertEqual(io.scope("/tf"), "/robot1/tf")


if __name__ == "__main__":
    unittest.main()
