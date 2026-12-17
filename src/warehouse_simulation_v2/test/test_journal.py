import json
from pathlib import Path
import threading
import time
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import PoseStamped

from warehouse_simulation_v2.journal import RunJournal
from warehouse_simulation_v2.mission import Mission
from warehouse_simulation_v2.traffic import Traffic


def test_pose_io_failure_does_not_stop_permits(tmp_path, monkeypatch):
    # Exercise both real callbacks with a controlled ROS clock and no DDS traffic.
    node = object.__new__(Mission)
    clock = Mock()
    node.get_clock = lambda: clock
    node.get_logger = Mock()
    node.status, node.permit = Mock(), Mock()
    node.start = time.monotonic()
    node.batch_stamp = None
    node.injecting = node.allowed = False
    node.headings, node.last_sample, node.last_seen = {}, {}, {}
    node.robots = ('robot1',)
    node.lock = threading.RLock()
    node.traffic = Traffic(None, node.robots, node.record)
    node.journal = RunJournal(tmp_path)
    msg = PoseStamped()
    msg.header.frame_id = 'course_map'

    def tick(sec, send_pose=True):
        clock.now.return_value.nanoseconds = sec * 10**9
        if send_pose:
            msg.header.stamp.sec = sec
            msg.pose.position.x = float(sec)
            node.pose('robot1', msg)
        node.publish_permit()

    writing, release = threading.Event(), threading.Event()
    original = Path.open
    failures = []

    def unavailable(path, mode='r', *args, **kwargs):
        if path.parent == tmp_path and mode == 'a':
            failures.append(path.name)
            writing.set()
            release.wait(3)
            raise FileNotFoundError(str(path))
        return original(path, mode, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', unavailable)
    try:
        tick(1)
        assert writing.wait(2)
        tick(2)
        assert node.traffic.poses['robot1'][0] == (2., 0.)
        tick(3, send_pose=False)
        tick(4)
        assert [call.args[0].data for call in node.permit.publish.call_args_list] == [
            True, True, False, True]
    finally:
        release.set()
        node.journal.close()
    assert failures == ['poses.jsonl', 'events.jsonl']
    poses = (tmp_path/'poses.jsonl').read_text().splitlines()
    assert [json.loads(row)[0] for row in poses] == [1, 2, 4]
    events = (tmp_path/'events.jsonl').read_text().splitlines()
    assert events == [call.args[0].data for call in node.status.publish.call_args_list]


def test_restore_missing_folder_and_reject_incomplete_log(tmp_path):
    folder = tmp_path/'mission'
    journal = RunJournal(folder)
    journal.append('poses.jsonl', '[1]')
    journal.append('poses.jsonl', '[2]')
    journal.close()
    assert (folder/'poses.jsonl').read_text() == '[1]\n[2]\n'

    blocked = tmp_path/'file'
    blocked.touch()
    journal = RunJournal(blocked)
    journal.append('events.jsonl', '{}')
    with pytest.raises(OSError):
        journal.close()
