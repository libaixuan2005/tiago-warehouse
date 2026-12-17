"""Keep ROS callbacks independent of transient failures in the run directory."""
import logging
from queue import SimpleQueue
import threading
import time


class RunJournal:
    def __init__(self, folder):
        self.folder = folder
        self.queue = SimpleQueue()
        self.lock = threading.Lock()
        self.closed = False
        self.error = None
        self.worker = threading.Thread(target=self._run, name='mission-log', daemon=True)
        self.worker.start()

    def append(self, name, line):
        with self.lock:
            if not self.closed:
                self.queue.put((name, line + '\n'))

    def _run(self):
        # Retain the two small JSONL streams for the duration of this run. This
        # also allows repair after a partial write or replacement of a directory.
        history = {}
        retry_at = {}
        while True:
            entry = self.queue.get()
            if entry is None:
                break
            name, line = entry
            history.setdefault(name, []).append(line)
            if time.monotonic() < retry_at.get(name, 0):
                continue
            try:
                if name in retry_at:
                    self._restore(name, history[name])
                    del retry_at[name]
                else:
                    with (self.folder / name).open('a', encoding='utf-8') as stream:
                        stream.write(line)
            except OSError as exc:
                if name not in retry_at:
                    logging.warning('暂存任务日志，等待恢复写入 %s', exc)
                retry_at[name] = time.monotonic() + .5

        # Final snapshots must be complete before summary.json signals completion.
        for name, lines in history.items():
            for attempt in range(4):
                try:
                    self._restore(name, lines)
                    break
                except OSError as exc:
                    if attempt == 3:
                        self.error = exc
                    else:
                        time.sleep(.25)

    def _restore(self, name, lines):
        self.folder.mkdir(parents=True, exist_ok=True)
        target = self.folder / name
        tmp = target.with_suffix('.jsonl.tmp')
        tmp.write_text(''.join(lines), encoding='utf-8')
        tmp.replace(target)

    def close(self):
        with self.lock:
            if not self.closed:
                self.closed = True
                self.queue.put(None)
        self.worker.join(timeout=5)
        if self.worker.is_alive():
            raise TimeoutError('等待任务日志落盘超时')
        if self.error:
            raise self.error
