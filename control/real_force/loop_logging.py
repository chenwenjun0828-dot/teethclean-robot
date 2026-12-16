"""Bounded asynchronous loop trace and final JSON. No robot operations."""
import csv
import json
from pathlib import Path
import queue
import threading

import numpy as np

from .gravity_comp import save_json


def json_value(value):
    """Missing/nonfinite observations remain null, never fabricated zeroes."""
    if isinstance(value, dict):
        return {str(k): json_value(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [json_value(v) for v in value]
    if isinstance(value, (float, np.floating)):
        return float(value) if np.isfinite(value) else None
    if isinstance(value, np.integer):
        return int(value)
    if isinstance(value, np.bool_):
        return bool(value)
    return value


class LoopLogger:
    FIELDS = ('phase', 'monotonic_s', 'robot_time_s', 'sample_time_s', 'sample_age_s',
              'raw_device', 'raw_si', 'force_unfiltered_base_N', 'force_base_N',
              'normal_force_N', 'tangent_force_N', 'target_force_N', 'core_offset_m',
              'committed_offset_m', 'feed_scale', 'virtual_time_s', 'source_time_s',
              'actual_tcp', 'requested_tcp', 'sent_tcp', 'q', 'dq', 'limited', 'overrun_s',
              'sent', 'send_attempted', 'reason')

    def __init__(self, out, *, capacity=4096):
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=False)
        self._stream = (self.out/'force_loop_trace.csv').open('x', newline='', encoding='utf-8')
        self._writer = csv.DictWriter(self._stream, fieldnames=self.FIELDS)
        try:
            self._writer.writeheader()
            self._stream.flush()  # fail before robot connection if directory is unwritable
        except BaseException:
            self._stream.close()
            raise
        self._queue = queue.Queue(maxsize=capacity)
        self._error = None
        self._closing = threading.Event()
        self._thread = threading.Thread(target=self._write_loop, daemon=True, name='force-loop-logger')
        self._thread.start()

    def check(self):
        if self._error is not None:
            raise RuntimeError('Loop trace writer failed: '+str(self._error))

    def write(self, row):
        self.check()
        record = json_value(row)
        try:
            self._queue.put_nowait(record)
        except queue.Full as exc:
            raise RuntimeError('Loop trace queue overflow') from exc

    def _write_loop(self):
        try:
            while not self._closing.is_set() or not self._queue.empty():
                try:
                    record = self._queue.get(timeout=.02)
                except queue.Empty:
                    continue
                values = {key: json.dumps(value, ensure_ascii=False, allow_nan=False)
                          if isinstance(value, (list, dict)) else value for key, value in record.items()}
                self._writer.writerow(values)
            self._stream.flush()
        except Exception as exc:
            self._error = exc
        finally:
            try:
                self._stream.close()
            except Exception as exc:
                self._error = exc

    def close(self):
        self._closing.set()
        self._thread.join(timeout=5.)
        if self._thread.is_alive():
            raise RuntimeError('Loop trace writer did not terminate')
        self.check()

    def save_summary(self, summary):
        save_json(self.out/'run_summary.json', json_value(summary))
