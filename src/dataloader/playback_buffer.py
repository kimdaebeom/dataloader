"""Bounded FIFO read-ahead, independent of ROS and playback timestamps."""

import queue
import threading


class ReadAhead:
    """One producer prepares events in order; the playback thread consumes them.

    At most capacity prepared events plus one in-flight event are retained.
    close() cancels queue waits and joins the producer before resources are reused.
    """

    def __init__(self, events, prepare, capacity):
        if capacity < 1:
            raise ValueError("read-ahead capacity must be positive")
        self.queue = queue.Queue(maxsize=capacity)
        self.ready = threading.Event()
        self.stopped = threading.Event()
        self.error = None
        self._events = events
        self._prepare = prepare
        self._thread = threading.Thread(target=self._run, name="dataloader-read-ahead", daemon=True)

    def start(self):
        self._thread.start()
        return self

    def _run(self):
        try:
            for event in self._events:
                if self.stopped.is_set():
                    break
                value = self._prepare(event)
                while not self.stopped.is_set():
                    try:
                        self.queue.put(value, timeout=0.05)
                        if self.queue.full():
                            self.ready.set()
                        break
                    except queue.Full:
                        pass
        except BaseException as exc:
            self.error = exc
        finally:
            self.ready.set()

    def get(self, timeout=0.05):
        try:
            return self.queue.get(timeout=timeout)
        except queue.Empty:
            if self.error is not None:
                raise RuntimeError("read-ahead worker failed") from self.error
            raise

    def close(self):
        self.stopped.set()
        self._thread.join()


class ExecutorReadAhead:
    """Bounded executor submissions consumed in source order.

    Completed results and in-flight tasks share the same capacity. Slow tasks
    cannot reorder publication or cause the rest of the recording to be queued.
    """

    def __init__(self, events, prepare, capacity, executor):
        from collections import deque
        if capacity < 1:
            raise ValueError("read-ahead capacity must be positive")
        self._events = iter(events)
        self._prepare = prepare
        self._capacity = capacity
        self._executor = executor
        self._pending = deque()
        self.ready = threading.Event()
        self._lock = threading.Lock()
        self._initial_done = 0
        self._closed = False

    def start(self):
        from itertools import islice
        initial = list(islice(self._events, self._capacity))
        self._initial_count = len(initial)
        if not initial:
            self.ready.set()
        for event in initial:
            future = self._executor.submit(self._prepare, event)
            self._pending.append(future)
            future.add_done_callback(self._initial_completed)
        return self

    def _initial_completed(self, _future):
        with self._lock:
            self._initial_done += 1
            if self._initial_done == self._initial_count:
                self.ready.set()

    def get(self, timeout=0.05):
        from concurrent.futures import TimeoutError as FutureTimeout
        if not self._pending:
            raise queue.Empty
        future = self._pending[0]
        try:
            value = future.result(timeout=timeout)
        except FutureTimeout as exc:
            if not future.done():
                raise queue.Empty from exc
            # The result may become ready between the timeout and done().
            try:
                value = future.result()
            except Exception as worker_exc:
                raise RuntimeError("read-ahead worker failed") from worker_exc
        except Exception as exc:
            raise RuntimeError("read-ahead worker failed") from exc
        self._pending.popleft()
        try:
            event = next(self._events)
        except StopIteration:
            pass
        else:
            if not self._closed:
                self._pending.append(self._executor.submit(self._prepare, event))
        return value

    def close(self):
        self._closed = True
        # Let executor.shutdown(wait=True) drain the bounded submitted work.
        # Individual Future.cancel() can deadlock older Python executors
        # (CPython #94440). No new events are submitted after close.
        self._pending.clear()
