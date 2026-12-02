# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause
"""Sharing and scheduling SAM3 passes across requests and NPU workers. Plain Python: no ROS, no NPU.

SharedPromptResults holds one future per prompt for the most recent image, finished or still running, so
a request that asks for a prompt another request is already computing on the same picture waits for that
pass instead of starting its own. WorkerPool hands each pass to whichever NPU worker is free, so the
prompts of concurrent requests run on different cores at once.
"""

import collections
import concurrent.futures
import queue
import threading


def parse_cores(text) -> list:
    """One worker per comma-separated entry of text such as "0", "0,1,2,3" or "0+1+2+3".

    An entry is one NPU core id, or several joined with "+" for a context compiled to run one pass across
    those cores together (QNN num_cores). Each entry comes back as its core ids joined with ",", the form
    AppBuilder's coreIdsStr takes: "0,1,2,3" gives ["0", "1", "2", "3"], "0+1+2+3" gives ["0,1,2,3"].
    """
    groups = [[c.strip() for c in entry.split("+")] for entry in str(text).split(",") if entry.strip()]
    if not groups or not all(c.isdigit() for group in groups for c in group):
        raise ValueError(f"cores must be comma-separated NPU core ids, or ids joined with '+', got '{text}'")
    ids = [c for group in groups for c in group]
    if len(set(ids)) != len(ids):
        raise ValueError(f"cores lists a core twice: '{text}'")
    return [",".join(group) for group in groups]


class WorkerDied(RuntimeError):
    """A worker can no longer serve passes; the pool drops it."""


class SharedPromptResults:
    """One future per prompt for the most recent image; a different image empties it.

    The futures hold outputs from before the confidence threshold, so callers asking with different
    thresholds share them. Prompts are matched exactly as sent. At most max_prompts futures are kept (the
    oldest goes first; whoever already holds an evicted one still gets its result). max_prompts 0 keeps
    nothing, so every request computes its own prompts.
    """

    def __init__(self, max_prompts: int):
        if max_prompts < 0:
            raise ValueError("max_prompts must not be negative")
        self.max_prompts = max_prompts
        self._lock = threading.Lock()
        self._digest = None
        self._by_prompt = collections.OrderedDict()

    def claim(self, digest: str, prompt: str):
        """(future, owner): owner is True when the caller must compute the prompt and set the future."""
        with self._lock:
            if digest != self._digest:
                self._digest, self._by_prompt = digest, collections.OrderedDict()
            future = self._by_prompt.get(prompt)
            if future is not None:
                return future, False
            future = concurrent.futures.Future()
            if self.max_prompts > 0:
                self._by_prompt[prompt] = future
                while len(self._by_prompt) > self.max_prompts:
                    self._by_prompt.popitem(last=False)
            return future, True

    def forget(self, digest: str, prompt: str, future):
        """Drop a failed pass, so the next request for that prompt computes it again."""
        with self._lock:
            if digest == self._digest and self._by_prompt.get(prompt) is future:
                del self._by_prompt[prompt]


class WorkerPool:
    """Runs passes on free workers, one pass per worker at a time, as many at once as there are workers.

    A worker is any object with infer(*args) returning the outputs and raising WorkerDied when it is gone.
    A dead worker is dropped; on_all_dead is called when none is left.
    """

    def __init__(self, workers, on_all_dead=None):
        if not workers:
            raise ValueError("at least one worker is needed")
        self._free = queue.Queue()
        for worker in workers:
            self._free.put(worker)
        self._alive = len(workers)
        self._lock = threading.Lock()
        self._on_all_dead = on_all_dead
        self._threads = concurrent.futures.ThreadPoolExecutor(max_workers=len(workers),
                                                              thread_name_prefix="sam3_pass")

    @property
    def alive(self) -> int:
        with self._lock:
            return self._alive

    def submit(self, future, *args):
        """Run one pass on the next free worker and put its outputs (or its error) in `future`."""
        self._threads.submit(self._run, future, args)

    def _run(self, future, args):
        if not future.set_running_or_notify_cancel():
            return
        while True:
            if self.alive == 0:
                future.set_exception(WorkerDied("no NPU worker is left"))
                return
            try:
                worker = self._free.get(timeout=1.0)
            except queue.Empty:
                continue
            try:
                outputs = worker.infer(*args)
            except WorkerDied as error:
                with self._lock:
                    self._alive -= 1
                    none_left = self._alive == 0
                if none_left:
                    future.set_exception(error)
                    if self._on_all_dead is not None:
                        self._on_all_dead(error)
                    return
                continue  # try the pass again on another worker
            except Exception as error:  # noqa: BLE001 -- the pass failed, the worker is fine
                self._free.put(worker)
                future.set_exception(error)
                return
            self._free.put(worker)
            future.set_result(outputs)
            return

    def shutdown(self):
        self._threads.shutdown(wait=False, cancel_futures=True)
