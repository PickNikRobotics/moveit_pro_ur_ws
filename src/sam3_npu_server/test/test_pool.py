# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause
import concurrent.futures
import threading
import time

import pytest

from sam3_npu_server.pool import SharedPromptResults, WorkerDied, WorkerPool, parse_cores


class FakeWorker:
    """Stands in for an NPU worker: sleeps, records what ran where and how many ran at once."""

    running = 0
    peak = 0
    lock = threading.Lock()

    def __init__(self, name, delay=0.2, fail_with=None):
        self.name, self.delay, self.fail_with, self.ran = name, delay, fail_with, []

    def infer(self, prompt):
        with FakeWorker.lock:
            FakeWorker.running += 1
            FakeWorker.peak = max(FakeWorker.peak, FakeWorker.running)
        try:
            time.sleep(self.delay)
            if self.fail_with is not None:
                raise self.fail_with
            self.ran.append(prompt)
            return f"{prompt}@{self.name}"
        finally:
            with FakeWorker.lock:
                FakeWorker.running -= 1


@pytest.fixture(autouse=True)
def reset_counters():
    FakeWorker.running = FakeWorker.peak = 0


def test_parse_cores():
    assert parse_cores("0") == ["0"]
    assert parse_cores(" 0, 1,2,3 ") == ["0", "1", "2", "3"]
    assert parse_cores(2) == ["2"]
    assert parse_cores("0+1+2+3") == ["0,1,2,3"]
    assert parse_cores("0+1, 2+3") == ["0,1", "2,3"]
    for bad in ("", "a", "0,0", "0,-1", "0+0", "0+1,1", "0+", "+1"):
        with pytest.raises(ValueError):
            parse_cores(bad)


def test_passes_run_on_different_workers_at_once():
    workers = [FakeWorker(str(i)) for i in range(3)]
    pool = WorkerPool(workers)
    futures = [concurrent.futures.Future() for _ in range(3)]
    started = time.perf_counter()
    for f, prompt in zip(futures, ("product", "toy", "tool")):
        pool.submit(f, prompt)
    results = sorted(f.result(timeout=5) for f in futures)
    assert time.perf_counter() - started < 0.5  # one delay, not three
    assert FakeWorker.peak == 3
    assert sorted(r.split("@")[0] for r in results) == ["product", "tool", "toy"]
    assert all(len(w.ran) == 1 for w in workers)
    pool.shutdown()


def test_more_passes_than_workers_queue_and_never_share_a_worker():
    pool = WorkerPool([FakeWorker("a", 0.05), FakeWorker("b", 0.05)])
    futures = [concurrent.futures.Future() for _ in range(6)]
    for i, f in enumerate(futures):
        pool.submit(f, f"p{i}")
    assert len({f.result(timeout=5) for f in futures}) == 6
    assert FakeWorker.peak == 2
    pool.shutdown()


def test_a_failed_pass_reports_its_error_and_keeps_the_worker():
    worker = FakeWorker("a", 0.01, fail_with=ValueError("bad input"))
    pool = WorkerPool([worker])
    f = concurrent.futures.Future()
    pool.submit(f, "product")
    with pytest.raises(ValueError):
        f.result(timeout=5)
    worker.fail_with = None
    g = concurrent.futures.Future()
    pool.submit(g, "toy")
    assert g.result(timeout=5) == "toy@a"
    assert pool.alive == 1
    pool.shutdown()


def test_a_dead_worker_is_dropped_and_the_pass_moves_to_another():
    dead = FakeWorker("dead", 0.01, fail_with=WorkerDied("gone"))
    pool = WorkerPool([dead, FakeWorker("ok", 0.05)])
    futures = [concurrent.futures.Future() for _ in range(3)]
    for i, f in enumerate(futures):
        pool.submit(f, f"p{i}")
    assert all(f.result(timeout=5).endswith("@ok") for f in futures)
    assert pool.alive == 1
    pool.shutdown()


def test_when_every_worker_dies_passes_fail_and_the_callback_runs():
    called = []
    pool = WorkerPool([FakeWorker("x", 0.01, fail_with=WorkerDied("gone"))], on_all_dead=called.append)
    f = concurrent.futures.Future()
    pool.submit(f, "product")
    with pytest.raises(WorkerDied):
        f.result(timeout=5)
    assert pool.alive == 0 and len(called) == 1
    g = concurrent.futures.Future()
    pool.submit(g, "toy")
    with pytest.raises(WorkerDied):
        g.result(timeout=5)
    pool.shutdown()


def test_shared_results_hand_a_running_pass_to_the_second_caller():
    shared = SharedPromptResults(4)
    f1, owner1 = shared.claim("img", "product")
    f2, owner2 = shared.claim("img", "product")
    assert owner1 and not owner2 and f1 is f2
    f3, owner3 = shared.claim("img", "toy")
    assert owner3 and f3 is not f1
    f1.set_result("masks")
    assert shared.claim("img", "product")[0].result() == "masks"


def test_shared_results_new_image_failure_and_eviction():
    shared = SharedPromptResults(2)
    f, _ = shared.claim("img1", "product")
    g, owner = shared.claim("img2", "product")
    assert owner and g is not f  # another picture starts over
    shared.forget("img2", "product", g)  # a failed pass is computed again next time
    assert shared.claim("img2", "product")[1]
    shared.claim("img2", "toy")
    shared.claim("img2", "tool")  # the oldest (product) goes
    assert shared.claim("img2", "product")[1]
    assert not shared.claim("img2", "tool")[1]


def test_shared_results_off_keeps_nothing():
    shared = SharedPromptResults(0)
    assert shared.claim("img", "product")[1] and shared.claim("img", "product")[1]
    with pytest.raises(ValueError):
        SharedPromptResults(-1)
