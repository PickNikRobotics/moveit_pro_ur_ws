# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause
"""One SAM3 context on one NPU core (or one group of cores), in its own process.

QAI AppBuilder supports one context per process but not two contexts running inference at once from one
process, so each NPU core gets a worker process of its own. The server spawns them before anything in it
touches QNN (a process forked after QNN is set up inherits FastRPC state it cannot use). Each worker loads
the merged context on its core, warms it up, then runs one pass per message from the server: the
preprocessed image and the prompt's tokens in, the compact outputs (core.compact_outputs) back.

core_id can name several cores ("0,1,2,3", from cores "0+1+2+3"), for a context compiled with QNN's
num_cores: each pass then runs across all of them, and that one worker is the only one using them.
"""

import os
import signal
import time

import numpy as np

from sam3_npu_server import core
from sam3_npu_server.pool import WorkerDied

EXPECTED_INPUTS = {"image", "text_tokens"}
EXPECTED_OUTPUTS = {"pred_logits", "pred_masks", "presence_logit_dec"}


def worker_main(conn, core_id: str, model_path: str, lib_dir: str):
    """Process entry point; talks to the server over `conn` until it sends None or goes away."""
    # Ctrl-C reaches the whole process group; the server decides when workers stop, so they can release
    # their contexts (a process that exits holding DSP buffers has leaked them on Qualcomm boards).
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    ctx = None
    try:
        from qai_appbuilder import DataType, LogLevel, PerfProfile, ProfilingLevel, QNNConfig, QNNContext, Runtime

        QNNConfig.Config(Runtime.HTP, LogLevel.WARN, ProfilingLevel.OFF)
        started = time.perf_counter()
        ctx = QNNContext(
            model_name=f"sam3_npu_core{core_id.replace(',', '-')}",
            model_path=model_path,
            backend_lib_path=os.path.join(lib_dir, "libQnnHtp.so"),
            system_lib_path=os.path.join(lib_dir, "libQnnSystem.so"),
            input_data_type=DataType.FLOAT,
            output_data_type=DataType.FLOAT,
            coreIdsStr=core_id,
        )
        input_names = [core.logical_name(n) for n in ctx.getInputName()]
        output_names = [core.logical_name(n) for n in ctx.getOutputName()]
        output_shapes = [tuple(s) for s in ctx.getOutputShapes()]
        # AppBuilder logs a failed context load and carries on with no graph, so check what it loaded.
        if set(input_names) != EXPECTED_INPUTS or not EXPECTED_OUTPUTS <= set(output_names):
            raise RuntimeError(f"{model_path} did not load as the merged SAM3 graph on core {core_id}: inputs "
                               f"{input_names}, outputs {output_names}. Check the QNN log above and the NPU.")
        load_s = time.perf_counter() - started

        def infer(image_nchw, tokens):
            feeds = {"image": image_nchw, "text_tokens": tokens}
            outputs = ctx.Inference([np.ascontiguousarray(feeds[n], dtype=np.float32) for n in input_names],
                                    PerfProfile.BURST)
            return {name: np.asarray(value, dtype=np.float32).reshape(shape)
                    for name, shape, value in zip(output_names, output_shapes, outputs)}

        # One pass before serving, so the first request does not pay the HTP's first-run setup.
        started = time.perf_counter()
        from sam3_npu_server.tokenizer import Sam3Tokenizer

        tokens = np.asarray(Sam3Tokenizer(context_length=core.TOKEN_COUNT)("an object"), np.float32)
        infer(np.zeros((1, 3, core.INPUT_SIZE, core.INPUT_SIZE), np.float32), tokens.reshape(1, core.TOKEN_COUNT))
        conn.send(("ready", {"load_s": load_s, "warm_up_s": time.perf_counter() - started}))
    except Exception as error:  # noqa: BLE001 -- reported to the server, which decides
        conn.send(("failed", f"{type(error).__name__}: {error}"))
        if ctx is not None:
            ctx.release()
        return

    try:
        while True:
            try:
                message = conn.recv()
            except (EOFError, OSError):
                break  # the server is gone
            if message is None:
                break
            try:
                conn.send(("ok", core.compact_outputs(infer(*message))))
            except Exception as error:  # noqa: BLE001 -- one failed pass goes back to its request
                conn.send(("error", f"{type(error).__name__}: {error}"))
    finally:
        ctx.release()


class NpuWorker:
    """The server's handle on one worker process. One pass at a time (WorkerPool sees to that)."""

    def __init__(self, mp_context, core_id: str, model_path: str, lib_dir: str):
        self.core_id = core_id
        self._conn, child = mp_context.Pipe()
        self._proc = mp_context.Process(target=worker_main, args=(child, core_id, model_path, lib_dir),
                                        name=f"sam3_npu_core{core_id.replace(',', '-')}", daemon=True)
        self._proc.start()
        child.close()

    def wait_ready(self, timeout: float) -> dict:
        """The worker's load and warm-up times once it is ready; raises when it failed or took too long."""
        if not self._conn.poll(timeout):
            raise RuntimeError(f"core {self.core_id}: no answer within {timeout:.0f} s of starting")
        try:
            kind, payload = self._conn.recv()
        except (EOFError, OSError) as error:
            raise RuntimeError(f"core {self.core_id}: the worker exited while starting "
                               f"(exit code {self._proc.exitcode})") from error
        if kind != "ready":
            raise RuntimeError(f"core {self.core_id}: {payload}")
        return payload

    def infer(self, image_nchw, tokens):
        try:
            self._conn.send((image_nchw, tokens))
            kind, payload = self._conn.recv()
        except (EOFError, OSError, BrokenPipeError) as error:
            raise WorkerDied(f"the NPU worker on core {self.core_id} exited "
                             f"(exit code {self._proc.exitcode})") from error
        if kind != "ok":
            raise RuntimeError(f"core {self.core_id}: {payload}")
        return payload

    def close(self, timeout: float = 10.0):
        """Ask the worker to release its context and exit; kill it if it does not."""
        try:
            self._conn.send(None)
        except (OSError, BrokenPipeError):
            pass
        self._proc.join(timeout)
        if self._proc.is_alive():
            self._proc.kill()
            self._proc.join(1.0)
        self._conn.close()
