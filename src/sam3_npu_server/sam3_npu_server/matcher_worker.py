# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause
"""GraspScout's matcher (DINOv2-small, 256-d crop embeddings) on the NPU, in a worker process of its own.

The context binary is compiled from GraspScout's matcher.onnx with a fixed batch (see
design_docs/iq10_sam3_npu_sidecar.md), so requests are cut into batches of that size and the last one is
padded with zeros. Like the SAM3 worker it is a separate process because AppBuilder cannot run two
contexts at once from one process. Crops arrive as uint8 RGB, already padded to a square and resized;
normalize() finishes GraspScout's prep_crop, with the same operations, so the network input is the same.
"""

import os
import signal
import time

import numpy as np

from sam3_npu_server.pool import WorkerDied

# GraspScout's prep_crop normalization (graspscout/core.py MEAN and STD), ImageNet's.
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


def normalize(crops_u8: np.ndarray) -> np.ndarray:
    """N x S x S x 3 uint8 RGB to the matcher's N x 3 x S x S float32 input, as prep_crop computes it."""
    if crops_u8.ndim != 4 or crops_u8.shape[3] != 3 or crops_u8.dtype != np.uint8:
        raise ValueError(f"crops must be N x S x S x 3 uint8, got {crops_u8.shape} {crops_u8.dtype}")
    return np.ascontiguousarray(((crops_u8.astype(np.float32) / 255 - MEAN) / STD).transpose(0, 3, 1, 2))


def crops_from_request(count: int, size: int, pixels, max_crops: int, expected_size: int) -> np.ndarray:
    """An EmbedCrops request's bytes as count x size x size x 3 uint8; ValueError says what is wrong."""
    if not 1 <= count <= max_crops:
        raise ValueError(f"send 1 to {max_crops} crops, got {count}")
    if size != expected_size:
        raise ValueError(f"crops must be {expected_size} x {expected_size} (the matcher's input), got {size}")
    data = np.frombuffer(pixels, np.uint8)
    if data.size != count * size * size * 3:
        raise ValueError(f"{count} crops of {size} x {size} x 3 need {count * size * size * 3} bytes, got {data.size}")
    return data.reshape(count, size, size, 3)


def batches(x: np.ndarray, batch: int):
    """(chunk of exactly `batch` rows, how many of them are real) over x, the last one padded with zeros."""
    for start in range(0, len(x), batch):
        chunk = x[start:start + batch]
        real = len(chunk)
        if real < batch:
            chunk = np.concatenate([chunk, np.zeros((batch - real, *x.shape[1:]), x.dtype)])
        yield chunk, real


def worker_main(conn, core_id: str, model_path: str, lib_dir: str):
    """Process entry point; talks to the server over `conn` until it sends None or goes away."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # the server decides when workers stop (see npu_worker)
    ctx = None
    try:
        from qai_appbuilder import DataType, LogLevel, PerfProfile, ProfilingLevel, QNNConfig, QNNContext, Runtime

        QNNConfig.Config(Runtime.HTP, LogLevel.WARN, ProfilingLevel.OFF)
        started = time.perf_counter()
        ctx = QNNContext(
            model_name=f"graspscout_matcher_core{core_id.replace(',', '-')}",
            model_path=model_path,
            backend_lib_path=os.path.join(lib_dir, "libQnnHtp.so"),
            system_lib_path=os.path.join(lib_dir, "libQnnSystem.so"),
            input_data_type=DataType.FLOAT,
            output_data_type=DataType.FLOAT,
            coreIdsStr=core_id,
        )
        in_shapes = [tuple(s) for s in ctx.getInputShapes()]
        out_shapes = [tuple(s) for s in ctx.getOutputShapes()]
        # AppBuilder logs a failed load and carries on with no graph, so check what it loaded.
        if len(in_shapes) != 1 or len(in_shapes[0]) != 4 or in_shapes[0][1] != 3 or in_shapes[0][2] != in_shapes[0][3] \
                or len(out_shapes) != 1 or len(out_shapes[0]) != 2 or out_shapes[0][0] != in_shapes[0][0]:
            raise RuntimeError(f"{model_path} did not load as the GraspScout matcher on core {core_id}: inputs "
                               f"{in_shapes}, outputs {out_shapes}. Check the QNN log above and the NPU.")
        batch, _, size, _ = in_shapes[0]
        dim = out_shapes[0][1]
        load_s = time.perf_counter() - started

        def embed(crops_u8):
            x = normalize(crops_u8)
            if x.shape[2:] != (size, size):
                raise ValueError(f"crops must be {size} x {size}, got {x.shape[2]} x {x.shape[3]}")
            out = []
            for chunk, real in batches(x, batch):
                y = np.asarray(ctx.Inference([chunk], PerfProfile.BURST)[0], np.float32).reshape(batch, dim)
                out.append(y[:real])
            emb = np.concatenate(out) if out else np.zeros((0, dim), np.float32)
            if not np.isfinite(emb).all():
                raise RuntimeError("the matcher returned non-finite embeddings")
            return emb

        started = time.perf_counter()
        embed(np.zeros((1, size, size, 3), np.uint8))  # the HTP's first-run setup, before serving
        conn.send(("ready", {"load_s": load_s, "warm_up_s": time.perf_counter() - started,
                             "batch": int(batch), "size": int(size), "dim": int(dim)}))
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
                conn.send(("ok", embed(message)))
            except Exception as error:  # noqa: BLE001 -- one failed request goes back to its caller
                conn.send(("error", f"{type(error).__name__}: {error}"))
    finally:
        ctx.release()


class MatcherWorker:
    """The server's handle on the matcher worker process; infer(crops_u8) returns N x dim embeddings."""

    def __init__(self, mp_context, core_id: str, model_path: str, lib_dir: str):
        self.core_id = core_id
        self.info = {}
        self._conn, child = mp_context.Pipe()
        self._proc = mp_context.Process(target=worker_main, args=(child, core_id, model_path, lib_dir),
                                        name=f"graspscout_matcher_core{core_id.replace(',', '-')}", daemon=True)
        self._proc.start()
        child.close()

    def wait_ready(self, timeout: float) -> dict:
        """Load and warm-up times plus batch, size and dim once ready; raises when it failed or took too long."""
        if not self._conn.poll(timeout):
            raise RuntimeError(f"matcher on core {self.core_id}: no answer within {timeout:.0f} s of starting")
        try:
            kind, payload = self._conn.recv()
        except (EOFError, OSError) as error:
            raise RuntimeError(f"matcher on core {self.core_id}: the worker exited while starting "
                               f"(exit code {self._proc.exitcode})") from error
        if kind != "ready":
            raise RuntimeError(f"matcher on core {self.core_id}: {payload}")
        self.info = payload
        return payload

    def infer(self, crops_u8):
        try:
            self._conn.send(crops_u8)
            kind, payload = self._conn.recv()
        except (EOFError, OSError, BrokenPipeError) as error:
            raise WorkerDied(f"the matcher worker on core {self.core_id} exited "
                             f"(exit code {self._proc.exitcode})") from error
        if kind != "ok":
            raise RuntimeError(f"matcher on core {self.core_id}: {payload}")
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
            self._proc.join(timeout)
