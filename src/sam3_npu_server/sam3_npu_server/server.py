# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause
"""ROS 2 SegmentText service that runs the merged SAM3 QNN context on the IQ10's NPU through QAI AppBuilder.

Runs as root in the sam3_npu sidecar container, the only route to FastRPC on that board; start it with
scripts/start_sam3_npu.sh, which sets the QNN and DSP library paths. The model and AppBuilder are host
files (SAM3_NPU_DIR), not part of this package. It commands nothing on the robot.

Each entry of `cores` gets a worker process with its own context (npu_worker.py), and the prompts of
every request, and of requests that arrive together, run on the free workers at once. An entry is one core
("0,1,2,3": four one-core workers) or a group joined with "+" ("0+1+2+3": one worker whose context was
compiled to run each pass across those cores, so passes run one after another, each faster). This process never
touches QNN itself, so the workers can be spawned safely. A prompt already run or still running on the
same image is shared, not run again (pool.SharedPromptResults).

With matcher_model_path set it also serves sam3_npu_msgs/EmbedCrops: GraspScout's matcher (its crop
identity model) in a worker process of its own (matcher_worker.py) on matcher_cores. The matcher is
optional: when it fails to start, SegmentText is served without it.
"""

import array
import concurrent.futures
import multiprocessing
import os
import sys
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from shelf_stocking_msgs.srv import SegmentText

from sam3_npu_server import core
from sam3_npu_msgs.srv import EmbedCrops

from sam3_npu_server import matcher_worker
from sam3_npu_server.matcher_worker import MatcherWorker
from sam3_npu_server.npu_worker import NpuWorker
from sam3_npu_server.pool import SharedPromptResults, WorkerPool, parse_cores
from sam3_npu_server.tokenizer import Sam3Tokenizer


class Sam3NpuServer(Node):
    def __init__(self):
        super().__init__("sam3_npu_server")
        self.declare_parameter("model_path", "")
        # Text such as "0", "0,1,2,3" or "0+1+2+3"; a bare digit would otherwise arrive as an integer.
        self.declare_parameter("cores", "0", ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("service_name", "/sam3_npu/segment_text")
        self.declare_parameter("max_prompts", 16)
        # Prompts whose outputs are kept for the last image (0 = always run every prompt).
        self.declare_parameter("cached_prompts", 4)
        self.declare_parameter("worker_start_timeout", 120.0)
        self.declare_parameter("pass_timeout", 30.0)
        # GraspScout's matcher context; empty = no EmbedCrops service. One entry of `cores` syntax.
        self.declare_parameter("matcher_model_path", "")
        self.declare_parameter("matcher_cores", "0", ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("matcher_service_name", "/sam3_npu/embed_crops")
        self.declare_parameter("max_crops", 128)
        model_path = self.get_parameter("model_path").value
        cores = parse_cores(self.get_parameter("cores").value)
        self.max_prompts = int(self.get_parameter("max_prompts").value)
        self.pass_timeout = float(self.get_parameter("pass_timeout").value)
        self.workers = []
        self.pool = None
        self.matcher = None
        self.matcher_pool = None
        matcher_path = self.get_parameter("matcher_model_path").value
        matcher_cores = parse_cores(self.get_parameter("matcher_cores").value) if matcher_path else []
        if len(matcher_cores) > 1:
            raise ValueError(f"matcher_cores is one worker's cores (e.g. '0' or '0+1'), got {matcher_cores}")
        self.all_workers_dead = False
        if not model_path or not os.path.isfile(model_path):
            raise RuntimeError(f"model_path '{model_path}' is not a file")
        lib_dir = os.environ.get("QNN_HOST_LIB_DIR", "")
        if not os.path.isfile(os.path.join(lib_dir, "libQnnHtp.so")):
            raise RuntimeError(f"QNN_HOST_LIB_DIR '{lib_dir}' has no libQnnHtp.so; start through start_sam3_npu.sh")

        # Spawn, not fork: each worker starts from a clean interpreter and sets QNN up itself.
        mp_context = multiprocessing.get_context("spawn")
        started = time.perf_counter()
        starting = [NpuWorker(mp_context, c, model_path, lib_dir) for c in cores]
        matcher = MatcherWorker(mp_context, matcher_cores[0], matcher_path, lib_dir) if matcher_cores else None
        timeout = float(self.get_parameter("worker_start_timeout").value)
        if matcher is not None:
            try:
                info = matcher.wait_ready(timeout)
                self.get_logger().info(f"GraspScout matcher on NPU core(s) {matcher.core_id}: loaded in "
                                       f"{info['load_s']:.1f} s, warm-up {info['warm_up_s']:.2f} s, batch "
                                       f"{info['batch']}, {info['size']} px in, {info['dim']}-d out")
                self.matcher = matcher
            except RuntimeError as error:
                self.get_logger().error(f"GraspScout matcher failed to start, serving SAM3 without it: {error}")
                matcher.close()
        for worker in starting:
            try:
                info = worker.wait_ready(timeout)
            except RuntimeError as error:
                self.get_logger().error(f"SAM3 worker failed to start, serving without it: {error}")
                worker.close()
                continue
            label = "cores" if "," in worker.core_id else "core"
            self.get_logger().info(f"SAM3 context on NPU {label} {worker.core_id}: loaded in {info['load_s']:.1f} s, "
                                   f"warm-up pass {info['warm_up_s']:.2f} s")
            self.workers.append(worker)
        if not self.workers:
            raise RuntimeError(f"no SAM3 worker started on cores {cores}; check the QNN log above and the NPU")
        self.get_logger().info(f"{len(self.workers)} of {len(cores)} NPU workers ({','.join(cores)}) ready in "
                               f"{time.perf_counter() - started:.1f} s from {model_path}")
        self.pool = WorkerPool(self.workers, on_all_dead=self._on_all_workers_dead)
        self.results = SharedPromptResults(int(self.get_parameter("cached_prompts").value))
        self.tokenize = Sam3Tokenizer(context_length=core.TOKEN_COUNT)
        service = self.get_parameter("service_name").value
        # Reentrant, with a multi-threaded executor: requests that arrive together (Plan Shelf Pick and
        # GraspScout on one wrist frame) are served at the same time and share their prompts.
        self.service = self.create_service(SegmentText, service, self._on_segment_text,
                                           callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f"Serving {service}")
        if self.matcher is not None:
            self.max_crops = int(self.get_parameter("max_crops").value)
            self.matcher_pool = WorkerPool([self.matcher], on_all_dead=self._on_matcher_dead)
            name = self.get_parameter("matcher_service_name").value
            self.matcher_service = self.create_service(EmbedCrops, name, self._on_embed_crops,
                                                       callback_group=ReentrantCallbackGroup())
            self.get_logger().info(f"Serving {name} from {matcher_path}")

    def _on_all_workers_dead(self, error):
        self.all_workers_dead = True
        self.get_logger().fatal(f"Every SAM3 worker has exited ({error}); stopping so the container restarts")
        rclpy.try_shutdown()

    def _on_matcher_dead(self, error):
        # SAM3 goes on; EmbedCrops requests now fail with "no NPU worker is left".
        self.get_logger().error(f"The GraspScout matcher worker has exited ({error}); EmbedCrops will fail")

    def close(self):
        for pool in (self.pool, self.matcher_pool):
            if pool is not None:
                pool.shutdown()
        for worker in self.workers + ([self.matcher] if self.matcher is not None else []):
            worker.close()

    def _on_embed_crops(self, request, response):
        response.success = False
        try:
            crops = matcher_worker.crops_from_request(request.count, request.size, request.pixels, self.max_crops,
                                                      self.matcher.info["size"])
            started = time.perf_counter()
            future = concurrent.futures.Future()
            self.matcher_pool.submit(future, crops)
            try:
                emb = future.result(timeout=self.pass_timeout)
            except concurrent.futures.TimeoutError as error:
                raise TimeoutError(f"no matcher result within {self.pass_timeout:.0f} s") from error
            response.inference_ms = float((time.perf_counter() - started) * 1000.0)
            response.dim = int(emb.shape[1])
            response.embeddings = array.array("f", np.ascontiguousarray(emb, np.float32).tobytes())
            response.success = True
            response.message = f"{len(crops)} crops embedded"
            self.get_logger().debug(f"{response.message} in {response.inference_ms:.0f} ms")
        except Exception as error:  # noqa: BLE001 -- every failure goes back to the caller
            response.embeddings = array.array("f")
            response.message = f"{type(error).__name__}: {error}"
            self.get_logger().error(f"embed_crops failed: {response.message}")
        return response

    def _on_segment_text(self, request, response):
        response.success = False
        try:
            if not request.prompts or len(request.prompts) > self.max_prompts:
                raise ValueError(f"send 1 to {self.max_prompts} prompts, got {len(request.prompts)}")
            if any(not p.strip() for p in request.prompts):
                raise ValueError("prompts must not be empty")
            if not 0.0 <= request.confidence_threshold <= 1.0:
                raise ValueError("confidence_threshold must be within 0 and 1")
            img = request.image
            rgb = core.image_to_rgb(img.encoding, img.height, img.width, img.step, img.data)
            digest = core.image_digest(rgb)
            image_nchw = None
            futures, shared = [], 0
            for prompt in request.prompts:
                future, owner = self.results.claim(digest, prompt)
                if owner:
                    if image_nchw is None:
                        image_nchw = core.preprocess(rgb)
                    tokens = np.asarray(self.tokenize(prompt), dtype=np.float32).reshape(1, core.TOKEN_COUNT)
                    self.pool.submit(future, image_nchw, tokens)
                else:
                    shared += 1
                futures.append((prompt, future, owner))
            started = time.perf_counter()
            outputs = []
            for prompt, future, owner in futures:
                try:
                    outputs.append(future.result(timeout=self.pass_timeout))
                except concurrent.futures.TimeoutError as error:
                    raise TimeoutError(f"no SAM3 result for '{prompt}' within {self.pass_timeout:.0f} s") from error
                except Exception:
                    if owner:
                        self.results.forget(digest, prompt, future)
                    raise
            waited = time.perf_counter() - started
            for index, out in enumerate(outputs):
                for _, score, mask in core.select_detections(out["pred_logits"], out["presence_logit_dec"],
                                                             out["pred_masks"], request.confidence_threshold,
                                                             img.height, img.width):
                    m = Image()
                    m.header = img.header
                    m.height, m.width, m.encoding, m.step = img.height, img.width, "mono8", img.width
                    m.data = mask.tobytes()
                    response.masks.append(m)
                    response.scores.append(score)
                    response.prompt_index.append(index)
            # Time spent waiting for SAM3 outputs, on this request's passes or on shared ones still running.
            response.inference_ms = float(waited * 1000.0)
            response.success = True
            response.message = f"{len(response.masks)} masks from {len(request.prompts)} prompts"
            if shared:
                response.message += f" ({shared} shared with another request on the same image)"
            self.get_logger().info(f"{response.message}, SAM3 wait {response.inference_ms:.0f} ms: "
                                   f"{list(request.prompts)}")
        except Exception as error:  # noqa: BLE001 -- every failure goes back to the caller
            response.masks, response.scores, response.prompt_index = [], [], []
            response.message = f"{type(error).__name__}: {error}"
            self.get_logger().error(f"segment_text failed: {response.message}")
        return response


def main():
    rclpy.init()
    node = None
    try:
        node = Sam3NpuServer()
        executor = MultiThreadedExecutor(num_threads=max(4, len(node.workers) + 3))
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        # docker stop sends SIGTERM, which rclpy turns into an external shutdown.
        pass
    finally:
        # Release the contexts explicitly: a process that exits holding DSP buffers has leaked them on
        # Qualcomm boards before (see design_docs/iq10_sam3_npu_sidecar.md).
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
    if node is not None and node.all_workers_dead:
        sys.exit(1)


if __name__ == "__main__":
    main()
