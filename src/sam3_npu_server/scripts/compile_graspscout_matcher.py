#!/usr/bin/env python3
# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause
"""Compile GraspScout's matcher.onnx into the QNN context binary the sam3_npu sidecar's matcher worker loads.

Runs on a developer machine with the qai-hub client and an AI Hub token (qai-hub configure), not on the
IQ10. AI Hub has no IQ10 device, so this targets the Galaxy S26 (SM8850, HTP v81), whose one-core contexts
load on the IQ10 as the SAM3 one does. AI Hub no longer compiles ONNX straight to a context binary, so it
compiles to precompiled_qnn_onnx and takes the context binary out of that zip. Then it checks the binary on
the S26 against ONNX Runtime on the CPU with real gallery crops.

  compile_graspscout_matcher.py <matcher.onnx> <gallery dir> <out.bin> [--batch 8] [--qairt 2.51]

Copy <out.bin> to the IQ10's SAM3_NPU_DIR as graspscout_matcher_b8.bin (see design_docs/iq10_sam3_npu_sidecar.md).
The ONNX goes to your AI Hub account; it is GraspScout's, so check with its owner before sharing the jobs.
"""
import argparse
import glob
import tempfile
import zipfile
from pathlib import Path

import numpy as np
import onnxruntime as ort
import qai_hub as hub
from PIL import Image

MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


def prep_crop(im):
    """graspscout.core.prep_crop."""
    w, h = im.size
    s = max(w, h)
    c = Image.new("RGB", (s, s), (0, 0, 0))
    c.paste(im, ((s - w) // 2, (s - h) // 2))
    return ((np.asarray(c.resize((224, 224), Image.BICUBIC), np.float32) / 255 - MEAN) / STD).transpose(2, 0, 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("onnx")
    ap.add_argument("gallery", help="GraspScout enroll/ folder (<label>/<image>.png), for the numerics check")
    ap.add_argument("out")
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--qairt", default="2.51", help="no newer than the QNN runtime AppBuilder brings")
    ap.add_argument("--device", default="Samsung Galaxy S26")
    a = ap.parse_args()

    device = hub.Device(a.device)
    job = hub.submit_compile_job(model=a.onnx, device=device, name=f"graspscout_matcher_b{a.batch}",
                                 input_specs={"pixel_values": ((a.batch, 3, 224, 224), "float32")},
                                 options=f"--target_runtime precompiled_qnn_onnx --qairt_version {a.qairt}")
    target = job.get_target_model()
    if target is None:
        raise SystemExit(f"compile failed: {job.get_status().message} ({job.url})")
    with tempfile.TemporaryDirectory() as tmp:
        with zipfile.ZipFile(target.download(f"{tmp}/model.onnx.zip")) as z:
            bins = [n for n in z.namelist() if n.endswith(".bin")]
            if len(bins) != 1:
                raise SystemExit(f"expected one context binary in the zip, found {bins}")
            Path(a.out).write_bytes(z.read(bins[0]))
    print(f"context binary: {a.out}")

    files = sorted(glob.glob(f"{a.gallery}/*/*.png"))[:: 6][: a.batch]
    x = np.stack([prep_crop(Image.open(f).convert("RGB")) for f in files]).astype(np.float32)
    cpu = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"]).run(None, {"pixel_values": x})[0]
    inf = hub.submit_inference_job(model=target, device=device, inputs={"pixel_values": [x]}, profile=True)
    dev = np.asarray(list(inf.download_output_data().values())[0][0])
    cos = (dev * cpu).sum(1) / np.linalg.norm(dev, axis=1) / np.linalg.norm(cpu, axis=1)
    same = bool((np.argmax(dev @ cpu.T, 1) == np.arange(len(x))).all())
    print(f"{a.device}: {len(x)} gallery crops, cosine to CPU min {cos.min():.5f}, nearest match unchanged: {same}")
    print(f"profile: {inf.url}")


if __name__ == "__main__":
    main()
