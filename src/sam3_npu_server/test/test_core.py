# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause
import math

import numpy as np
import pytest

from sam3_npu_server import core


def test_logical_name_drops_the_stage_prefix():
    assert core.logical_name("s1_image") == "image"
    assert core.logical_name("s3_presence_logit_dec") == "presence_logit_dec"
    assert core.logical_name("pred_masks") == "pred_masks"


def test_image_to_rgb_swaps_bgr_and_drops_alpha_and_row_padding():
    # 1x2 bgra8 image with 4 bytes of row padding.
    data = bytes([1, 2, 3, 9, 4, 5, 6, 9, 0, 0, 0, 0])
    rgb = core.image_to_rgb("bgra8", 1, 2, 12, data)
    assert rgb.shape == (1, 2, 3)
    assert rgb.tolist() == [[[3, 2, 1], [6, 5, 4]]]


def test_image_to_rgb_rejects_unsupported_or_short_images():
    with pytest.raises(ValueError):
        core.image_to_rgb("mono8", 1, 1, 1, b"\x00")
    with pytest.raises(ValueError):
        core.image_to_rgb("rgb8", 2, 2, 6, b"\x00" * 6)


def test_preprocess_is_square_nchw_in_minus_one_to_one():
    rgb = np.zeros((480, 640, 3), np.uint8)
    rgb[..., 0] = 255
    x = core.preprocess(rgb)
    assert x.shape == (1, 3, core.INPUT_SIZE, core.INPUT_SIZE)
    assert x.dtype == np.float32
    assert np.allclose(x[0, 0], 1.0) and np.allclose(x[0, 1:], -1.0)


def test_select_detections_scores_with_presence_and_keeps_decoder_order():
    logits = np.array([3.0, -5.0, 2.0])
    presence = np.array([[4.0]])
    masks = np.full((3, 4, 4), -1.0, np.float32)
    masks[0, :2, :2] = 1.0
    masks[2, 2:, 2:] = 0.0  # a logit of exactly zero is inside, as in Pro
    kept = core.select_detections(logits, presence, masks, threshold=0.5, height=8, width=8)
    assert [i for i, _, _ in kept] == [0, 2]
    expected = 1 / (1 + math.exp(-3.0)) * 1 / (1 + math.exp(-4.0))
    assert kept[0][1] == pytest.approx(expected)
    mask0 = kept[0][2]
    assert mask0.shape == (8, 8) and mask0.dtype == np.uint8
    assert mask0[:4, :4].min() == 255 and mask0[4:, :].max() == 0
    assert kept[1][2][4:, 4:].min() == 255


def test_select_detections_low_presence_drops_everything():
    kept = core.select_detections(np.array([10.0]), np.array([-10.0]), np.ones((1, 2, 2)), 0.5, 2, 2)
    assert kept == []


def test_select_detections_rejects_mismatched_counts_and_nan_threshold():
    with pytest.raises(ValueError):
        core.select_detections(np.zeros(2), np.zeros(1), np.zeros((3, 2, 2)), 0.5, 2, 2)
    with pytest.raises(ValueError):
        core.select_detections(np.zeros(1), np.zeros(1), np.zeros((1, 2, 2)), float("nan"), 2, 2)


def test_image_digest_matches_the_same_pixels_from_rgb8_and_bgr8():
    rgb = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    bgr = rgb[..., ::-1].tobytes()
    from_bgr = core.image_to_rgb("bgr8", 2, 3, 9, bgr)
    assert core.image_digest(from_bgr) == core.image_digest(rgb)
    other = rgb.copy()
    other[1, 2, 0] += 1
    assert core.image_digest(other) != core.image_digest(rgb)
    # Same bytes, other shape: not the same picture.
    assert core.image_digest(rgb.reshape(3, 2, 3)) != core.image_digest(rgb)


def test_compact_outputs_gives_the_same_detections():
    rng = np.random.default_rng(0)
    outputs = {"pred_logits": rng.normal(size=(1, 6)).astype(np.float32),
               "presence_logit_dec": np.array([[1.5]], np.float32),
               "pred_masks": rng.normal(size=(1, 6, 5, 5)).astype(np.float32)}
    outputs["pred_masks"][0, 0, 0, 0] = 0.0  # zero is inside
    compact = core.compact_outputs(outputs)
    assert compact["pred_masks"].dtype == np.int8
    for threshold in (0.0, 0.3, 0.6):
        want = core.select_detections(outputs["pred_logits"], outputs["presence_logit_dec"],
                                      outputs["pred_masks"], threshold, 10, 10)
        got = core.select_detections(compact["pred_logits"], compact["presence_logit_dec"],
                                     compact["pred_masks"], threshold, 10, 10)
        assert [(i, s) for i, s, _ in got] == [(i, s) for i, s, _ in want]
        assert all(np.array_equal(a[2], b[2]) for a, b in zip(got, want))

