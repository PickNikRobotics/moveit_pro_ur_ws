# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause
import numpy as np
import pytest

from sam3_npu_server.matcher_worker import MEAN, STD, batches, crops_from_request, normalize


def test_crops_from_request_reshapes_the_bytes_in_order():
    crops = np.arange(2 * 4 * 4 * 3, dtype=np.uint8).reshape(2, 4, 4, 3)
    got = crops_from_request(2, 4, crops.tobytes(), max_crops=8, expected_size=4)
    assert got.shape == (2, 4, 4, 3) and np.array_equal(got, crops)


@pytest.mark.parametrize("count,size,nbytes", [(0, 4, 0), (9, 4, 9 * 48), (1, 5, 75), (2, 4, 48)])
def test_crops_from_request_rejects_bad_requests(count, size, nbytes):
    with pytest.raises(ValueError):
        crops_from_request(count, size, bytes(nbytes), max_crops=8, expected_size=4)


def test_normalize_matches_graspscout_prep_crop():
    rng = np.random.default_rng(0)
    crops = rng.integers(0, 256, (3, 224, 224, 3), dtype=np.uint8)
    # graspscout.core.prep_crop after its pad and resize: (asarray(float32) / 255 - MEAN) / STD, then CHW.
    expected = np.stack([((np.asarray(c, np.float32) / 255 - MEAN) / STD).transpose(2, 0, 1) for c in crops])
    got = normalize(crops)
    assert got.dtype == np.float32 and got.shape == (3, 3, 224, 224)
    assert np.array_equal(got, expected)


@pytest.mark.parametrize("bad", [np.zeros((224, 224, 3), np.uint8), np.zeros((1, 224, 224, 3), np.float32),
                                 np.zeros((1, 224, 224, 4), np.uint8)])
def test_normalize_rejects_wrong_layouts(bad):
    with pytest.raises(ValueError):
        normalize(bad)


def test_batches_pads_only_the_last_chunk():
    x = np.arange(19, dtype=np.float32).reshape(19, 1) + 1
    chunks = list(batches(x, 8))
    assert [real for _, real in chunks] == [8, 8, 3]
    assert all(len(chunk) == 8 for chunk, _ in chunks)
    assert np.array_equal(np.concatenate([c[:r] for c, r in chunks]), x)
    assert not chunks[-1][0][3:].any()


def test_batches_of_nothing_is_empty():
    assert list(batches(np.zeros((0, 3, 2, 2), np.float32), 8)) == []
