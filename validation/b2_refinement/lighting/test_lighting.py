"""Regression checks for the isolated lighting experiment."""

from hashlib import sha256

import numpy as np
import pytest

from lighting_cases import dataset, levels
from methods import Method, evaluate
from validation.b2_refinement.lighting.run import camera_model
from mct443s_navigation.core.lane import detect


def test_transform_intensity_and_clipping():
    source = np.array([18, 235, 255], np.uint8)
    assert levels(source, 1.25).tolist() == [22, 255, 255]
    assert levels(source, .5).tolist() == [9, 117, 127]
    assert levels(source, 0, 112).tolist() == [112, 112, 112]
    assert source.tolist() == [18, 235, 255]


def test_deterministic_disjoint_splits_and_preserved_truth():
    first, second = dataset(), dataset()
    archive = {case.name: (case.centers, case.yaw) for case in first if case.split == "archive"}
    digests = {"development": set(), "held_out": set()}
    for a, b in zip(first, second):
        assert (a.centers, a.yaw) == archive[a.source]
        assert (a.split, a.name) == (b.split, b.name)
        assert np.array_equal(a.image, b.image)
        if a.split in digests:
            digests[a.split].add(sha256(a.image.tobytes()).digest())
    assert not digests["development"] & digests["held_out"]


def test_fixed_matches_production_for_every_fixture():
    model = camera_model()
    for case in dataset():
        result, _ = evaluate(case.image, model, Method("fixed"))
        assert result == detect(case.image, model)


def test_conditional_selection_uses_dim_contrast_not_lane_validity():
    model = camera_model()
    cases = {case.name: case for case in dataset() if case.split == "archive"}
    method = Method("conditional")
    for name, mode in (("centered", "fixed"), ("empty", "fixed"), ("low_light", "otsu"),
                       ("inside_left", "fixed")):
        case = cases[name]
        a, first = evaluate(case.image, model, method)
        b, second = evaluate(case.image, model, method)
        assert (a, first["mode"], first["reason"]) == (b, second["mode"], second["reason"])
        assert first["mode"] == mode
    dim_uniform = np.full((480, 640, 3), 70, np.uint8)
    assert evaluate(dim_uniform, model, method)[1]["mode"] == "fixed"


@pytest.mark.parametrize("image", [None, np.empty((0, 3), np.uint8), np.zeros((4, 4, 4), np.uint8)])
def test_invalid_image(image):
    result, details = evaluate(image, camera_model(), Method("conditional"))
    assert not result.valid
    assert not details
