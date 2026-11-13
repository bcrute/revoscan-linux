"""scanner3d.dense_fit: one frame fitted onto another, on scenes whose answer is known."""

from __future__ import annotations

import functools
import json
from dataclasses import replace

import numpy as np
import pytest

from scanner3d import dense_fit
from scanner3d.dense_fit import (
    DenseFrame,
    DenseTarget,
    Motion,
    View,
    dense_frame,
    depth_image,
    fit_pair,
)
from scanner3d.geometry import Rigid
from scanner3d.preparation import DepthBand
from scanner3d.simulate import FACTORY_INTRINSICS
from scanner3d.simulate_mesh import TriangleMesh, look_at, render_mesh
from scanner3d.v4l2_capture import FRAME_HEIGHT, FRAME_WIDTH

SCALE = 0.004999999888241291
BAND = DepthBand(near=60.0, far=250.0)
#: A fin 0.8 mm thick across the plate, a rib every 4 mm, and nothing at all.
FIN = ((-10.0, 0.8, 9.0),)
RIBS = tuple((float(x), 1.0, 8.0) for x in np.arange(-100.0, 100.0, 4.0))
BARE: tuple[tuple[float, float, float], ...] = ()
#: One rib 3 mm thick and 14 tall: from either side it shows one face and hides the other.
WALL = ((0.0, 3.0, 14.0),)


def _box(x: tuple[float, float], y: tuple[float, float], z: tuple[float, float]) -> list:
    corners = np.array([[x[i], y[j], z[k]] for k in (0, 1) for j in (0, 1) for i in (0, 1)])
    quads = ((4, 5, 7, 6), (0, 2, 3, 1), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5))
    return [corners[[quad[i] for i in order]] for quad in quads for order in ((0, 1, 2), (0, 2, 3))]


@functools.cache
def _scene(ribs: tuple[tuple[float, float, float], ...]) -> TriangleMesh:
    """A plate with a rail and a lip that do not change along 300 mm, and ribs across it.

    Each rib is (where along the plate, how thick, how tall). The plate's
    ends are outside every view taken here, so only a rib says where along
    the plate a frame is.
    """
    triangles = (
        _box((-150, 150), (-30, 30), (0, 3))
        + _box((-150, 150), (26, 30), (3, 16))
        + _box((-150, 150), (-30, -27), (3, 6))
    )
    for x, thick, tall in ribs:
        triangles += _box((x, x + thick), (-27, 26), (3, tall))
    vertices = np.array(triangles).reshape(-1, 3)
    return TriangleMesh(
        vertices=vertices, faces=np.arange(len(vertices), dtype=np.int64).reshape(-1, 3)
    )


@functools.cache
def _ball(block: bool) -> TriangleMesh:
    """A ball 56 mm across with nothing round it, or with a block 24 mm wide beside it."""
    triangles = []
    down, round_ = np.linspace(0.0, np.pi, 49), np.linspace(0.0, 2.0 * np.pi, 97)

    def at(a: float, b: float) -> np.ndarray:
        return 28.0 * np.array([np.sin(a) * np.cos(b), np.sin(a) * np.sin(b), np.cos(a)])

    for i in range(48):
        for j in range(96):
            corners = [
                at(down[i + di], round_[j + dj]) for di, dj in ((0, 0), (1, 0), (1, 1), (0, 1))
            ]
            triangles += [np.array(corners[:3]), np.array([corners[0], corners[2], corners[3]])]
    if block:
        triangles += _box((32.0, 56.0), (-14.0, 14.0), (-28.0, -4.0))
    vertices = np.array(triangles).reshape(-1, 3)
    return TriangleMesh(
        vertices=vertices, faces=np.arange(len(vertices), dtype=np.int64).reshape(-1, 3)
    )


def _round(azimuth: float) -> Rigid:
    """A camera looking at the ball's centre from this far round it."""
    return look_at((0.0, 0.0, 0.0), azimuth_degrees=azimuth, elevation_degrees=30.0, depth=170.0)


@functools.cache
def _ball_frame(block: bool, azimuth: float, seed: int) -> DenseFrame:
    raw = render_mesh(_ball(block), _round(azimuth), jitter=0.05, seed=seed).raw
    return dense_frame(depth_image(raw, SCALE), FACTORY_INTRINSICS, BAND)


def _turned() -> Motion:
    """The camera 3 degrees round the ball, carried into the camera it started as."""
    return Motion.of(_round(0.0)).compose(Motion.of(_round(3.0)).inverse())


def _pose(x: float) -> Rigid:
    return look_at((x, 0.0, 5.0), azimuth_degrees=0.0, elevation_degrees=30.0, depth=170.0)


@functools.cache
def _frame(ribs: tuple[tuple[float, float, float], ...], x: float, seed: int) -> DenseFrame:
    raw = render_mesh(_scene(ribs), _pose(x), jitter=0.05, seed=seed).raw
    return dense_frame(depth_image(raw, SCALE), FACTORY_INTRINSICS, BAND)


def _truth(step: float) -> Motion:
    """The camera at ``step`` along the plate, carried into the camera at zero."""
    return Motion.of(_pose(0.0)).compose(Motion.of(_pose(step)).inverse())


def _error(fit: dense_fit.DenseFit, frame: DenseFrame, step: float) -> float:
    centre = frame.points[frame.even()].mean(axis=0)
    return float(np.linalg.norm(fit.motion.apply(centre) - _truth(step).apply(centre)))


def _error_against(fit: dense_fit.DenseFit, frame: DenseFrame, truth: Motion) -> float:
    centre = frame.points[frame.even()].mean(axis=0)
    return float(np.linalg.norm(fit.motion.apply(centre) - truth.apply(centre)))


def _flat(depth: float = 170.0) -> np.ndarray:
    return np.full((FRAME_HEIGHT, FRAME_WIDTH), depth)


# --- the frame -----------------------------------------------------------------


def test_a_raw_frame_becomes_millimetres_and_no_return_is_not_a_depth():
    codes = np.full(FRAME_WIDTH * FRAME_HEIGHT, 34000, dtype="<u2")
    codes[5] = 0
    image = depth_image(codes.tobytes(), SCALE)
    assert image.shape == (FRAME_HEIGHT, FRAME_WIDTH)
    assert image[0, 0] == pytest.approx(34000 * SCALE)
    assert np.isnan(image[0, 5])
    with pytest.raises(ValueError, match="16-bit samples"):
        depth_image(codes.tobytes()[:-2], SCALE)


def test_a_plate_square_to_the_camera_has_normals_facing_it():
    frame = dense_frame(_flat(), FACTORY_INTRINSICS, BAND)
    assert len(frame) == (FRAME_HEIGHT - 2) * (FRAME_WIDTH - 2)
    np.testing.assert_allclose(frame.normals, np.tile([0.0, 0.0, -1.0], (len(frame), 1)), atol=1e-9)
    assert len(frame.edges) == 0
    lens = FACTORY_INTRINSICS.values
    assert frame.view == View(
        lens["fx"], lens["fy"], lens["cx"], lens["cy"], FRAME_WIDTH, FRAME_HEIGHT
    )
    with pytest.raises(ValueError, match="odd number"):
        dense_frame(_flat(), FACTORY_INTRINSICS, BAND, window=4)


def test_a_rendered_plate_has_the_normal_it_was_rendered_with():
    frame = _frame(BARE, 0.0, 1)
    plate = frame.normals
    up = np.array(_pose(0.0).rotation) @ np.array([0.0, 0.0, 1.0])
    facing_up = plate @ up > 0.98
    # From 30 degrees up the walls of the rail, the lip and the plate are a third of the view.
    assert 0.55 < facing_up.mean() < 0.75
    mean = plate[facing_up].mean(axis=0)
    assert np.degrees(np.arccos(mean @ up / np.linalg.norm(mean))) < 0.3
    each = np.degrees(np.arccos(np.clip(plate[facing_up] @ up, -1.0, 1.0)))
    assert np.median(each) < 2.5  # one pixel's normal, from depths 0.05 mm noisy
    assert (frame.normals[:, 2] <= 0.0).all()


def test_pixels_beside_a_step_carry_no_normal_and_its_near_side_is_the_edge():
    depth = _flat()
    depth[100:140, 200:260] = 160.0
    frame = dense_frame(depth, FACTORY_INTRINSICS, BAND)
    kept = np.zeros(depth.shape, dtype=bool)
    kept[frame.rows, frame.cols] = True
    # Two pixels either side of the step, down a column and along a row.
    assert list(kept[96:104, 230]) == [True, True, False, False, False, False, True, True]
    assert list(kept[120, 196:204]) == [True, True, False, False, False, False, True, True]
    assert kept[102:138, 202:258].all() and kept[90, 150]
    ring = kept[98:142, 198:262][~np.pad(np.ones((36, 56), dtype=bool), 4)]
    assert ring.sum() == 4  # the corners, a diagonal away from the step
    # The edge is the raised block's own border pixels, at the block's depth.
    assert len(frame.edges) == 2 * 60 + 2 * 38
    np.testing.assert_allclose(frame.edges[:, 2], 160.0)
    # Each says which way the surface drops away from it: outwards from the block.
    assert frame.drops is not None and frame.drops.shape == frame.edges.shape
    np.testing.assert_allclose(np.linalg.norm(frame.drops, axis=1), 1.0)
    np.testing.assert_allclose(frame.drops[:, 2], 0.0)
    middle = np.array([frame.edges[:, 0].mean(), frame.edges[:, 1].mean(), 160.0])
    assert (np.einsum("ij,ij->i", frame.drops, frame.edges - middle) > 0).all()
    top = frame.edges[:, 1] == frame.edges[:, 1].min()
    np.testing.assert_allclose(frame.drops[top][5], [0.0, -1.0, 0.0])
    sample = frame.edge_sample(50)
    assert sample.shape[1] == 6
    np.testing.assert_array_equal(sample[:, :3], frame.edges[::4])
    np.testing.assert_array_equal(sample[:, 3:], frame.drops[::4])


def test_a_dropout_is_not_an_edge_and_the_background_is():
    depth = _flat()
    depth[50:53, 50:53] = np.nan  # nine pixels: a dropout
    assert len(dense_frame(depth, FACTORY_INTRINSICS, BAND).edges) == 0
    depth[200:210, 300:310] = np.nan  # a hundred: the background seen through a hole
    frame = dense_frame(depth, FACTORY_INTRINSICS, BAND)
    assert len(frame.edges) == 4 * 10
    # No return along the image's border is where the image ends, not an edge.
    depth = _flat()
    depth[:, :30] = np.nan
    edges = dense_frame(depth, FACTORY_INTRINSICS, BAND).edges
    assert len(edges) == FRAME_HEIGHT - 2


def test_the_far_side_of_a_gap_is_not_an_edge_and_its_near_side_is():
    # A block 40 mm nearer than the wall behind it and, to its right, the band
    # of no return a scanner leaves at such a step.
    depth = _flat()
    depth[150:250, 200:300] -= 40.0
    depth[150:250, 300:310] = np.nan
    edge, drop = dense_fit._edges(depth, np.isfinite(depth), dense_fit.STEP_MM)
    assert edge[200, 299] and drop[200, 299, 0] > 0.9  # the block's edge, dropping rightwards
    assert not edge[200, 310]  # the wall across the gap: where a shadow falls
    assert edge[200, 200] and not edge[200, 199]  # no gap on the left: as it always was
    # The same band with nothing nearer across it is the background seen through a hole.
    depth = _flat()
    depth[150:250, 300:310] = np.nan
    edge, _ = dense_fit._edges(depth, np.isfinite(depth), dense_fit.STEP_MM)
    assert edge[200, 299] and edge[200, 310]
    # A nearer thing further across than a gap is wide is another thing in the picture.
    wide = dense_fit.GAP_REACH_PIXELS + 5
    depth = _flat()
    depth[150:250, 100:200] -= 40.0
    depth[150:250, 200 : 200 + wide] = np.nan
    edge, _ = dense_fit._edges(depth, np.isfinite(depth), dense_fit.STEP_MM)
    assert edge[200, 200 + wide] and edge[200, 199]
    # Nothing is met round the other side of the image.
    depth = _flat()
    depth[150:250, :40] -= 40.0
    depth[150:250, 600:] = np.nan
    edge, _ = dense_fit._edges(depth, np.isfinite(depth), dense_fit.STEP_MM)
    assert edge[200, 599]


def test_samples_are_spread_over_the_image_and_over_the_directions_faced():
    frame = _frame(FIN, 0.0, 1)
    even, balanced = frame.even(2200), frame.balanced(2200)
    assert 1500 < len(even) <= 2400 and 1500 < len(balanced) <= 2200
    assert len(np.unique(balanced)) == len(balanced)
    # Four corners of the image each hold their share of an even sample.
    for rows in (frame.rows[even] < 200, frame.rows[even] >= 200):
        for cols in (frame.cols[even] < 320, frame.cols[even] >= 320):
            assert (rows & cols).sum() > 150
    up = np.array(_pose(0.0).rotation) @ np.array([0.0, 0.0, 1.0])
    walls_even = (frame.normals[even] @ up < 0.7).mean()
    walls_balanced = (frame.normals[balanced] @ up < 0.7).mean()
    assert walls_balanced > 1.5 * walls_even
    assert len(frame.edge_sample(500)) <= 500 < len(frame.edges)
    few = DenseFrame(
        frame.points[:10],
        frame.normals[:10],
        frame.rows[:10],
        frame.cols[:10],
        frame.edges,
        frame.view,
    )
    assert list(few.even(2200)) == list(few.balanced(2200)) == list(range(10))


# --- motions and views ------------------------------------------------------------


def test_motions_compose_and_invert_as_rigids_do():
    a, b = _pose(0.0), _pose(4.0)
    points = np.array([[1.0, 2.0, 170.0], [-30.0, 5.0, 150.0]])
    joined = Motion.of(a).compose(Motion.of(b).inverse())
    rigid = a.compose(b.inverse())
    for point, moved in zip(points, joined.apply(points), strict=True):
        np.testing.assert_allclose(moved, rigid.apply(tuple(point)), atol=1e-9)
    back = joined.inverse().compose(joined)
    np.testing.assert_allclose(back.rotation, np.eye(3), atol=1e-12)
    np.testing.assert_allclose(back.translation, 0.0, atol=1e-9)
    np.testing.assert_allclose(joined.rigid().translation, joined.translation, atol=1e-12)
    assert Motion.identity().angle_degrees() == 0.0
    quarter = Motion(dense_fit._turn(np.array([0.0, 0.0, np.pi / 2])), np.zeros(3))
    assert quarter.angle_degrees() == pytest.approx(90.0)
    np.testing.assert_allclose(
        quarter.apply(np.array([[1.0, 0.0, 0.0]])), [[0.0, 1.0, 0.0]], atol=1e-12
    )


def test_a_seed_a_hair_off_square_is_made_a_rotation_again():
    off = Motion(Motion.of(_pose(3.0)).rotation * 1.001 + 1e-4, np.array([1.0, 2.0, 3.0]))
    assert abs(np.linalg.det(off.rotation) - 1.0) > 1e-3
    squared = off.squared()
    np.testing.assert_allclose(squared.rotation @ squared.rotation.T, np.eye(3), atol=1e-12)
    assert np.linalg.det(squared.rotation) == pytest.approx(1.0)
    np.testing.assert_allclose(squared.translation, off.translation)
    # And a fit seeded with it is the fit seeded with the motion it was meant to be.
    frame, target = _frame(FIN, 2.8, 2), DenseTarget.of(_frame(FIN, 0.0, 1))
    wobbly = Motion(_truth(2.8).rotation * (1.0 + 1e-6), _truth(2.8).translation)
    fit = fit_pair(frame, target, wobbly, search=False)
    assert fit is not None and _error(fit, frame, 2.8) < 0.05
    np.testing.assert_allclose(fit.motion.rotation @ fit.motion.rotation.T, np.eye(3), atol=1e-9)


def test_a_view_sees_what_projects_inside_its_image():
    view = _frame(BARE, 0.0, 1).view
    seen = view.sees(
        np.array(
            [
                [10.0, 0.0, 170.0],  # in front, near the axis
                [10.0, 0.0, -170.0],  # behind
                [-30.0, 0.0, 170.0],  # left of the image (the axis is 42 pixels from its edge)
                [10.0, 80.0, 170.0],  # below it
                [10.0, 0.0, 0.0],  # at the camera
            ]
        )
    )
    assert list(seen) == [True, False, False, False, False]


# --- the fit ------------------------------------------------------------------------


def test_a_step_along_an_unchanging_shape_is_found_from_its_fin():
    frame, target = _frame(FIN, 2.8, 2), DenseTarget.of(_frame(FIN, 0.0, 1))
    for seed in (None, _truth(2.8)):
        fit = fit_pair(frame, target, seed)
        assert fit is not None
        assert _error(fit, frame, 2.8) < 0.05
        assert fit.restart_mm == 0.0
        assert fit.matched > 0.9 and fit.rms < 0.1
        assert fit.facing < 0.01  # nothing but the fin's edges holds it along the plate
        assert fit.edges_heard > 0.9 and fit.held_back == 0
    assert fit is not None
    assert json.loads(json.dumps(fit.as_dict()))["edges"] == fit.edges > 500


def test_a_step_longer_than_the_solve_reaches_is_found_by_the_search():
    frame, target = _frame(FIN, 4.0, 2), DenseTarget.of(_frame(FIN, 0.0, 1))
    stuck = fit_pair(frame, target, search=False)
    assert stuck is not None and _error(stuck, frame, 4.0) > 3.5
    found = fit_pair(frame, target)
    assert found is not None
    assert _error(found, frame, 4.0) < 0.08
    assert found.restart_mm == pytest.approx(4.0, abs=0.75)
    assert found.restart_sigmas > 2 * dense_fit.SEARCH_SIGMAS
    assert found.cost < found.seeded_cost
    kept = fit_pair(frame, target, _truth(4.0))
    assert kept is not None and kept.restart_mm == 0.0 and _error(kept, frame, 4.0) < 0.08


def test_where_nothing_marks_the_place_the_seed_is_kept():
    """Two frames from one place share the staircase along an edge: that is not evidence."""
    frame, target = _frame(BARE, 2.8, 2), DenseTarget.of(_frame(BARE, 0.0, 1))
    for seed, error in ((_truth(2.8), 0.0), (None, 2.8)):
        fit = fit_pair(frame, target, seed)
        assert fit is not None
        assert fit.restart_mm == 0.0
        assert _error(fit, frame, 2.8) == pytest.approx(error, abs=0.1)


def test_a_place_is_marked_where_a_shift_would_cost_and_not_where_edges_only_run_along():
    marked_by, sigmas = dense_fit.marked_by, dense_fit.SEARCH_SIGMAS
    # The fin's place: 2.8 mm along, and the same place seen again.
    for step in (0.0, 2.8):
        frame, target = _frame(FIN, step, 2), DenseTarget.of(_frame(FIN, 0.0, 1))
        fit = fit_pair(frame, target, _truth(step))
        assert fit is not None and fit.held_back == 0
        assert marked_by(frame, target, fit) > 2 * sigmas
    # Nothing on the plate: the rail's and the lip's edges are satisfied anywhere along it.
    frame, target = _frame(BARE, 2.8, 2), DenseTarget.of(_frame(BARE, 0.0, 1))
    fit = fit_pair(frame, target, _truth(2.8))
    assert fit is not None and fit.held_back == 0 and fit.edges_heard > 0.9
    assert abs(marked_by(frame, target, fit)) < 0.5 * sigmas
    # 39 mm along the plate with its fin, said to be the same place: the fit says so too.
    frame, target = _frame(FIN, 39.2, 4), DenseTarget.of(_frame(FIN, 0.0, 1))
    fit = fit_pair(frame, target)
    assert fit is not None and fit.held_back == 0 and fit.matched > 0.9
    assert _error(fit, frame, 39.2) > 35.0
    assert abs(marked_by(frame, target, fit)) < 0.5 * sigmas


def test_a_repeated_pattern_keeps_the_fit_its_seed_led_to():
    frame, target = _frame(RIBS, 1.0, 2), DenseTarget.of(_frame(RIBS, 0.0, 1))
    true = fit_pair(frame, target, _truth(1.0))
    assert true is not None and true.restart_mm == 0.0 and _error(true, frame, 1.0) < 0.05
    assert true.facing > 0.05  # the ribs' faces are seen,
    assert true.edges_heard == 0.0  # so the edges are not asked
    # One rib along is as good a place by everything a frame holds.
    one_along = Motion(_truth(1.0).rotation, _truth(5.0).translation)
    other = fit_pair(frame, target, one_along)
    assert other is not None and other.restart_mm == 0.0
    assert _error(other, frame, 1.0) == pytest.approx(4.0, abs=0.1)


def test_what_the_reference_could_not_see_is_not_counted():
    frame, target = _frame(FIN, 20.0, 3), DenseTarget.of(_frame(FIN, 0.0, 1))
    fit = fit_pair(frame, target, _truth(20.0))
    assert fit is not None
    assert _error(fit, frame, 20.0) < 0.1
    # A sixth of the frame is beyond the reference's image; the rest lies on it.
    assert 0.75 < fit.seen < 0.9
    assert fit.matched == pytest.approx(fit.seen, abs=0.03) and fit.cost < 0.2
    sample = frame.points[frame.even()]
    costs, counted = dense_fit.point_costs(sample, frame.edge_sample(), target, fit.motion)
    # Counted, they would cost the cap wherever they are not beside the image's last pixels.
    assert costs[: len(sample)][~counted[: len(sample)]].mean() > 0.7


def test_a_face_the_reference_had_behind_the_rib_is_not_matched_to_the_face_it_saw():
    reference, frame = _frame(WALL, 12.0, 1), _frame(WALL, -10.0, 2)
    truth = Motion.of(_pose(12.0)).compose(Motion.of(_pose(-10.0)).inverse())
    seeing = DenseTarget.of(reference)
    assert reference.view.far is not None
    unseeing = replace(reference.view, far=None)
    assert unseeing == reference.view
    blind = DenseTarget(reference.points, reference.normals, reference.edges, unseeing)

    # The rib's face at x = 0 is turned to the frame and away from the reference.
    world = Motion.of(_pose(-10.0)).inverse().apply(frame.edges)
    hidden = (np.abs(world[:, 0]) < 0.4) & (world[:, 2] > 4.0) & (world[:, 2] < 13.0)
    assert hidden.sum() > 500
    placed = truth.apply(frame.edges)
    assert blind.sees(placed[hidden]).all()
    assert seeing.sees(placed[hidden]).mean() < 0.25
    assert seeing.sees(placed[~hidden]).mean() > 0.8

    # Hidden is further behind what was seen than a partner is ever looked for within.
    own = reference.points[reference.even()]
    assert reference.view.sees(own).mean() > 0.97  # all but the image's last pixels
    assert reference.view.sees(own * (1.0 + 2.0 / own[:, 2:3])).mean() > 0.95
    assert reference.view.sees(own * (1.0 + 5.0 / own[:, 2:3])).mean() < 0.2

    centre = frame.points[frame.even()].mean(axis=0)

    def error(fit: dense_fit.DenseFit | None) -> float:
        assert fit is not None
        return float(np.linalg.norm(fit.motion.apply(centre) - truth.apply(centre)))

    assert error(fit_pair(frame, seeing, truth)) < 0.1
    # Counted, the far face finds the near one and the fit ends a rib's thickness away.
    assert 2.5 < error(fit_pair(frame, blind, truth)) < 3.5


def test_an_edge_points_partner_is_the_nearest_edge_that_drops_the_same_way():
    """A rail's two top edges, 2 mm apart: each drops outwards, and is only its own partner."""
    along = np.arange(0.0, 40.0, 0.25)
    near = np.column_stack([along, np.zeros_like(along), np.full_like(along, 170.0)])
    far = near + np.array([0.0, 2.0, 0.0])
    drops = np.vstack(
        [np.tile([0.0, -1.0, 0.0], (len(near), 1)), np.tile([0.0, 1.0, 0.0], (len(far), 1))]
    )
    plate = np.column_stack(
        [
            np.repeat(along, 4),
            np.tile([0.0, 0.5, 1.5, 2.0], len(along)),
            np.full(4 * len(along), 170.0),
        ]
    )
    normals = np.tile([0.0, 0.0, -1.0], (len(plate), 1))
    told = DenseTarget(plate, normals, np.vstack([near, far]), edge_drops=drops)
    untold = DenseTarget(plate, normals, np.vstack([near, far]))
    # 0.7 mm from the near edge and 1.3 from the far one, dropping as the far one does.
    placed = near[20:140] + np.array([0.0, 0.7, 0.0])
    theirs = np.tile([0.0, 1.0, 0.0], (len(placed), 1))
    partner, found = dense_fit._edge_partners(told, placed, theirs, 3.0)
    assert found.all()
    np.testing.assert_allclose(told.edges[partner][:, 1], 2.0)
    partner, found = dense_fit._edge_partners(untold, placed, theirs, 3.0)
    assert found.all()
    np.testing.assert_allclose(untold.edges[partner][:, 1], 0.0)
    # Within a millimetre only the wrong one is in reach, and that is no partner.
    assert not dense_fit._edge_partners(told, placed, theirs, 1.0)[1].any()
    # Sixty degrees is the most two drops may differ by.
    for degrees, agrees in ((50.0, True), (70.0, False)):
        turned = np.tile(
            [np.sin(np.radians(degrees)), np.cos(np.radians(degrees)), 0.0], (len(placed), 1)
        )
        assert dense_fit._edge_partners(told, placed, turned, 3.0)[1].all() == agrees
    # Carried by a motion, the drops turn with the points.
    quarter = Motion(np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]), np.zeros(3))
    moved, carried = dense_fit._placed_edges(np.hstack([placed, theirs]), quarter)
    assert carried is not None
    np.testing.assert_allclose(carried, np.tile([-1.0, 0.0, 0.0], (len(placed), 1)), atol=1e-12)
    np.testing.assert_allclose(moved, quarter.apply(placed))
    assert dense_fit._placed_edges(placed, quarter)[1] is None


def test_a_frame_from_the_other_side_of_the_fin_is_not_drawn_across_it():
    def shot(azimuth: float, seed: int) -> tuple[DenseFrame, Motion]:
        pose = look_at(
            (0.0, 0.0, 5.0), azimuth_degrees=azimuth, elevation_degrees=60.0, depth=170.0
        )
        raw = render_mesh(_scene(FIN), pose, jitter=0.05, seed=seed).raw
        return dense_frame(depth_image(raw, SCALE), FACTORY_INTRINSICS, BAND), Motion.of(pose)

    (reference, at_reference), (frame, at_frame) = shot(0.0, 1), shot(180.0, 2)
    truth = at_reference.compose(at_frame.inverse())
    fit = fit_pair(frame, DenseTarget.of(reference), truth)
    assert fit is not None and fit.held_back == 0
    assert _error_against(fit, frame, truth) < 0.1
    # Any edge for a partner: the fin's far edge is taken for its near one.
    untold = DenseTarget(reference.points, reference.normals, reference.edges, reference.view)
    drawn = fit_pair(frame, untold, truth)
    assert drawn is not None
    assert _error_against(drawn, frame, truth) > 0.3


def test_no_overlap_is_no_fit():
    target = DenseTarget.of(_frame(FIN, 0.0, 1))
    assert fit_pair(_frame(FIN, 2.8, 2), target, _truth(150.0)) is None
    frame = _frame(FIN, 2.8, 2)
    few = DenseFrame(
        frame.points[:50],
        frame.normals[:50],
        frame.rows[:50],
        frame.cols[:50],
        frame.edges,
        frame.view,
    )
    assert fit_pair(few, target) is None


def test_a_target_of_several_frames_holds_a_frame_none_of_them_covers():
    first, second = _frame(FIN, 0.0, 1), _frame(FIN, 40.0, 4)
    target = DenseTarget.merged([(first, Motion.identity()), (second, _truth(40.0))])
    assert target.view is None
    assert len(target.points) == len(first) + len(second)
    assert len(target.edges) == len(first.edges) + len(second.edges)
    np.testing.assert_allclose(np.linalg.norm(target.normals, axis=1), 1.0, atol=1e-9)
    frame = _frame(FIN, 20.0, 3)
    fit = fit_pair(frame, target, _truth(20.0))
    assert fit is not None
    assert fit.seen == 1.0 and fit.matched > 0.95
    assert _error(fit, frame, 20.0) < 0.1
    thin = DenseTarget.merged(
        [(first, Motion.identity()), (second, _truth(40.0))], points_each=5000
    )
    assert 8000 < len(thin.points) <= 11000


# --- what an outline is not, and what nothing holds ------------------------------------


def test_a_ball_alone_keeps_the_turn_its_seed_gave_it_and_says_so():
    frame, target = _ball_frame(False, 3.0, 2), DenseTarget.of(_ball_frame(False, 0.0, 1))
    assert len(frame.edges) > 800  # an outline all the way round, which is not a place on the ball
    for seed, turn_left in ((_turned(), 0.0), (None, 3.0)):
        fit = fit_pair(frame, target, seed)
        assert fit is not None
        assert fit.held_back == 3
        assert fit.edges_heard == 0.0 and fit.facing > 0.15
        off = fit.motion.compose(_turned().inverse()).angle_degrees()
        assert off == pytest.approx(turn_left, abs=0.05)
        assert fit.matched > 0.98 and fit.cost < 0.06  # and it lies on the ball either way


def test_a_block_beside_the_ball_says_how_far_it_turned():
    frame, target = _ball_frame(True, 3.0, 2), DenseTarget.of(_ball_frame(True, 0.0, 1))
    for seed in (_turned(), None):
        fit = fit_pair(frame, target, seed)
        assert fit is not None
        assert fit.held_back == 0 and fit.edges_heard == 0.0
        assert fit.motion.compose(_turned().inverse()).angle_degrees() < 0.1
        assert _error_against(fit, frame, _turned()) < 0.05


def test_a_twist_is_the_motion_between_two_motions():
    before, after = Motion.of(_round(0.0)), Motion.of(_round(3.0))
    centre, radius = np.array([5.0, -3.0, 160.0]), 30.0
    twist = dense_fit._twist(before, after, centre, radius)
    assert np.linalg.norm(twist[:3]) == pytest.approx(np.radians(3.0) * radius, rel=1e-3)
    again = dense_fit._carried(twist, centre, radius).compose(before)
    np.testing.assert_allclose(again.rotation, after.rotation, atol=1e-9)
    np.testing.assert_allclose(again.translation, after.translation, atol=1e-7)
    np.testing.assert_allclose(dense_fit._twist(before, before, centre, radius), 0.0, atol=1e-9)


def test_edges_are_asked_only_along_what_the_surface_does_not_face():
    up = np.array([0.0, 0.0, 1.0])
    flat = np.tile(up, (500, 1))
    free = dense_fit._free(flat)
    np.testing.assert_allclose(free @ up, 0.0, atol=1e-9)  # held by the surface
    np.testing.assert_allclose(free @ np.array([1.0, 0.0, 0.0]), [1.0, 0.0, 0.0], atol=1e-9)
    rng = np.random.default_rng(5)
    every_way = rng.normal(size=(5000, 3))
    every_way /= np.linalg.norm(every_way, axis=1)[:, None]
    assert not dense_fit._free(every_way).any()
    # A fortieth of the surface facing along x: half of what silences the edges there.
    some = np.concatenate([np.tile(up, (975, 1)), np.tile([1.0, 0.0, 0.0], (25, 1))])
    along = dense_fit._free(some) @ np.array([1.0, 0.0, 0.0])
    assert along[0] ** 2 == pytest.approx(0.5, abs=0.01)


def _bits(fit: dense_fit.DenseFit) -> tuple:
    """Every field of a fit, arrays as bytes: equal only when two fits are the same to the bit."""
    return (
        fit.motion.rotation.tobytes(),
        fit.motion.translation.tobytes(),
        fit.least_constrained.tobytes(),
        *(
            np.float64(value).tobytes()
            for value in (
                fit.cost,
                fit.matched,
                fit.rms,
                fit.seen,
                fit.facing,
                fit.edges_heard,
                fit.restart_mm,
                fit.restart_sigmas,
                fit.seeded_cost,
            )
        ),
        fit.held_back,
        fit.edges,
    )


def test_a_fit_is_the_same_to_the_bit_on_any_number_of_restart_threads():
    """The restarts are independent and chosen among in order: threads change the time only."""
    fin, bare = DenseTarget.of(_frame(FIN, 0.0, 1)), DenseTarget.of(_frame(BARE, 0.0, 1))
    block, ball = (DenseTarget.of(_ball_frame(with_block, 0.0, 1)) for with_block in (True, False))
    pairs = (
        (_frame(FIN, 4.0, 2), fin, None),  # a restart is kept
        (_frame(FIN, 2.8, 2), fin, _truth(2.8)),  # none is
        (_frame(BARE, 2.8, 2), bare, None),  # nothing marks the place
        (_ball_frame(True, 3.0, 2), block, None),
        (_ball_frame(False, 3.0, 2), ball, None),  # directions held back
    )
    before = dense_fit.restart_threads()
    try:
        fits: dict[int, list[dense_fit.DenseFit]] = {}
        for threads in (1, 2, 7):
            assert dense_fit.restart_threads(threads) == threads
            made = [fit_pair(frame, target, seed) for frame, target, seed in pairs]
            fits[threads] = [fit for fit in made if fit is not None]
            assert len(fits[threads]) == len(pairs)
        assert fits[1][0].restart_mm != 0.0 and fits[1][1].restart_mm == 0.0
        for threads in (2, 7):
            assert [_bits(fit) for fit in fits[threads]] == [_bits(fit) for fit in fits[1]]
    finally:
        dense_fit.restart_threads(before)
    with pytest.raises(ValueError):
        dense_fit.restart_threads(0)
    assert dense_fit.restart_threads() == before
