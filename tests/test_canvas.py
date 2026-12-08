# Copyright (C) 2025-2026 Hiroshi Atsuta <atsuta@ieee.org>
# SPDX-License-Identifier: GPL-3.0-only

"""Tests for the PyQt6 viewer widgets."""

from __future__ import annotations

import gc
import math
import os
import warnings

import numpy as np
import pytest

# Run Qt without a display so the test works headless (CI and local).
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from skelarm.skeleton import LinkProp, Skeleton

pytestmark = pytest.mark.integration


@pytest.fixture(scope="module")
def qapp():  # noqa: ANN201
    """Provide a single QApplication instance for the GUI tests."""
    from PyQt6.QtWidgets import QApplication

    app = QApplication.instance() or QApplication([])
    return app


def test_sliders_respect_joint_limits(qapp) -> None:  # noqa: ANN001, ARG001
    """Each joint slider's range should come from the link's qmin/qmax, not a fixed +/-180."""
    from skelarm.canvas import SkelarmViewer

    link_props = [
        LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi / 2, qmax=np.pi / 2),
        LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi / 4, qmax=np.pi / 4),
    ]
    viewer = SkelarmViewer(Skeleton(link_props))

    assert (viewer.sliders[0].minimum(), viewer.sliders[0].maximum()) == (-90, 90)
    assert (viewer.sliders[1].minimum(), viewer.sliders[1].maximum()) == (-45, 45)


def test_control_panel_width_is_fixed(qapp) -> None:  # noqa: ANN001, ARG001
    """The joint-controls panel keeps a constant width, independent of its content."""
    from skelarm.canvas import _PANEL_WIDTH_PX, SkelarmViewer

    link_props = [LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi)]
    viewer = SkelarmViewer(Skeleton(link_props))
    panel = viewer.controls_panel
    assert panel.minimumWidth() == panel.maximumWidth() == _PANEL_WIDTH_PX


def test_slider_range_rounds_inward_to_stay_within_limits(qapp) -> None:  # noqa: ANN001, ARG001
    """Fractional limits must round inward so the slider can't exceed the enforced range."""
    from skelarm.canvas import SkelarmViewer

    qmin = np.deg2rad(-44.6)
    qmax = np.deg2rad(89.6)
    link_props = [LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=qmin, qmax=qmax)]
    viewer = SkelarmViewer(Skeleton(link_props))
    slider = viewer.sliders[0]

    # Tightest integer degrees strictly inside the limit range.
    assert (slider.minimum(), slider.maximum()) == (-44, 89)
    # Converting the extremes back to radians stays within the enforced limits.
    assert math.radians(slider.minimum()) >= qmin
    assert math.radians(slider.maximum()) <= qmax


def test_moving_slider_to_limit_does_not_trigger_clamp_warning(qapp) -> None:  # noqa: ANN001, ARG001
    """Driving a slider to its extreme must not produce an out-of-limit clamp warning."""
    from skelarm.canvas import SkelarmViewer

    qmax = np.deg2rad(89.6)
    link_props = [LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-qmax, qmax=qmax)]
    viewer = SkelarmViewer(Skeleton(link_props))
    slider = viewer.sliders[0]

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        slider.setValue(slider.maximum())  # drag to the top

    assert not [w for w in caught if "clamped" in str(w.message)]
    assert viewer.skeleton.q[0] == pytest.approx(math.radians(slider.maximum()))
    assert viewer.skeleton.q[0] <= qmax


def test_moving_one_slider_leaves_other_joints_unchanged(qapp) -> None:  # noqa: ANN001, ARG001
    """Adjusting one joint's slider must not snap the other joints to whole degrees."""
    from skelarm.canvas import SkelarmViewer

    link_props = [
        LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi),
        LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi),
    ]
    skeleton = Skeleton(link_props)
    skeleton.q = np.array([0.2, 0.3])  # joint 2 carries sub-degree precision
    viewer = SkelarmViewer(skeleton)

    viewer.sliders[0].setValue(40)  # move only joint 1

    assert viewer.skeleton.q[0] == pytest.approx(math.radians(40))
    assert viewer.skeleton.q[1] == pytest.approx(0.3)  # joint 2 left exactly as it was


def test_refresh_from_skeleton_syncs_sliders_and_labels(qapp) -> None:  # noqa: ANN001, ARG001
    """Externally-driven joint angles are reflected in the sliders and labels."""
    from skelarm.canvas import SkelarmViewer

    link_props = [
        LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi),
        LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi),
    ]
    viewer = SkelarmViewer(Skeleton(link_props))

    # Simulate the model being driven outside the GUI (e.g. by a controller).
    viewer.skeleton.q = np.array([np.radians(30.0), np.radians(-60.0)])
    viewer.refresh_from_skeleton()

    assert (viewer.sliders[0].value(), viewer.sliders[1].value()) == (30, -60)
    assert (viewer.angle_labels[0].text(), viewer.angle_labels[1].text()) == ("30°", "-60°")


def test_refresh_from_skeleton_does_not_feed_back_into_state(qapp) -> None:  # noqa: ANN001, ARG001
    """Refreshing must not let the rounded slider values overwrite the exact joint state."""
    from skelarm.canvas import SkelarmViewer

    link_props = [LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi)]
    viewer = SkelarmViewer(Skeleton(link_props))

    set_deg = 30.4  # sub-degree precision
    viewer.skeleton.q = np.array([np.radians(set_deg)])
    exact = viewer.skeleton.q.copy()
    viewer.refresh_from_skeleton()

    assert viewer.skeleton.q == pytest.approx(exact)  # blocked signals, no round-trip clobber
    assert viewer.sliders[0].value() == round(set_deg)


def test_fit_scale_fits_arm_within_widget() -> None:
    """The fitted scale keeps a fully-extended arm inside the widget, up to a margin."""
    from skelarm.canvas import _MARGIN_PX, _fit_scale

    width = 400
    reach = 2.0
    scale = _fit_scale(reach, width, width)

    half = width / 2
    assert reach * scale <= half  # fully-extended arm fits within half the smaller dimension
    assert reach * scale == pytest.approx(half - _MARGIN_PX)  # tight to the margin


def test_fit_scale_falls_back_for_degenerate_input() -> None:
    """A non-positive reach or widget size falls back to the default scale."""
    from skelarm.canvas import _DEFAULT_SCALE, _fit_scale

    assert _fit_scale(0.0, 400, 400) == _DEFAULT_SCALE  # arm has no reach
    assert _fit_scale(2.0, 0, 0) == _DEFAULT_SCALE  # widget not laid out yet


def test_initial_label_shows_rounded_angle_matching_slider(qapp) -> None:  # noqa: ANN001, ARG001
    """The initial joint label is the rounded angle and matches the slider value."""
    from skelarm.canvas import SkelarmViewer

    link_props = [LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi)]
    skeleton = Skeleton(link_props)
    skeleton.q = np.array([np.radians(44.7)])  # rounds up to 45, not truncated to 44
    viewer = SkelarmViewer(skeleton)

    assert viewer.sliders[0].value() == round(44.7)
    assert viewer.angle_labels[0].text() == f"{viewer.sliders[0].value()}°"


# === interactive inverse kinematics ===


def _two_link_viewer():  # noqa: ANN202
    """A two-link viewer seeded at a non-singular pose for IK interaction tests."""
    from skelarm.canvas import SkelarmViewer

    link_props = [
        LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi),
        LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi),
    ]
    skeleton = Skeleton(link_props)
    skeleton.q = np.array([0.3, 0.3])  # bent (non-singular) seed
    return SkelarmViewer(skeleton)


def test_solve_to_world_moves_endpoint(qapp) -> None:  # noqa: ANN001, ARG001
    """solve_to_world drives the endpoint to a reachable world point."""
    viewer = _two_link_viewer()

    viewer.canvas.solve_to_world(0.5, 1.2)

    tip = viewer.canvas.skeleton.links[-1]
    assert np.array([tip.xe, tip.ye]) == pytest.approx(np.array([0.5, 1.2]), abs=1e-4)


def test_solve_to_world_updates_sliders(qapp) -> None:  # noqa: ANN001, ARG001
    """An IK solve refreshes the joint sliders to match the new pose."""
    viewer = _two_link_viewer()

    viewer.canvas.solve_to_world(0.5, 1.2)

    for slider, angle in zip(viewer.sliders, viewer.canvas.skeleton.q, strict=True):
        assert slider.value() == round(math.degrees(angle))


def test_solve_to_world_records_ik_result(qapp) -> None:  # noqa: ANN001, ARG001
    """A reachable click records a successful IKResult on the canvas."""
    viewer = _two_link_viewer()

    viewer.canvas.solve_to_world(0.5, 1.2)

    result = viewer.canvas.last_ik_result
    assert result is not None
    assert result.success
    assert result.status == "converged"


def test_unreachable_click_records_stalled_result(qapp) -> None:  # noqa: ANN001, ARG001
    """An out-of-reach click records an unsuccessful, stalled IKResult."""
    viewer = _two_link_viewer()

    viewer.canvas.solve_to_world(5.0, 0.0)  # beyond the reach of 2.0

    result = viewer.canvas.last_ik_result
    assert result is not None
    assert not result.success
    assert result.status == "stalled"


def test_manual_pose_clears_ik_status(qapp) -> None:  # noqa: ANN001, ARG001
    """Posing a joint by hand clears the stale IK target/result."""
    viewer = _two_link_viewer()
    viewer.canvas.solve_to_world(0.5, 1.2)
    assert viewer.canvas.last_ik_result is not None

    slider = viewer.sliders[0]
    slider.setValue(slider.value() + 10)  # manual forward-kinematics pose change

    assert viewer.canvas.last_ik_result is None


def test_left_click_solves_ik_at_clicked_point(qapp) -> None:  # noqa: ANN001, ARG001
    """A left click maps the pixel to a world point and solves IK to reach it."""
    from PyQt6.QtCore import QEvent, QPointF, Qt
    from PyQt6.QtGui import QMouseEvent

    viewer = _two_link_viewer()
    canvas = viewer.canvas
    canvas.resize(400, 400)

    # Build the pixel that maps back to world (0.5, 1.2) under the canvas mapping.
    target = (0.5, 1.2)
    px = canvas.width() / 2 + target[0] * canvas.scale_factor
    py = canvas.height() / 2 - target[1] * canvas.scale_factor
    event = QMouseEvent(
        QEvent.Type.MouseButtonPress,
        QPointF(px, py),
        Qt.MouseButton.LeftButton,
        Qt.MouseButton.LeftButton,
        Qt.KeyboardModifier.NoModifier,
    )
    canvas.mousePressEvent(event)

    tip = canvas.skeleton.links[-1]
    assert np.array([tip.xe, tip.ye]) == pytest.approx(np.array(target), abs=1e-3)


def test_left_drag_solves_ik(qapp) -> None:  # noqa: ANN001, ARG001
    """Moving the mouse with the left button held solves IK toward the cursor."""
    from PyQt6.QtCore import QEvent, QPointF, Qt
    from PyQt6.QtGui import QMouseEvent

    viewer = _two_link_viewer()
    canvas = viewer.canvas
    canvas.resize(400, 400)

    target = (0.8, 0.9)
    px = canvas.width() / 2 + target[0] * canvas.scale_factor
    py = canvas.height() / 2 - target[1] * canvas.scale_factor
    event = QMouseEvent(
        QEvent.Type.MouseMove,
        QPointF(px, py),
        Qt.MouseButton.NoButton,
        Qt.MouseButton.LeftButton,  # left button held during the move
        Qt.KeyboardModifier.NoModifier,
    )
    canvas.mouseMoveEvent(event)

    tip = canvas.skeleton.links[-1]
    assert np.array([tip.xe, tip.ye]) == pytest.approx(np.array(target), abs=1e-3)


@pytest.mark.parametrize("drag", [False, True], ids=["click", "drag"])
def test_drag_to_pose_switches_mouse_posing_on_and_off(qapp, drag: bool) -> None:  # noqa: ANN001, ARG001, FBT001
    """With ``drag_to_pose`` off, a left click or drag leaves the arm, the IK target, and ``pose_changed`` alone."""
    from PyQt6.QtCore import QEvent, QPointF, Qt
    from PyQt6.QtGui import QMouseEvent

    # Hold the viewer: it owns the canvas, and once dropped it lives only until the garbage
    # collector reaches its reference cycle, which then destroys the canvas mid-test.
    viewer = _two_link_viewer()
    canvas = viewer.canvas
    gc.collect()  # so a dropped viewer fails here every time, not by the collector's timing
    canvas.resize(400, 400)
    emitted: list[None] = []
    canvas.pose_changed.connect(lambda: emitted.append(None))
    target = (0.5, 1.2)
    position = QPointF(
        canvas.width() / 2 + target[0] * canvas.scale_factor, canvas.height() / 2 - target[1] * canvas.scale_factor
    )
    if drag:  # a move with the left button held
        event = QMouseEvent(
            QEvent.Type.MouseMove,
            position,
            Qt.MouseButton.NoButton,
            Qt.MouseButton.LeftButton,
            Qt.KeyboardModifier.NoModifier,
        )
        deliver = canvas.mouseMoveEvent
    else:
        event = QMouseEvent(
            QEvent.Type.MouseButtonPress,
            position,
            Qt.MouseButton.LeftButton,
            Qt.MouseButton.LeftButton,
            Qt.KeyboardModifier.NoModifier,
        )
        deliver = canvas.mousePressEvent
    assert canvas.drag_to_pose  # on by default

    canvas.drag_to_pose = False
    start = canvas.skeleton.q.copy()
    deliver(event)
    assert np.array_equal(canvas.skeleton.q, start)
    assert emitted == []
    assert canvas.last_ik_result is None
    assert canvas._ik_target is None  # noqa: SLF001  # so no target marker is drawn

    canvas.drag_to_pose = True
    deliver(event)
    tip = canvas.skeleton.links[-1]
    assert np.array([tip.xe, tip.ye]) == pytest.approx(np.array(target), abs=1e-3)
    assert emitted == [None]
    assert canvas.last_ik_result is not None
    assert canvas._ik_target == pytest.approx(target)  # noqa: SLF001


def _trail_canvas():  # noqa: ANN202  # SkelarmCanvas (lazy PyQt import)
    """Return a shown 400x300 canvas of a two-link arm, ready to grab."""
    from skelarm.canvas import SkelarmCanvas

    skeleton = Skeleton(
        [
            LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi),
            LinkProp(length=0.8, m=0.8, i=0.05, rgx=0.4, rgy=0.0, qmin=-np.pi, qmax=np.pi),
        ]
    )
    canvas = SkelarmCanvas(skeleton)
    canvas.resize(400, 300)
    canvas.show()
    return canvas


def test_static_trails_look_like_trails_and_hide_with_them(qapp) -> None:  # noqa: ANN001, ARG001
    """A static trail renders like the same live trail and is hidden by ``show_trails`` too."""
    from PyQt6.QtGui import QColor

    from skelarm.canvas import TrailOverlay

    canvas = _trail_canvas()
    plain = canvas.grab().toImage()
    overlay = TrailOverlay(np.array([[0.0, 0.0], [0.5, 0.5], [1.0, 0.2]]), QColor(70, 90, 160, 55), 2.0)
    canvas.trails = [overlay]
    live = canvas.grab().toImage()
    canvas.trails = []
    canvas.static_trails = [overlay]
    cached = canvas.grab().toImage()
    assert cached != plain
    assert _max_channel_difference(cached, live) <= 2  # noqa: PLR2004  # compositing may round differently
    canvas.show_trails = False
    assert canvas.grab().toImage() == plain


def _max_channel_difference(a, b) -> int:  # noqa: ANN001  # two same-sized QImages
    """Return the largest per-channel difference between two images."""
    from PyQt6.QtGui import QImage

    def pixels(image) -> np.ndarray:  # noqa: ANN001
        image = image.convertToFormat(QImage.Format.Format_RGBA8888)
        data = image.constBits()
        data.setsize(image.sizeInBytes())
        return np.frombuffer(data, dtype=np.uint8).astype(np.int16)

    return int(np.max(np.abs(pixels(a) - pixels(b))))


def test_static_trails_are_drawn_once_and_reused(qapp, monkeypatch) -> None:  # noqa: ANN001, ARG001
    """Static trails are rasterized once; repaints reuse the image until the list is replaced or the view changes."""
    from PyQt6.QtGui import QColor

    from skelarm.canvas import SkelarmCanvas, TrailOverlay

    drawn: list[TrailOverlay] = []
    original = SkelarmCanvas._draw_trail  # noqa: SLF001  # count the per-trail drawing work

    def counting(self: SkelarmCanvas, painter: object, trail: TrailOverlay, cx: float, cy: float) -> None:
        drawn.append(trail)
        original(self, painter, trail, cx, cy)  # type: ignore[arg-type]

    monkeypatch.setattr(SkelarmCanvas, "_draw_trail", counting)
    canvas = _trail_canvas()
    points = np.array([[0.0, 0.0], [0.5, 0.5], [1.0, 0.2]])
    saved = [TrailOverlay(points, QColor(70, 90, 160, 55)), TrailOverlay(points * 0.5, QColor(70, 90, 160, 55))]
    canvas.static_trails = saved
    canvas.grab()
    assert len(drawn) == 2  # noqa: PLR2004
    canvas.grab()
    canvas.grab()
    assert len(drawn) == 2  # noqa: PLR2004  # reused, not redrawn
    canvas.static_trails = [*saved]  # replaced by a new list
    canvas.grab()
    assert len(drawn) == 4  # noqa: PLR2004
    canvas.resize(500, 300)  # the view changed
    canvas.grab()
    assert len(drawn) == 6  # noqa: PLR2004
    current = TrailOverlay(points, QColor(200, 30, 120, 230))
    canvas.trails = [current]  # live trails are drawn on every repaint
    canvas.grab()
    canvas.grab()
    assert drawn[6:] == [current, current]


def test_trail_overlays_are_drawn_solid_and_toggleable(qapp) -> None:  # noqa: ANN001, ARG001
    """Trail overlays change the rendered pixels, hide with ``show_trails``, and need two points to draw."""
    from PyQt6.QtGui import QColor

    from skelarm.canvas import SkelarmCanvas, TrailOverlay

    skeleton = Skeleton(
        [
            LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi),
            LinkProp(length=0.8, m=0.8, i=0.05, rgx=0.4, rgy=0.0, qmin=-np.pi, qmax=np.pi),
        ]
    )
    canvas = SkelarmCanvas(skeleton)
    canvas.resize(400, 300)
    canvas.show()
    plain = canvas.grab().toImage()
    points = np.array([[0.0, 0.0], [0.5, 0.5], [1.0, 0.2]])
    canvas.trails = [TrailOverlay(points, QColor(200, 30, 120, 230), 2.0)]
    assert canvas.grab().toImage() != plain
    canvas.show_trails = False
    assert canvas.grab().toImage() == plain
    canvas.show_trails = True
    canvas.trails = [TrailOverlay(points[:1], QColor(200, 30, 120, 230), 2.0)]  # a lone point is not a path
    assert canvas.grab().toImage() == plain


def test_clicking_the_canvas_takes_the_focus_from_an_input(qapp) -> None:  # noqa: ANN001, ARG001
    """A click on the arm moves the keyboard focus off a number box, so its keys go back to the shortcuts."""
    from PyQt6.QtCore import Qt
    from PyQt6.QtTest import QTest
    from PyQt6.QtWidgets import QApplication, QDoubleSpinBox, QVBoxLayout, QWidget

    from skelarm.canvas import SkelarmCanvas

    window = QWidget()
    layout = QVBoxLayout(window)
    canvas = SkelarmCanvas(Skeleton([LinkProp(length=1.0, m=1.0, i=0.1, rgx=0.5, rgy=0.0, qmin=-np.pi, qmax=np.pi)]))
    canvas.setMinimumSize(200, 200)
    box = QDoubleSpinBox()
    layout.addWidget(canvas)
    layout.addWidget(box)
    window.show()
    window.activateWindow()
    box.setFocus()
    QApplication.processEvents()

    QTest.mouseClick(canvas, Qt.MouseButton.LeftButton)  # type: ignore[call-overload]  # PyQt6 stubs type QTest methods as bound

    assert not box.hasFocus()
    assert canvas.hasFocus()
