"""Opt-in regression for the real OpenCV/Qt window and mouse coordinates."""

import os
from unittest.mock import Mock

import cv2
import numpy as np
from obot.camera_spray import SprayControl
from obot.dual_compressed_viewer import DualCompressedViewer
from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QStatusBar, QToolBar
import pytest
import rclpy


@pytest.mark.skipif(
    os.environ.get('OBOT_TEST_DESKTOP') != '1',
    reason='requires an interactive OpenCV/Qt desktop',
)
def test_real_qt_window_renders_complete_composite_and_maps_mouse(monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    monkeypatch.setattr(DualCompressedViewer, '_manual_stop', lambda self: None)
    monkeypatch.setattr(DualCompressedViewer, '_manual_tick', lambda self: None)
    monkeypatch.setattr(DualCompressedViewer, '_manual_press', lambda self, name: None)
    monkeypatch.setattr(DualCompressedViewer, '_click_poll', lambda self: None)
    monkeypatch.setattr(DualCompressedViewer, '_click_request', lambda *args, **kwargs: None)
    monkeypatch.setattr(DualCompressedViewer, '_universal_stop', lambda self: None)
    monkeypatch.setattr(SprayControl, 'start', lambda self, mode: None)
    monkeypatch.setattr(SprayControl, 'cancel', lambda self: None)
    monkeypatch.setattr(SprayControl, 'cancel_all', lambda self: None)
    title = f'View2cams desktop regression {os.getpid()}'
    rclpy.init(args=['test', '--ros-args', '-p', f'combined_window:={title}'])
    node = DualCompressedViewer()
    try:
        node.max_display_hz = 0.0
        node.last_left = np.full((480, 640, 3), (35, 75, 155), dtype=np.uint8)
        node.last_right = np.full((480, 640, 3), (80, 140, 90), dtype=np.uint8)
        node._select_front_target = Mock()
        node.draw()
        app = QApplication.instance()
        widget = next(w for w in app.topLevelWidgets() if w.windowTitle() == title)

        def verify_window():
            for _ in range(12):
                node.draw()
                QTest.qWait(20)
            x, y, width, height = cv2.getWindowImageRect(title)
            toolbar = widget.findChild(QToolBar)
            statusbar = widget.findChild(QStatusBar)
            usable_height = widget.height() - toolbar.height() - statusbar.height()
            expected_front_width = min(widget.width() / 1.5, usable_height * 640 / 605)
            assert node.front_display_size[0] == pytest.approx(
                expected_front_width, rel=0.02)
            assert width / height == pytest.approx(960 / 605, rel=0.01)
            assert node._panel.shape[1] > 80
            assert node._panel.shape[0] > 90
            assert {'reset', 'clear'} <= node._panel_hits.keys()
            assert {'FORWARD', 'REVERSE'} <= node._directional_hits.keys()
            assert node._spray_hits
            assert node._front_display_origin == (0, 0)

            screen_point = QPoint(x + width // 4, y + height // 4)
            child = widget.childAt(widget.mapFromGlobal(screen_point))
            assert child is not None
            QTest.mouseClick(child, Qt.LeftButton, Qt.NoModifier,
                             child.mapFromGlobal(screen_point))
            cv2.waitKey(20)
            selected_x, selected_y = node._select_front_target.call_args.args
            assert selected_x == pytest.approx(width // 4, abs=2)
            assert selected_y == pytest.approx(height // 4, abs=2)
            node._select_front_target.reset_mock()

            if x > widget.mapToGlobal(QPoint(0, 0)).x() + 10:
                outside = QPoint(x - 5, y + height // 4)
                target = widget.childAt(widget.mapFromGlobal(outside)) or widget
                QTest.mouseClick(target, Qt.LeftButton, Qt.NoModifier,
                                 target.mapFromGlobal(outside))
                cv2.waitKey(20)
                node._select_front_target.assert_not_called()

        verify_window()
        widget.showNormal()
        cv2.resizeWindow(title, 900, 600)
        QTest.qWait(100)
        verify_window()
        widget.showMaximized()
        QTest.qWait(100)
        verify_window()
    finally:
        node.destroy_node()
        rclpy.shutdown()
