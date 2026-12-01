import numpy as np
import pytest


def normalize_error(cx: float, cy: float, w: int, h: int):
    err_x = (cx - w / 2.0) / (w / 2.0)
    err_y = (cy - h / 2.0) / (h / 2.0)
    return err_x, err_y


def select_spatial_target(candidates, has_prev: bool, prev_err_x: float):
    if not candidates:
        return None
    if has_prev:
        return min(candidates, key=lambda c: abs(c['err_x'] - prev_err_x))
    return max(candidates, key=lambda c: c['conf'])


def test_center_normalization():
    ex, ey = normalize_error(320.0, 240.0, 640, 480)
    assert ex == pytest.approx(0.0)
    assert ey == pytest.approx(0.0)


def test_corner_normalization():
    ex, ey = normalize_error(640.0, 0.0, 640, 480)
    assert ex == pytest.approx(1.0)
    assert ey == pytest.approx(-1.0)


def test_spatial_lock_prevents_target_jumping():
    candidates = [
        {'class': 'person', 'conf': 0.72, 'err_x': 0.08},   # Текущая цель рядом с центром
        {'class': 'person', 'conf': 0.95, 'err_x': -0.75},  # Новый прохожий с краю кадра
    ]
    chosen = select_spatial_target(candidates, has_prev=True, prev_err_x=0.05)
    assert chosen['err_x'] == pytest.approx(0.08)


def test_initial_acquisition_picks_highest_confidence():
    candidates = [
        {'class': 'car', 'conf': 0.65, 'err_x': 0.10},
        {'class': 'person', 'conf': 0.88, 'err_x': -0.40},
    ]
    chosen = select_spatial_target(candidates, has_prev=False, prev_err_x=0.0)
    assert chosen['class'] == 'person'