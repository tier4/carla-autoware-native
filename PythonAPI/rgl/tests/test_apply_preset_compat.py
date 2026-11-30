#!/usr/bin/env python3
"""CARLA-free unit tests for apply_preset hesai_ros_driver_compat default logic.

Verifies the truth table for the None/True/False sentinel:
  - None + Hesai   → horizontal_start_angle set to -90.0
  - None + non-Hesai → NOT set, NO warning
  - True  + Hesai  → set to -90.0
  - True  + non-Hesai → warning emitted
  - False + Hesai  → NOT set
  - False + non-Hesai → nothing

These tests do NOT require a live CARLA server or the carla Python wheel.

Usage:
    python3 test_apply_preset_compat.py

Exit code 0 on full success, 1 on any failure.
"""

import os
import sys
import warnings

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from lidar_models import apply_preset


# ---------------------------------------------------------------------------
# FakeBlueprint
# ---------------------------------------------------------------------------

class FakeBlueprint:
    """Minimal blueprint stub. Records set_attribute calls; never raises."""

    def __init__(self):
        self.attrs = {}

    def set_attribute(self, name, value):
        self.attrs[name] = value

    def get_attribute(self, name):
        return self.attrs.get(name)


# ---------------------------------------------------------------------------
# Test cases
# ---------------------------------------------------------------------------

def test_default_hesai_sets_start_angle():
    """None (default) + Hesai model → horizontal_start_angle == '-90.0'."""
    bp = FakeBlueprint()
    apply_preset(bp, "HesaiPandar128E4X")
    assert bp.attrs.get("horizontal_start_angle") == "-90.0", (
        f"Expected '-90.0', got {bp.attrs.get('horizontal_start_angle')!r}")


def test_default_non_hesai_no_angle_no_warning():
    """None (default) + non-Hesai → NOT set, zero warnings."""
    bp = FakeBlueprint()
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        apply_preset(bp, "VelodyneVLP16")
    assert "horizontal_start_angle" not in bp.attrs, (
        "horizontal_start_angle should NOT be set for non-Hesai default")
    assert len(caught) == 0, (
        f"Expected 0 warnings, got {len(caught)}: {[str(w.message) for w in caught]}")


def test_explicit_false_hesai_no_angle():
    """explicit False + Hesai → horizontal_start_angle NOT set."""
    bp = FakeBlueprint()
    apply_preset(bp, "HesaiPandar128E4X", hesai_ros_driver_compat=False)
    assert "horizontal_start_angle" not in bp.attrs, (
        "horizontal_start_angle should NOT be set when compat=False")


def test_explicit_true_non_hesai_warns():
    """explicit True + non-Hesai → exactly one warning emitted."""
    bp = FakeBlueprint()
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        apply_preset(bp, "VelodyneVLP16", hesai_ros_driver_compat=True)
    assert len(caught) == 1, (
        f"Expected exactly 1 warning, got {len(caught)}: "
        f"{[str(w.message) for w in caught]}")
    assert "non-Hesai" in str(caught[0].message.args[0]), (
        f"Warning text should mention non-Hesai: {caught[0].message.args[0]}")


def test_explicit_true_hesai_sets_start_angle():
    """explicit True + Hesai → horizontal_start_angle == '-90.0'."""
    bp = FakeBlueprint()
    apply_preset(bp, "HesaiPandar128E4X", hesai_ros_driver_compat=True)
    assert bp.attrs.get("horizontal_start_angle") == "-90.0", (
        f"Expected '-90.0', got {bp.attrs.get('horizontal_start_angle')!r}")


def test_explicit_false_non_hesai_nothing():
    """explicit False + non-Hesai → nothing (no attribute, no warning)."""
    bp = FakeBlueprint()
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        apply_preset(bp, "VelodyneVLP16", hesai_ros_driver_compat=False)
    assert "horizontal_start_angle" not in bp.attrs, (
        "horizontal_start_angle should NOT be set when compat=False")
    assert len(caught) == 0, (
        f"Expected 0 warnings, got {len(caught)}: {[str(w.message) for w in caught]}")


def test_scan_timing_default_leaves_attribute_unset():
    """scan_timing None (default) → rgl_scan_timing not set (server default applies)."""
    bp = FakeBlueprint()
    apply_preset(bp, "HesaiPandar128E4X")
    assert "rgl_scan_timing" not in bp.attrs, (
        f"rgl_scan_timing should not be set, got {bp.attrs.get('rgl_scan_timing')!r}")


def test_scan_timing_values_are_passed_through():
    """scan_timing 'velocity_distortion' / 'firing' / 'instant' → rgl_scan_timing set to that value."""
    for value in ("velocity_distortion", "firing", "instant"):
        bp = FakeBlueprint()
        apply_preset(bp, "HesaiPandar128E4X", scan_timing=value)
        assert bp.attrs.get("rgl_scan_timing") == value, (
            f"Expected {value!r}, got {bp.attrs.get('rgl_scan_timing')!r}")


def test_scan_timing_rejects_unknown_value():
    """An unknown scan_timing → ValueError, before any attribute is set."""
    bp = FakeBlueprint()
    try:
        apply_preset(bp, "HesaiPandar128E4X", scan_timing="bogus")
    except ValueError:
        assert not bp.attrs, f"No attribute should be set, got {sorted(bp.attrs)}"
        return
    raise AssertionError("Expected ValueError for scan_timing='bogus'")


def test_udp_start_step_sets_attribute_with_instant():
    """udp_publish start_step with scan_timing 'instant' → rgl_udp_start_step set."""
    bp = FakeBlueprint()
    apply_preset(bp, "HesaiPandar128E4X", scan_timing="instant",
                 udp_publish={"dest_ip": "127.0.0.1", "start_step": 451})
    assert bp.attrs.get("rgl_udp_start_step") == "451", (
        f"Expected '451', got {bp.attrs.get('rgl_udp_start_step')!r}")


def test_udp_start_step_default_leaves_attribute_unset():
    """No start_step → rgl_udp_start_step not set (server default 0 applies)."""
    bp = FakeBlueprint()
    apply_preset(bp, "HesaiPandar128E4X", scan_timing="instant", udp_publish={"dest_ip": "127.0.0.1"})
    assert "rgl_udp_start_step" not in bp.attrs, (
        f"rgl_udp_start_step should not be set, got {bp.attrs.get('rgl_udp_start_step')!r}")


def test_udp_start_step_requires_instant():
    """A non-zero start_step without scan_timing 'instant' → ValueError, before any attribute is set."""
    for timing in (None, "firing", "velocity_distortion"):
        bp = FakeBlueprint()
        try:
            apply_preset(bp, "HesaiPandar128E4X", scan_timing=timing,
                         udp_publish={"dest_ip": "127.0.0.1", "start_step": 2})
        except ValueError:
            assert not bp.attrs, f"No attribute should be set, got {sorted(bp.attrs)}"
            continue
        raise AssertionError(f"Expected ValueError for start_step with scan_timing={timing!r}")


# ---------------------------------------------------------------------------
# Main runner
# ---------------------------------------------------------------------------

def main():
    tests = [
        test_default_hesai_sets_start_angle,
        test_default_non_hesai_no_angle_no_warning,
        test_explicit_false_hesai_no_angle,
        test_explicit_true_non_hesai_warns,
        test_explicit_true_hesai_sets_start_angle,
        test_explicit_false_non_hesai_nothing,
        test_scan_timing_default_leaves_attribute_unset,
        test_scan_timing_values_are_passed_through,
        test_scan_timing_rejects_unknown_value,
        test_udp_start_step_sets_attribute_with_instant,
        test_udp_start_step_default_leaves_attribute_unset,
        test_udp_start_step_requires_instant,
    ]
    failures = []
    for fn in tests:
        name = fn.__name__
        try:
            fn()
            print(f"  PASS: {name}")
        except AssertionError as exc:
            failures.append(f"{name}: {exc}")
            print(f"  FAIL: {name}: {exc}")
        except Exception as exc:
            failures.append(f"{name}: unexpected error: {exc}")
            print(f"  ERROR: {name}: {exc}")

    print("\n" + "=" * 60)
    if failures:
        print(f"FAILED ({len(failures)}):")
        for f in failures:
            print(f"  - {f}")
        sys.exit(1)
    else:
        print(f"PASSED ({len(tests)} tests)")
        sys.exit(0)


if __name__ == "__main__":
    main()
