# SPDX-License-Identifier: MulanPSL-2.0
"""Shared fixtures: a manual clock and a simulator-backed i10H configuration."""

from __future__ import annotations

from aubo_arm.settings import Settings

# Joints measured on an aubo_i10H (subtype B0) with zero TCP offset.
CELL_JOINTS = [-1.5100662, 0.2243520, 2.3012281, 0.5044755, 1.5703981, -1.2273453]
# The controller-reported TCP at those joints.
CELL_TCP = [-0.1705413, -0.4942979, 0.4075662, -3.1412470, -0.0004589, 1.2895294]


class Clock:
    """Monotonic clock that only moves when a test advances it."""

    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def config(**overrides):
    """A valid simulator configuration with motion enabled."""
    cfg = {
        "transport": "sim",
        "expected_model": "aubo_i10H",
        "joint_names": ["shoulder_joint", "upperArm_joint", "foreArm_joint",
                        "wrist1_joint", "wrist2_joint", "wrist3_joint"],
        "workspace": {"min": [-0.7, -0.8, 0.05], "max": [0.2, 0.0, 0.7]},
        "motion_enabled": True,
        "linear_speed_m_s": 0.05,
        "sim": {"initial_joints": CELL_JOINTS},
        "max_sample_age_s": 5.0,
    }
    cfg.update(overrides)
    return cfg


def settings(**overrides):
    return Settings.parse(config(**overrides))
