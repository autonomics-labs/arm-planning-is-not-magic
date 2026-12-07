"""Checks for exercises/ch01_configuration_space.py"""

import numpy as np

from exercises import load

ex = load("01")


def test_tip_inside_the_circle_collides():
    # Arm stretched along +x: the tip is at (2, 0).
    assert ex.arm_hits_circle(0.0, 0.0, center=[2.0, 0.0], radius=0.1), \
        "The tip is inside the circle, so this configuration must collide."


def test_far_away_circle_is_free():
    assert not ex.arm_hits_circle(0.0, 0.0, center=[0.0, 3.0], radius=0.5), \
        "Nothing of the arm is near (0, 3): this configuration should be free."


def test_a_link_crossing_the_circle_collides_even_if_the_tip_is_clear():
    # Link 1 passes right through (0.5, 0); the elbow bends link 2 up, away from it.
    assert ex.arm_hits_circle(0.0, np.pi / 2, center=[0.5, 0.0], radius=0.1), (
        "The tip is at (1, 1), far from the circle, but link 1 goes straight through it. "
        "Check BOTH links, not just the tip: that is what makes C-obstacles big."
    )


def test_the_second_link_counts_too():
    # Link 2 points down from the elbow at (1, 0) and passes (1, -0.5).
    assert ex.arm_hits_circle(0.0, -np.pi / 2, center=[1.0, -0.5], radius=0.1), \
        "Link 2 (elbow -> tip) passes through the circle. Did you check the second link?"


def test_touching_counts_as_collision():
    assert ex.arm_hits_circle(0.0, 0.0, center=[1.0, 0.3], radius=0.3), \
        "The circle exactly touches link 1 (distance == radius). Use <=, not <."


def test_agrees_with_dense_sampling_on_a_grid():
    rng = np.random.default_rng(1)
    center, radius = np.array([0.8, 0.9]), 0.35
    for theta1, theta2 in rng.uniform(-np.pi, np.pi, size=(200, 2)):
        elbow = np.array([np.cos(theta1), np.sin(theta1)])
        tip = elbow + np.array([np.cos(theta1 + theta2), np.sin(theta1 + theta2)])
        s = np.linspace(0, 1, 400)[:, None]
        points = np.vstack([s * elbow, elbow + s * (tip - elbow)])
        sampled = bool(np.min(np.linalg.norm(points - center, axis=1)) <= radius)
        if sampled:  # a sampled hit is a real hit
            assert ex.arm_hits_circle(theta1, theta2, center, radius), \
                f"(theta1, theta2) = ({theta1:.2f}, {theta2:.2f}) touches the circle but you said free."
