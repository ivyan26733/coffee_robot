"""Decides how fast the robot may drive near people."""
import numpy as np


def describe(position, velocity):
    """What is the person doing? The robot stands at (0, 0) and looks along x."""
    if np.hypot(*velocity) < 0.3:
        return 'standing'
    towards = -np.dot(position, velocity) / (np.hypot(*position) * np.hypot(*velocity) + 1e-9)
    return 'coming closer' if towards > 0.6 else 'walking away' if towards < -0.6 else 'crossing'


def allowed_speed(people, settings):
    """people: list of (position, velocity) seen from the robot. Returns (m/s, reason)."""
    best, reason = settings['top_speed'], None
    for position, velocity in people:
        position, velocity = np.asarray(position, float), np.asarray(velocity, float)
        if position[0] < -0.3:
            continue  # behind us
        # How close will this person be to where we are, at any moment in the next seconds?
        # So somebody walking towards us counts as closer than somebody walking away.
        times = np.linspace(0, settings['look_ahead'], 9)[:, None]
        closest = np.hypot(*(position + times * velocity).T).min()
        share = (closest - settings['near']) / (settings['far'] - settings['near'])
        speed = settings['near_speed'] + np.clip(share, 0, 1) * (
            settings['top_speed'] - settings['near_speed'])
        if speed < best:
            best = float(speed)
            reason = f'person {np.hypot(*position):.1f} m away, {describe(position, velocity)}'
    return best, reason
