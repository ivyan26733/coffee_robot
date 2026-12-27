"""Follows people from picture to picture, to know where and how fast they walk."""
import numpy as np


class Person:
    """A "Kalman filter": predict where the person is now, then correct with what we see."""

    def __init__(self, number, position, now):
        self.number = number
        self.state = np.array([*position, 0.0, 0.0])      # x, y, speed in x, speed in y
        self.doubt = np.diag([0.1, 0.1, 1.0, 1.0])        # how unsure we are about each
        self.updated = self.last_seen = now
        self.times_seen = 1

    @property
    def position(self):
        return self.state[:2]

    @property
    def velocity(self):
        return self.state[2:]

    def predict(self, now):
        dt = max(now - self.updated, 0.0)
        self.updated = now
        move = np.eye(4)
        move[0, 2] = move[1, 3] = dt
        self.state = move @ self.state
        # People can change speed by about 1 m/s every second
        push = np.vstack([np.eye(2) * dt ** 2 / 2, np.eye(2) * dt])
        self.doubt = move @ self.doubt @ move.T + push @ push.T

    def correct(self, position, now):
        noise = np.eye(2) * 0.12 ** 2                     # we see a position to about 12 cm
        gain = self.doubt[:, :2] @ np.linalg.inv(self.doubt[:2, :2] + noise)
        self.state = self.state + gain @ (np.asarray(position) - self.state[:2])
        self.doubt = self.doubt - gain @ self.doubt[:2]
        self.last_seen = now
        self.times_seen += 1


class Tracker:
    REACH = 0.9    # metres: a new position further away than this is another person
    FORGET = 1.5   # seconds without seeing somebody who should be in the picture
    REMEMBER = 12.0  # ... and somebody beside us, where the camera cannot see. Passing a
                     # person slowly takes about 10 seconds.

    def __init__(self):
        self.people = []
        self.next_number = 1

    def update(self, positions, now, in_view=lambda position: True):
        """positions: where people were seen just now, on fixed ground coordinates.

        in_view tells whether the camera could see somebody at a position. While we pass a
        person, they leave the picture but are still there.
        """
        for person in self.people:
            person.predict(now)
        left = list(positions)
        # Join the closest pairs first
        pairs = sorted((float(np.hypot(*(person.position - p))), i, j)
                       for i, person in enumerate(self.people) for j, p in enumerate(left))
        used_people, used_positions = set(), set()
        for distance, i, j in pairs:
            if distance < self.REACH and i not in used_people and j not in used_positions:
                self.people[i].correct(left[j], now)
                used_people.add(i)
                used_positions.add(j)
        for j, position in enumerate(left):
            if j not in used_positions:
                self.people.append(Person(self.next_number, position, now))
                self.next_number += 1
        self.people = [p for p in self.people if now - p.last_seen
                       < (self.FORGET if in_view(p.position) else self.REMEMBER)]
        return self.sure()

    def sure(self):
        """Only people seen at least twice. This ignores single mistakes of the AI."""
        return [p for p in self.people if p.times_seen >= 2]
