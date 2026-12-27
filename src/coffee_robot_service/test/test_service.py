"""Tests of the coffee workflow without a robot. Time is simulated, so they take a second."""
import json
import threading
import urllib.error
import urllib.request
from pathlib import Path

import pytest

from coffee_robot_service.store import Store
from coffee_robot_service.web import make_server
from coffee_robot_service.worker import Worker

SETTINGS = {'cups': 2, 'loading_reminder': 120, 'loading_timeout': 600,
            'pickup_reminder': 120, 'pickup_timeout': 300, 'blocked_wait': 60}


class World:
    """A pretend office: driving is instant, and things happen at planned moments."""

    def __init__(self, path):
        self.store = Store(path)
        self.now, self.trips, self.blocked, self.plans = 0.0, [], set(), []
        self.worker = Worker(self.store, self.drive, SETTINGS, self.wait, lambda: self.now)

    def drive(self, place):
        self.trips.append(place)
        return 'BLOCKED' if place in self.blocked else None

    def wait(self, seconds):
        self.now += seconds
        assert self.now < 5000, 'the worker is stuck'
        for plan in list(self.plans):
            if plan():
                self.plans.remove(plan)

    def when(self, order, state, new_state, after=0.0):
        """As soon as the order is in this state (plus a delay), somebody presses a button."""
        since = []

        def plan():
            if self.store.get(order['id'])['state'] != state:
                return False
            since.append(self.now)
            return (self.now - since[0] >= after
                    and self.store.move(order['id'], new_state, 'button'))
        self.plans.append(plan)

    def state(self, order):
        return self.store.get(order['id'])['state']


@pytest.fixture
def world(tmp_path):
    return World(tmp_path / 'orders.db')


def order_and_load(world, place='cabin_a'):
    order = world.store.add('Asha', 'Coffee', place)
    world.when(order, 'LOADING', 'ON_THE_WAY')
    return order


def test_normal_delivery(world):
    order = order_and_load(world)
    world.when(order, 'ARRIVED', 'DONE', after=20)
    world.worker.step()
    world.worker.step()
    assert world.state(order) == 'DONE'
    assert world.trips == ['kitchen', 'cabin_a', 'dock']


def test_two_cups_to_two_places_in_one_trip(world):
    first, second = order_and_load(world), order_and_load(world, 'cabin_b')
    third = world.store.add('Third', 'Tea', 'cabin_a')
    world.when(first, 'ARRIVED', 'DONE')
    world.when(second, 'ARRIVED', 'DONE')
    world.worker.step()
    assert world.trips == ['kitchen', 'cabin_a', 'cabin_b']
    assert world.state(third) == 'QUEUED'  # only two cups fit


def test_same_place_is_one_stop(world):
    for order in (order_and_load(world), order_and_load(world)):
        world.when(order, 'ARRIVED', 'DONE')
    world.worker.step()
    assert world.trips == ['kitchen', 'cabin_a']


def test_nobody_comes(world):
    order = order_and_load(world)
    messages = []
    world.plans.append(lambda: messages.append(world.store.get(order['id'])['message']))
    world.worker.step()
    assert any('Reminder' in m for m in messages)
    assert world.state(order) == 'RETURNED'
    assert world.trips == ['kitchen', 'cabin_a', 'kitchen']


def test_room_is_blocked(world):
    order = order_and_load(world)
    world.blocked.add('cabin_a')
    world.worker.step()
    assert world.trips == ['kitchen', 'cabin_a', 'cabin_a', 'kitchen']
    assert world.state(order) == 'RETURNED'


def test_help_button_makes_it_try_again_at_once(world):
    order = order_and_load(world)
    world.when(order, 'ARRIVED', 'DONE')
    world.blocked.add('cabin_a')

    def somebody_helps():
        if world.worker.needs_help:
            world.blocked.clear()
            world.worker.way_is_clear = True
            return True
    world.plans.append(somebody_helps)
    world.worker.step()
    assert world.state(order) == 'DONE'
    assert world.now < 30


def test_kitchen_blocked_keeps_the_order(world):
    order = order_and_load(world)
    world.blocked.add('kitchen')
    world.worker.step()
    assert world.state(order) == 'QUEUED'


def test_kitchen_never_loads(world):
    order = world.store.add('Asha', 'Coffee', 'cabin_a')
    world.worker.step()
    assert world.state(order) == 'CANCELLED'
    assert world.trips == ['kitchen']


def test_cancel_while_the_kitchen_works(world):
    order = world.store.add('Asha', 'Coffee', 'cabin_a')
    world.when(order, 'LOADING', 'CANCELLED')
    world.worker.step()
    assert world.trips == ['kitchen']


def test_restart_with_a_cup_on_board(world, tmp_path):
    loaded = world.store.add('Asha', 'Coffee', 'cabin_a')
    world.store.move(loaded['id'], 'LOADING', '')
    world.store.move(loaded['id'], 'ON_THE_WAY', '')
    in_kitchen = world.store.add('Ben', 'Tea', 'cabin_b')
    world.store.move(in_kitchen['id'], 'LOADING', '')

    again = World(tmp_path / 'orders.db')  # the program starts anew with the same file
    again.when(loaded, 'ARRIVED', 'DONE')
    again.worker.recover()
    assert again.trips == ['cabin_a']  # it does not fetch the cup a second time
    assert again.state(loaded) == 'DONE'
    assert again.state(in_kitchen) == 'QUEUED'


def test_a_late_button_press_changes_nothing(world):
    order = world.store.add('Asha', 'Coffee', 'cabin_a')
    assert not world.store.move(order['id'], 'DONE', '')
    assert world.store.move(order['id'], 'CANCELLED', '')
    assert not world.store.move(order['id'], 'LOADING', '')


def test_web(world):
    folder = Path(__file__).resolve().parent.parent / 'web'
    server = make_server('127.0.0.1', 0, folder, world.store, world.worker,
                         lambda: ['cabin_a'], ['Coffee'])
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def call(path, data=None, headers={'X-Coffee': '1'}):
        body = None if data is None else json.dumps(data).encode()
        request = urllib.request.Request(
            f'http://127.0.0.1:{server.server_port}{path}', body, headers)
        try:
            with urllib.request.urlopen(request) as reply:
                return reply.status, reply.read()
        except urllib.error.HTTPError as error:
            return error.code, error.read()

    good = {'name': 'Asha', 'drink': 'Coffee', 'place': 'cabin_a'}
    try:
        assert b'Office coffee' in call('/')[1]
        assert b'Kitchen' in call('/kitchen')[1]
        code, body = call('/api/orders', good)
        assert code == 201 and json.loads(body)['state'] == 'QUEUED'
        assert call('/api/orders', {**good, 'place': 'kitchen'})[0] == 400
        assert call('/api/orders', {**good, 'name': '  '})[0] == 400
        assert call('/api/orders', ['nonsense'])[0] == 400
        assert call('/api/orders', good, headers={})[0] == 403  # not from our page
        assert call('/api/orders/1/taken', {})[0] == 409        # it has not arrived yet
        assert call('/api/orders/1/cancel', {})[0] == 200
        assert call('/api/orders/99')[0] == 404
        assert call('/../config/service.yaml')[0] == 404
    finally:
        server.shutdown()
