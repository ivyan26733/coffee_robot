"""The steps of a coffee delivery.

This file knows nothing about ROS or the web. It gets a "drive" function and a store, so the
whole workflow can be tested in seconds without a robot (see the test folder).
"""
import time


def nice(place):
    return place.replace('_', ' ')


class Worker:
    def __init__(self, store, drive, settings, wait=time.sleep, clock=time.monotonic):
        self.store = store
        self.drive = drive          # drive(place) returns None on arrival, or the problem
        self.settings = settings
        self.wait = wait
        self.clock = clock
        self.status = 'Starting'    # shown on the web page
        self.needs_help = False     # True shows a red bar on the kitchen page
        self.way_is_clear = False   # set by the "way is clear" button
        self.place = None

    # ---- small helpers ----

    def go(self, place, doing):
        """Drive somewhere. If the way is blocked, ask for help, wait, and try once more."""
        for attempt in range(2):
            self.status, self.needs_help = doing, False
            problem = self.drive(place)
            if problem is None:
                self.place = place
                return True
            self.place = None
            self.needs_help, self.way_is_clear = True, False
            self.status = f'I need help on the way to: {nice(place)}. {problem}'
            if attempt == 0:
                end = self.clock() + self.settings['blocked_wait']
                while self.clock() < end and not self.way_is_clear:
                    self.wait(0.5)
        return False

    def go_until_there(self, place, doing):
        """For the kitchen with cups on board: never give up, keep asking for help."""
        while not self.go(place, doing):
            self.wait(1)

    # ---- the workflow ----

    def recover(self):
        """After a restart: continue where we stopped."""
        for order in self.store.in_state('LOADING'):
            self.store.move(order['id'], 'QUEUED', 'The robot restarted. You are still in line')
        # Cups that were on the robot are still there, so finish that trip first
        if self.store.in_state('ON_THE_WAY', 'ARRIVED', 'RETURNING'):
            self.deliver()

    def step(self):
        """Do one round of work. Called again and again."""
        if self.store.in_state('QUEUED'):
            if self.load():
                self.deliver()
        elif self.place != 'dock':
            if not self.go('dock', 'Going home'):
                self.wait(5)
        else:
            self.status = 'At the dock, waiting for orders'
            self.wait(0.5)

    def load(self):
        """Fetch the cups from the kitchen. Returns True if there is something to deliver."""
        if self.place != 'kitchen':
            if not self.go('kitchen', 'Going to the kitchen'):
                return False  # the orders stay in the queue
        orders = self.store.in_state('QUEUED')[:self.settings['cups']]
        for order in orders:
            self.store.move(order['id'], 'LOADING', 'The kitchen is making your drink')
        ids = [order['id'] for order in orders]
        self.status = 'In the kitchen, waiting for the cups'

        start, reminded = self.clock(), False
        while True:
            # The "loaded" button moves an order on; "cancel" takes it out
            still_waiting = [i for i in ids if self.store.get(i)['state'] == 'LOADING']
            if not still_waiting:
                break
            waited = self.clock() - start
            if waited > self.settings['loading_timeout']:
                for i in still_waiting:
                    self.store.move(i, 'CANCELLED', 'Sorry, the kitchen could not make it')
                break
            if waited > self.settings['loading_reminder'] and not reminded:
                reminded = True
                self.status = 'Reminder: please load the cups and press "Loaded"'
            self.wait(0.5)
        return bool(self.store.in_state('ON_THE_WAY'))

    def deliver(self):
        """Bring every cup on board to its person, then bring back what is left."""
        while True:
            orders = self.store.in_state('ARRIVED', 'ON_THE_WAY')
            if not orders:
                break
            # Two cups for the same place are one stop
            place = orders[0]['place']
            group = [o for o in orders if o['place'] == place]
            for order in group:
                self.store.tell(order['id'], 'Your drink is on its way')
            if self.go(place, f'Bringing coffee to {nice(place)}'):
                self.hand_over(place, group)
            else:
                for order in group:
                    self.store.move(order['id'], 'RETURNING',
                                    'Sorry, the robot could not reach you. '
                                    'Your drink is going back to the kitchen')
        if self.store.in_state('RETURNING'):
            self.go_until_there('kitchen', 'Bringing undelivered cups back to the kitchen')
            for order in self.store.in_state('RETURNING'):
                self.store.move(order['id'], 'RETURNED', 'Your drink is back in the kitchen')

    def hand_over(self, place, group):
        """Wait outside the door until everybody has taken their cup."""
        for order in group:
            self.store.move(order['id'], 'ARRIVED', 'Your drink is outside your door!')
        self.status = f'Waiting outside {nice(place)}'
        start, reminded = self.clock(), False
        while True:
            left = [o for o in group if self.store.get(o['id'])['state'] == 'ARRIVED']
            if not left:
                return
            waited = self.clock() - start
            if waited > self.settings['pickup_timeout']:
                for order in left:
                    self.store.move(order['id'], 'RETURNING',
                                    'Nobody came, so your drink is going back to the kitchen')
                return
            if waited > self.settings['pickup_reminder'] and not reminded:
                reminded = True
                for order in left:
                    self.store.tell(order['id'], 'Reminder: your drink is outside and '
                                                 'getting cold!')
            self.wait(0.5)
