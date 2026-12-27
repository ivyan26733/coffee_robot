"""Keeps the orders in a small database file (SQLite), so that a restart loses nothing."""
import sqlite3
import threading
import time

# The life of an order:
#
#   QUEUED -> LOADING -> ON_THE_WAY -> ARRIVED -> DONE
#                            |            |
#                            +--> RETURNING (blocked, or nobody came) --> RETURNED
#
# CANCELLED is possible until the cup is on the robot.
WAITING = ('QUEUED', 'LOADING')                    # the cup is not on the robot yet
ON_BOARD = ('ON_THE_WAY', 'ARRIVED', 'RETURNING')  # the cup is on the robot
FINISHED = ('DONE', 'RETURNED', 'CANCELLED')

# Which step may follow which. Anything else is a mistake or a late button press.
ALLOWED = {
    'QUEUED': {'LOADING', 'CANCELLED'},
    'LOADING': {'ON_THE_WAY', 'QUEUED', 'CANCELLED'},
    'ON_THE_WAY': {'ARRIVED', 'RETURNING', 'DONE'},
    'ARRIVED': {'DONE', 'RETURNING'},
    'RETURNING': {'RETURNED', 'DONE'},
}


class Store:
    def __init__(self, path):
        # The web server and the robot run in different threads and share this connection,
        # so a lock makes sure that only one of them uses it at a time
        self.lock = threading.RLock()
        self.db = sqlite3.connect(str(path), check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        with self.lock, self.db:
            self.db.execute('''CREATE TABLE IF NOT EXISTS orders (
                id INTEGER PRIMARY KEY AUTOINCREMENT, name TEXT, drink TEXT, place TEXT,
                state TEXT, message TEXT, created REAL, changed REAL)''')

    def add(self, name, drink, place):
        now = time.time()
        with self.lock, self.db:
            cursor = self.db.execute(
                'INSERT INTO orders (name, drink, place, state, message, created, changed) '
                "VALUES (?, ?, ?, 'QUEUED', 'Your order is in the queue', ?, ?)",
                (name, drink, place, now, now))
        return self.get(cursor.lastrowid)

    def get(self, order_id):
        with self.lock:
            row = self.db.execute('SELECT * FROM orders WHERE id = ?', (order_id,)).fetchone()
        return dict(row) if row else None

    def in_state(self, *states):
        """Orders in any of these states, oldest first."""
        marks = ','.join('?' * len(states))
        with self.lock:
            rows = self.db.execute(
                f'SELECT * FROM orders WHERE state IN ({marks}) ORDER BY id', states).fetchall()
        return [dict(row) for row in rows]

    def recent(self, count=20):
        with self.lock:
            rows = self.db.execute(
                'SELECT * FROM orders ORDER BY id DESC LIMIT ?', (count,)).fetchall()
        return [dict(row) for row in rows]

    def move(self, order_id, state, message):
        """Go to the next step. Returns False if that step is not allowed from here.

        Checking and changing happen inside one lock. So if a person presses "I took it" at
        the very moment the waiting time ends, exactly one of the two wins.
        """
        with self.lock, self.db:
            order = self.get(order_id)
            if not order or state not in ALLOWED.get(order['state'], ()):
                return False
            self.db.execute('UPDATE orders SET state = ?, message = ?, changed = ? WHERE id = ?',
                            (state, message, time.time(), order_id))
            return True

    def tell(self, order_id, message):
        """Change only the message that the person sees."""
        with self.lock, self.db:
            self.db.execute('UPDATE orders SET message = ? WHERE id = ?', (message, order_id))
