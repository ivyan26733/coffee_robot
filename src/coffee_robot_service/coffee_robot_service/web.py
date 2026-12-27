"""The web server: shows the pages and turns button presses into order steps.

It uses only Python's built-in server, like a very small Spring Boot controller. That is fine
for a prototype on the office network. It has no login, so never open it to the internet.
"""
import json
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGES = {'/': 'order.html', '/kitchen': 'kitchen.html', '/style.css': 'style.css'}


def make_server(host, port, folder, store, worker, places, drinks):
    """places is a function, so that newly added places appear without a restart."""

    class Handler(BaseHTTPRequestHandler):
        def reply(self, data, code=200):
            self.send(json.dumps(data).encode(), 'application/json', code)

        def send(self, body, kind, code=200):
            self.send_response(code)
            self.send_header('Content-Type', f'{kind}; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in PAGES:
                kind = 'text/css' if self.path.endswith('.css') else 'text/html'
                self.send((folder / PAGES[self.path]).read_bytes(), kind)
            elif self.path == '/api/menu':
                self.reply({'places': places(), 'drinks': drinks})
            elif self.path == '/api/status':
                self.reply({'robot': worker.status, 'needs_help': worker.needs_help,
                            'orders': store.recent()})
            elif match := re.fullmatch(r'/api/orders/(\d+)', self.path):
                order = store.get(int(match[1]))
                self.reply({'robot': worker.status, 'order': order} if order
                           else {'error': 'No such order'}, 200 if order else 404)
            else:
                self.reply({'error': 'Not found'}, 404)

        def do_POST(self):
            # Browsers send this header only from our own pages. Without the check, another
            # website open in the same browser could press our buttons.
            if self.headers.get('X-Coffee') != '1':
                return self.reply({'error': 'Not allowed'}, 403)
            if self.path == '/api/orders':
                return self.new_order()
            if self.path == '/api/clear':
                worker.way_is_clear = True
                return self.reply({'ok': True})
            match = re.fullmatch(r'/api/orders/(\d+)/(loaded|taken|cancel)', self.path)
            if not match:
                return self.reply({'error': 'Not found'}, 404)
            state, message = {
                'loaded': ('ON_THE_WAY', 'Your drink is on its way'),
                'taken': ('DONE', 'Enjoy your drink!'),
                'cancel': ('CANCELLED', 'The order was cancelled')}[match[2]]
            if store.move(int(match[1]), state, message):
                self.reply(store.get(int(match[1])))
            else:
                self.reply({'error': 'That is not possible any more'}, 409)

        def new_order(self):
            try:
                length = int(self.headers.get('Content-Length', 0))
                data = json.loads(self.rfile.read(min(length, 10000)))
                name = str(data['name']).strip()[:40]
                drink, place = data['drink'], data['place']
            except (ValueError, KeyError, TypeError):
                return self.reply({'error': 'The order is not complete'}, 400)
            if not name or drink not in drinks or place not in places():
                return self.reply({'error': 'Please give a name, a drink and a place'}, 400)
            self.reply(store.add(name, drink, place), 201)

        def log_message(self, *args):
            pass  # do not print a line for every request

    return ThreadingHTTPServer((host, port), Handler)
