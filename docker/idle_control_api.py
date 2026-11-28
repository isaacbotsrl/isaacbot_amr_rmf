#!/usr/bin/env python3
# Copyright 2026 IsaacBot
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The isaacbot control API while RMF idles (run_rmf.sh: every robot is the delivery portal's).

The fleet adapter that normally serves http://<host>:8030 is not running then, so the dashboard
would only see "Failed to fetch". This answers in its place, on the same port and with the same
open CORS, so the dashboard can say why:

    GET  /api/robots   200 {"robots": [], "idle": "<reason>"}
    POST anything      409 {"ok": false, "message": "<reason>"}

    idle_control_api.py [port]     default $RMF_CONTROL_API_PORT, else 8030
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import sys

REASON = ('RMF is idle: every robot is commanded by the delivery portal. Hand one back to RMF '
          'on the sites page (Commanded by) to control it here.')


class Handler(BaseHTTPRequestHandler):

    def log_message(self, fmt, *args):  # noqa: D102 quiet: run_rmf.sh logs the idle state
        pass

    def do_OPTIONS(self):  # noqa: N802
        self._send(204, None)

    def do_GET(self):  # noqa: N802
        if self.path.split('?')[0] != '/api/robots':
            return self._send(404, {'error': 'not found'})
        self._send(200, {'robots': [], 'idle': REASON})

    def do_POST(self):  # noqa: N802
        self._send(409, {'ok': False, 'message': REASON})

    def _send(self, code: int, body) -> None:
        data = b'' if body is None else json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        if body is not None:
            self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def main(argv) -> int:
    port = int(argv[0]) if argv else int(os.environ.get('RMF_CONTROL_API_PORT', '8030'))
    ThreadingHTTPServer(('0.0.0.0', port), Handler).serve_forever()
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
