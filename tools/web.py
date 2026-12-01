"""
Web page for the board tester: the same test sequence as board_test.py, driven from a browser on another computer
of the local network.

    python tools/web.py --elf <firmware.elf> --host 192.168.1.153 [--port 8080]
    python tools/web.py --fake            # simulated boards, no probe (try the page)

Then open http://<host>:<port>/ in a browser. Python standard library only (no package to install).

One test thread owns the ST-Link and runs the sequence; the page shows its questions and posts the answers. If
the browser is closed, the test waits: there is never a default answer.

No password: listen on the local network address only (--host), never on a public network. The first start may
show a Windows firewall pop-up: allow "Private networks" only.
"""
import argparse
import csv
import json
import os
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import board_test  # noqa: E402
from operator_io import WebOperator  # noqa: E402

PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web_page.html")
HISTORY_ROWS = 500       # last rows sent to the page (grouped by board there)
HISTORY_COLUMNS = ["date", "mark", "chip", "protection", "diode", "led", "charger", "break", "uart", "vbus",
                   "button", "latch", "buzzer", "hall_l", "hall_r", "latch_off", "gates_r", "gates_l", "brk_pins",
                   "brk_off", "sw_r", "sw_l", "pair_r", "pair_l", "ol_r", "ol_l", "foc_r", "foc_l", "result", "note"]


def make_handler(op, args):
    expected_host = f"{args.host}:{args.port}"

    class Handler(BaseHTTPRequestHandler):

        def log_message(self, fmt, *a):  # no line per request (the page polls twice a second)
            pass

        def send(self, code, body, content_type="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def trusted(self):
            """Rejects requests that do not come from this page: another site open in the browser (Origin), or a
            DNS name pointing to this PC (Host, DNS rebinding). Not a password: anyone on the LAN can open the page."""
            host = self.headers.get("Host", "")
            origin = self.headers.get("Origin")
            return host == expected_host and (origin is None or origin == f"http://{expected_host}")

        def do_GET(self):
            if not self.trusted():
                self.send(403, {"error": "forbidden"})
                return
            url = urlparse(self.path)
            if url.path == "/":
                with open(PAGE, "rb") as f:
                    self.send(200, f.read(), "text/html; charset=utf-8")
            elif url.path == "/state":
                try:
                    since = int(parse_qs(url.query).get("since", ["0"])[0])
                except ValueError:
                    since = 0
                state = op.state(since)
                state["fake"] = args.fake
                self.send(200, state)
            elif url.path == "/history":
                self.send(200, {"columns": HISTORY_COLUMNS, "rows": read_history(args.csv)})
            else:
                self.send(404, {"error": "not found"})

        def do_POST(self):
            if urlparse(self.path).path != "/answer":
                self.send(404, {"error": "not found"})
                return
            # JSON only: a cross-site form or text/plain post (no CORS preflight) cannot answer a question
            if not self.trusted() or self.headers.get("Content-Type", "").split(";")[0] != "application/json":
                self.send(403, {"error": "forbidden"})
                return
            try:
                length = int(self.headers.get("Content-Length", 0))
                if not 0 < length <= 10000:
                    raise ValueError("bad length")
                body = json.loads(self.rfile.read(length))
                ok = op.answer(int(body["id"]), str(body["value"])[:500])
            except (ValueError, KeyError, TypeError):
                ok = False
            self.send(200 if ok else 409, {"ok": ok})

    return Handler


def read_history(path):
    """Last rows of the results file, newest first."""
    if not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        rows = list(csv.DictReader(f))
    return [{c: r.get(c, "") for c in HISTORY_COLUMNS} for r in reversed(rows[-HISTORY_ROWS:])]


def test_thread(op, args):
    try:
        board_test.run(op, args)
    except Exception as e:  # e.g. the probe was unplugged: shown on the page, restart the server
        op.status(f"STOPPED, restart the server: {e}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    board_test.add_arguments(p)
    p.add_argument("--host", default="127.0.0.1",
                   help="address to listen on: this PC's local network address (default: this PC only)")
    p.add_argument("--port", type=int, default=8080)
    args = p.parse_args()
    board_test.setup(p, args)

    op = WebOperator()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(op, args))
    server.daemon_threads = True
    threading.Thread(target=test_thread, args=(op, args), daemon=True).start()
    print(f"Board tester page: http://{args.host}:{args.port}/" + ("  (simulated boards)" if args.fake else ""))
    print("Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
