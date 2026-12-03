#!/usr/bin/env python3
"""Standalone HTTP server for the Jugglebot GUI.

Serves static files from this directory on all interfaces and the
``/api/replay/`` rosbag-replay routes (replay/api.py), plus ``GET /api/records``
(the records ledger, IDEA-3: ``to_json`` of the robot's runtime copy
``temp/runtime/records.md`` when present, else the tracked ``docs/records.md``
-- Phase C8, ``jugglebot/runtime_paths.py`` -- parsed by
``ros_ws/src/jugglebot/jugglebot/records.py``; both modules are loaded BY
PATH, so the ROS package is never imported). Pure stdlib, no ROS2 -
start once and leave running. The browser reads recordings over HTTP Range; the
overview pass runs in a niced subprocess under the venv interpreter
(``--worker-python``); the server itself needs nothing.

Usage:
    python3 gui_server.py [--port 8081] [--rosbags-dir DIR] [--overview-dir DIR]
                          [--records-path FILE] [--imu-capture-dir DIR]
"""
from __future__ import annotations

import argparse
import importlib.util
import http.server
import json
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

import imu_api  # noqa: E402
from replay.api import ReplayBackend  # noqa: E402

RECORDS_ROUTE = "/api/records"
_PKG_DIR = os.path.join(_HERE, "..", "src", "jugglebot", "jugglebot")
_RECORDS_MODULE = os.path.join(_PKG_DIR, "records.py")
_RUNTIME_PATHS_MODULE = os.path.join(_PKG_DIR, "runtime_paths.py")
_REPO = os.path.join(_HERE, "..", "..")


def _load_module_by_path(name, path):
    """A ``jugglebot/`` module by file path (stdlib only, no package import).
    Registered in sys.modules before exec: dataclasses resolve their module."""
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _load_records_module():
    return _load_module_by_path("jugglebot_records", _RECORDS_MODULE)


records = _load_records_module()
_records_mtime = os.path.getmtime(_RECORDS_MODULE)


def current_records():
    """The records parser, re-executed whenever records.py changes on disk.

    BUG-177: this process loads records.py BY PATH once and lives for days; the
    Sitting of 2026-12-02 ran against a Nov 23 copy that predated the
    ``columns_rotating`` Pattern, so the (current) ledger failed to parse as
    "scores for unknown Pattern" and /api/records answered 500 for the whole
    Sitting: no records, no total drop count. A parser edit is live on the next
    request, with no restart."""
    global records, _records_mtime
    try:
        mtime = os.path.getmtime(_RECORDS_MODULE)
    except OSError:
        return records
    if mtime != _records_mtime:
        _records_mtime = mtime           # one try per edit, not per request
        old = sys.modules.get("jugglebot_records")
        try:
            records = _load_records_module()
        except Exception:                # a half-written file: keep the old
            if old is not None:
                sys.modules["jugglebot_records"] = old
    return records


runtime_paths = _load_module_by_path("jugglebot_runtime_paths", _RUNTIME_PATHS_MODULE)


def records_payload(path):
    """(status, JSON body) for GET /api/records. A missing ledger is the
    empty one (every heading, no record); a malformed one is a 500 with the
    parse error, never a guess."""
    rec = current_records()
    try:
        return 200, rec.to_json(rec.load(path))
    except rec.RecordsFormatError as exc:
        return 500, {"error": "malformed records file: {}".format(exc)}
    except OSError as exc:
        return 500, {"error": "cannot read records file: {}".format(exc)}


class CORSHandler(http.server.SimpleHTTPRequestHandler):
    """SimpleHTTPRequestHandler with CORS, correct MIME types and the replay API."""

    backend = None  # set per server in make_server
    records_path = None  # set per server in make_server
    #: True when ``records_path`` is the default (tracked) ledger: then the
    #: robot's runtime copy is served when it exists (read per request, so a
    #: Sitting's first write shows without a restart).
    records_runtime_first = False
    imu_capture_dir = None  # set per server in make_server
    imu_mount_path = None   # the Platform IMU mount calibration file (None: the repo's)
    _replay_headers_sent = False

    def end_headers(self):
        if not self._replay_headers_sent:  # the API adds these itself
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def do_GET(self):
        if self.path.split("?", 1)[0] == RECORDS_ROUTE and self.records_path:
            self._records()
            return
        if self.path.startswith("/api/imu/") and self.imu_capture_dir:
            self._imu()
            return
        if self.backend is not None and self.backend.handle("GET", self.path, self):
            return
        super().do_GET()

    def _imu(self):
        res = imu_api.handle(self.path, self.imu_capture_dir, self.imu_mount_path)
        if res is None:
            self.send_error(404)
            return
        status, ctype, body = res
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()  # adds Cache-Control: no-cache + CORS
        self.wfile.write(body)

    def _records(self):
        path = self.records_path
        if self.records_runtime_first:
            path = runtime_paths.readable_records_path(_REPO)
        status, payload = records_payload(path)
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()  # adds Cache-Control: no-cache + CORS
        self.wfile.write(body)

    def do_HEAD(self):
        if self.backend is not None and self.backend.handle("HEAD", self.path, self):
            return
        super().do_HEAD()

    def do_POST(self):
        if self.backend is not None and self.backend.handle("POST", self.path, self):
            return
        self.send_error(404)

    def guess_type(self, path):
        # Ensure .js files are served as ES modules
        if path.endswith(".js"):
            return "application/javascript"
        if path.endswith(".mjs"):
            return "application/javascript"
        return super().guess_type(path)


class ReusableHTTPServer(http.server.ThreadingHTTPServer):
    """Threaded server with SO_REUSEADDR (no 'Address already in use')."""
    allow_reuse_address = True
    daemon_threads = True


def build_parser():
    parser = argparse.ArgumentParser(description="Jugglebot GUI server")
    parser.add_argument("--port", type=int, default=8081, help="Port to serve on")
    parser.add_argument("--rosbags-dir", default="~/Desktop/rosbags")
    parser.add_argument("--overview-dir",
                        default=os.path.join(_HERE, "..", "..", "temp", "replay_overview"))
    parser.add_argument("--worker-python", default="~/Desktop/PDJ_venv/venv/bin/python")
    parser.add_argument("--records-path",
                        default=os.path.join(_HERE, "..", "..", "docs", "records.md"),
                        help="the records ledger served at " + RECORDS_ROUTE
                        + " (the default serves the robot's runtime copy "
                        "temp/runtime/records.md when it exists)")
    parser.add_argument("--imu-capture-dir",
                        default=os.path.join(_HERE, "..", "..", "temp", "imu_capture"),
                        help="Platform IMU captures (.npz + .json) served at /api/imu/")
    parser.add_argument("--imu-mount", default=None,
                        help="Platform IMU mount calibration (default config/platform_imu_mount.json); "
                        "when present /api/imu/captures/<stem>/data serves the Platform frame")
    return parser


def make_server(args):
    """Build (server, backend). ``args`` may carry optional ``host`` and
    ``worker_module`` attributes (tests)."""
    backend = ReplayBackend(
        rosbags_root=os.path.abspath(os.path.expanduser(args.rosbags_dir)),
        overview_dir=os.path.abspath(os.path.expanduser(args.overview_dir)),
        worker_python=os.path.expanduser(args.worker_python),
        gui_dir=getattr(args, "gui_dir", None) or _HERE,
        worker_module=getattr(args, "worker_module", "replay.overview"))

    class Handler(CORSHandler):
        pass

    Handler.backend = backend
    default_records = os.path.abspath(build_parser().get_default("records_path"))
    Handler.records_path = os.path.abspath(os.path.expanduser(
        getattr(args, "records_path", None) or default_records))
    # Runtime-first only for the default ledger: an explicit --records-path
    # is served exactly as given (the tests, a hand-picked file).
    Handler.records_runtime_first = Handler.records_path == default_records
    Handler.imu_capture_dir = os.path.abspath(os.path.expanduser(
        getattr(args, "imu_capture_dir", None)
        or build_parser().get_default("imu_capture_dir")))
    mount = getattr(args, "imu_mount", None)
    Handler.imu_mount_path = os.path.abspath(os.path.expanduser(mount)) if mount else None
    handler = lambda *a, **kw: Handler(*a, directory=_HERE, **kw)  # noqa: E731
    server = ReusableHTTPServer((getattr(args, "host", "0.0.0.0"), args.port), handler)
    return server, backend


def main():
    args = build_parser().parse_args()
    server, backend = make_server(args)
    print("Serving Jugglebot GUI on http://0.0.0.0:{}".format(args.port))
    print("  Directory: {}".format(_HERE))
    print("  Replay: rosbags={} overview={} worker_available={}".format(
        backend.rosbags_root, backend.overview_dir, backend.worker_available))
    print("  Records: {}".format(os.path.abspath(os.path.expanduser(args.records_path))))
    print("  Press Ctrl+C to stop")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down.")
        server.server_close()


if __name__ == "__main__":
    main()
