"""One local static file server for the site tools (site_smoke.py, site_budget.py, benchmarks/widget_perf.py).

    from static_server import serve
    server, base_url = serve(Path("site"))            # http://127.0.0.1:<free port>/
    server, base_url = serve(Path("site"), gzip=True)  # text files gzipped, the way GitHub Pages sends them
    ...
    server.shutdown()

The server runs in a background thread and never writes to stdout. Its listen backlog is large because a page
asks for a dozen assets at once; the default backlog of 5 resets some of those connections
(net::ERR_CONNECTION_RESET), which would look like flaky failures.
"""

import functools
import gzip as gzip_module
import http.server
import re
import socketserver
import threading
from pathlib import Path

# What GitHub Pages compresses. Meshes (.stl/.dae), images and video are sent as they are.
GZIP_TYPES = re.compile(r"^(text/|application/(javascript|json|xml)|image/svg)")


class _Handler(http.server.SimpleHTTPRequestHandler):
    gzip = False

    def log_message(self, *args):
        pass

    def send_head(self):
        if not self.gzip or "gzip" not in self.headers.get("Accept-Encoding", ""):
            return super().send_head()
        path = Path(self.translate_path(self.path))
        if path.is_dir():
            if not self.path.split("?")[0].endswith("/"):
                return super().send_head()  # the base class redirects /dir to /dir/
            path = path / "index.html"
        ctype = self.guess_type(str(path))
        if not (path.is_file() and GZIP_TYPES.match(ctype)):
            return super().send_head()
        body = gzip_module.compress(path.read_bytes(), compresslevel=6, mtime=0)
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        return _Body(body)


class _Body:
    """The file-like object send_head returns: SimpleHTTPRequestHandler copies it to the socket."""

    def __init__(self, data: bytes):
        self.data = data

    def read(self, *_):
        data, self.data = self.data, b""
        return data

    def close(self):
        pass


class _Server(socketserver.ThreadingTCPServer):
    request_queue_size = 128
    daemon_threads = True
    allow_reuse_address = True


def serve(directory: Path, gzip: bool = False):
    """Serve `directory` on a free localhost port in a background thread; return (server, base URL ending in /)."""
    handler = functools.partial(type("Handler", (_Handler,), {"gzip": gzip}), directory=str(directory))
    server = _Server(("127.0.0.1", 0), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f"http://127.0.0.1:{server.server_address[1]}/"
