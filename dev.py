"""Serve the viewer directly from source on the loopback interface."""
import argparse
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from pathlib import Path
from urllib.parse import urlsplit

from build_viewer import ROOT, SCRIPTS, STYLE, library, library_script, page

PUBLIC_DIRS = {ROOT / 'viewer', ROOT / 'runtime', ROOT / 'examples'}


def dev_page():
    scripts = '\n'.join(f'<script src="/{path}"></script>' for path in ('library.js', *SCRIPTS))
    return page(styles=f'<link rel="stylesheet" href="/{STYLE}">', scripts=scripts,
                policy="script-src 'self'; style-src 'self' 'unsafe-inline'; connect-src 'self'")


class ViewerHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args):
        super().__init__(*args, directory=ROOT)

    def send_head(self):
        path = urlsplit(self.path).path
        if path == '/':
            kind, content = 'text/html', dev_page().encode()
        elif path == '/library.js':
            kind, content = 'text/javascript', library_script(library(standalone=False)).encode()
        else:
            file = Path(self.translate_path(self.path))
            if file.is_file() and PUBLIC_DIRS.intersection(file.resolve().parents):
                return super().send_head()
            self.send_error(404)
            return None

        self.send_response(200)
        self.send_header('Content-Type', kind + '; charset=utf-8')
        self.send_header('Content-Length', str(len(content)))
        self.end_headers()
        return BytesIO(content)

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
        super().end_headers()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8000, help='HTTP port (0 selects a free port)')
    args = parser.parse_args()
    with ThreadingHTTPServer(('127.0.0.1', args.port), ViewerHandler) as server:
        print(f'Viewer at http://127.0.0.1:{server.server_port}/ (Ctrl+C to stop)', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
