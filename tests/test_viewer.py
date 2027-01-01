"""Development resources and the self-contained release viewer."""
import json
import unittest
from http.server import HTTPServer
from threading import Thread
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import urlopen

import build_viewer
import dev


@patch.object(dev.ViewerHandler, 'log_message', lambda *args: None)
class ViewerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        server = HTTPServer(('127.0.0.1', 0), dev.ViewerHandler)
        cls.addClassCleanup(server.server_close)
        Thread(target=server.serve_forever, daemon=True).start()
        cls.addClassCleanup(server.shutdown)
        cls.url = f'http://127.0.0.1:{server.server_port}'

    def get(self, path):
        with urlopen(self.url + path, timeout=5) as response:
            return response.headers.get_content_type(), response.read()

    def test_source_page_serves_shared_files_in_order(self):
        kind, body = self.get('/')
        self.assertEqual(kind, 'text/html')
        html = body.decode()
        self.assertIn("connect-src 'self'", html)
        self.assertIn(f'href="/{build_viewer.STYLE}"', html)
        self.assertNotIn('const LIBRARY=', html)
        previous = html.index('src="/library.js"')
        for script in build_viewer.SCRIPTS:
            position = html.index(f'src="/{script}"')
            self.assertGreater(position, previous)
            previous = position
        for path in (*build_viewer.SCRIPTS, build_viewer.STYLE, 'runtime/render.js', 'examples/index.json'):
            self.assertEqual(self.get('/' + path)[1], (build_viewer.ROOT / path).read_bytes())

    def test_catalog_and_individual_motions(self):
        kind, script = self.get('/library.js')
        self.assertEqual(kind, 'text/javascript')
        library = json.loads(script.removeprefix(b'const LIBRARY=').removesuffix(b';'))
        self.assertEqual(library['entries'], build_viewer.examples())
        for entry in library['entries']:
            for path in (entry['path'], *entry.get('turns', {}).values()):
                with self.subTest(path=path):
                    kind, body = self.get('/' + path)
                    self.assertEqual(kind, 'application/json')
                    self.assertEqual(body, (build_viewer.ROOT / path).read_bytes())

    def test_private_files_and_directory_listings_are_unavailable(self):
        for path in ('/.git/config', '/.env', '/local/take.json', '/Start.html',
                     '/index.html', '/dist/index.html', '/viewer/', '/examples/',
                     '/examples/../rig.json', '/viewer/%2e%2e/motion.py'):
            with self.subTest(path=path):
                with self.assertRaises(HTTPError) as error:
                    self.get(path)
                self.assertEqual(error.exception.code, 404)

    def test_offline_page_includes_tracks_and_turns(self):
        walk = next(e for e in build_viewer.examples() if e['id'] == 'walk')
        with patch.object(build_viewer, 'examples', return_value=[walk]):
            data = build_viewer.library(standalone=True)
        entry = data['entries'][0]
        self.assertIn('poses', entry['track'])
        self.assertEqual(set(entry['turnTracks']), {'left', 'right'})
        self.assertEqual(data['agreementId'], build_viewer.library(standalone=False)['agreementId'])
        html = build_viewer.standalone_page(data)
        self.assertIn("connect-src 'none'", html)
        self.assertNotIn('<script src=', html)
        self.assertNotIn('rel="stylesheet"', html)
        self.assertIn('<script>const LIBRARY=', html)
        self.assertIn(build_viewer.text(build_viewer.STYLE), html)
        for script in build_viewer.SCRIPTS:
            self.assertIn(build_viewer.text(script), html)
