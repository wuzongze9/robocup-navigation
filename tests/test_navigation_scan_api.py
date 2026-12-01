"""Laser API, authentication and display-epoch rules; offline demo only."""

from pathlib import Path
import json
import re
import sys
import tempfile
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_ws" / "src" / "robocup_navigation"))

from robocup_navigation.processes import package_root
from robocup_navigation.server import ConsoleApp, ConsoleHTTPServer


class ScanApplicationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(self.temporary.name)

    def tearDown(self):
        self.app.close()
        self.temporary.cleanup()

    def wait(self, predicate, timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.01)
        self.fail('Offline application did not reach the expected state')

    def test_scan_reports_demo_points_without_enabling_motion(self):
        result = self.app.scan()
        self.assertTrue(result['demo_only'])
        self.assertTrue(result['map_tf_ok'])
        self.assertTrue(result['base_tf_ok'])
        self.assertGreater(len(result['map_points']), 0)
        self.assertEqual(len(result['map_points']), len(result['base_points']))
        self.assertEqual(result['map_id'], self.app.active_map_id)
        self.assertEqual(result['mode'], self.app.robot_mode)
        self.assertEqual(result['epoch'], self.app.scan_epoch())
        self.assertFalse(self.app.motion_enabled)
        self.assertEqual(self.app.snapshot()['scan_epoch'], self.app.scan_epoch())

    def test_epoch_changes_on_mode_map_and_initial_pose(self):
        before = self.app.scan_epoch()
        self.app.change_mode('navigation')
        self.wait(lambda: self.app.robot_mode == 'navigation')
        after_mode = self.app.scan_epoch()
        self.assertNotEqual(before, after_mode)
        self.app.command('/api/initial-pose', {'x': 1.5, 'y': 1.5, 'yaw': 0.0})
        after_pose = self.app.scan_epoch()
        self.assertNotEqual(after_mode, after_pose)
        self.app.change_mode('idle')
        self.wait(lambda: self.app.robot_mode == 'idle')
        other = self.app.store.save_grid('第二张图', self.app.backend.get_map())
        before_select = self.app.scan_epoch()
        self.app.command('/api/maps/select', {'map_id': other['id']})
        self.assertNotEqual(before_select, self.app.scan_epoch())
        self.assertEqual(self.app.scan()['map_id'], other['id'])

    def test_scan_does_not_grant_motion_or_publish_a_goal(self):
        self.app.command('/api/mode', {'mode': 'mapping'})
        self.wait(lambda: self.app.robot_mode == 'mapping')
        snapshots = [self.app.scan() for _ in range(3)]
        self.assertTrue(all(item['mode'] == 'mapping' for item in snapshots))
        self.assertFalse(self.app.motion_enabled)
        self.assertEqual(self.app.task.snapshot()['state'], 'idle')
        self.assertIsNone(self.app.snapshot()['control']['owner'])


class ScanHTTPTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.app = ConsoleApp(self.temporary.name, access_key='test-access-key')
        self.server = ConsoleHTTPServer(('127.0.0.1', 0), self.app)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = 'http://127.0.0.1:' + str(self.server.server_port)

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
        self.app.close()
        self.temporary.cleanup()

    def get(self, path, headers=None):
        request = Request(self.base + path, headers=headers or {})
        try:
            with urlopen(request, timeout=5) as response:
                return response.status, response.headers.get('Content-Type'), response.read()
        except HTTPError as error:
            return error.code, error.headers.get('Content-Type'), error.read()

    def test_scan_requires_the_lan_access_key(self):
        status, _, body = self.get('/api/scan')
        self.assertEqual(status, 401)
        self.assertTrue(json.loads(body)['requires_access_key'])
        status, _, body = self.get('/api/scan', {'X-RoboCup-Access-Key': 'test-access-key'})
        self.assertEqual(status, 200)
        self.assertTrue(json.loads(body)['demo_only'])

    def test_layer_script_is_served_and_static_assets_still_work(self):
        status, content_type, body = self.get('/scan.js')
        self.assertEqual(status, 200)
        self.assertIn('javascript', content_type)
        self.assertIn(b'RoboCupScan', body)
        status, _, page = self.get('/')
        self.assertEqual(status, 200)
        self.assertIn(b'/scan.js', page)


class PageWiringTests(unittest.TestCase):
    """Static checks: every element the page script uses must exist.

    Files come from the installed package so the same check works in the
    robot's deploy folder, where only tests are uploaded next to a
    colcon-installed package, not a source checkout.
    """

    def setUp(self):
        self.web = package_root() / 'web'
        self.html = (self.web / 'index.html').read_text(encoding='utf-8')
        self.app = (self.web / 'app.js').read_text(encoding='utf-8')

    def test_every_element_referenced_by_the_script_exists(self):
        ids = set(re.findall(r'\$\("([\w-]+)"\)', self.app))
        missing = sorted(value for value in ids if ('id="%s"' % value) not in self.html)
        self.assertEqual(missing, [])

    def test_scan_layer_loads_before_the_page_script(self):
        order = [name for name in ('keyboard.js', 'speed.js', 'scan.js', 'app.js')
                 if 'src="/%s"' % name in self.html]
        self.assertEqual(order, ['keyboard.js', 'speed.js', 'scan.js', 'app.js'])

    def test_page_uses_the_scan_api_and_offers_the_nudge_controls(self):
        script = (self.web / 'scan.js').read_text(encoding='utf-8')
        for name in ('ScanLayer', 'previewPoints', 'nudge', 'projectPoint'):
            self.assertIn(name, script)
            if name != 'ScanLayer':
                self.assertIn('RoboCupScan.' + name, self.app)
        self.assertIn('RoboCupScan.ScanLayer', self.app)
        self.assertIn('data-nudge=', self.html)
        self.assertIn('id="scan-status"', self.html)
        self.assertIn('id="localization-detail"', self.html)


if __name__ == '__main__':
    unittest.main()
