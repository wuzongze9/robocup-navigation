"""Offline regressions for bounded terminal intent and HTTP control ownership."""
from pathlib import Path
import sys
import unittest
import tempfile
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'robot_ws/src/robocup_navigation'))
from robocup_navigation.terminal_teleop import ConsoleError, HttpConsole, ManualSession, key_from_chunk


class Clock:
    def __init__(self): self.value=10.0
    def __call__(self): return self.value
    def advance(self,seconds): self.value+=seconds


class FakeApi:
    def __init__(self,clock):
        self.calls=[]; self.clock=clock; self.claim_delay=0; self.fail_path=None
    def request(self,path,body=None):
        self.calls.append((path,dict(body) if body is not None else None))
        if path==self.fail_path: raise ConsoleError('network failed')
        if path=='/api/control/claim':
            self.clock.advance(self.claim_delay)
            return {'client_id':'owner','lease_token':'secret'}
        return {'accepted':True}


class TerminalIntentTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock(); self.api=FakeApi(self.clock); self.session=ManualSession(self.api,self.clock)
    def velocities(self):
        return [body for path,body in self.api.calls if path=='/api/teleop']
    def test_key_silence_releases_lease_and_never_restarts_without_input(self):
        self.session.pulse('w')
        self.assertEqual(self.velocities()[0]['x'],0.12)
        self.clock.advance(.21); self.session.tick()
        self.assertEqual(self.velocities()[-1]['x'],0)
        self.assertEqual(self.api.calls[-1][0],'/api/control/release')
        count=len(self.api.calls); self.clock.advance(5); self.session.tick()
        self.assertEqual(len(self.api.calls),count)
    def test_slow_claim_cannot_replay_an_expired_keystroke(self):
        self.api.claim_delay=.3
        self.session.pulse('w')
        self.assertTrue(all(body['x']==0 and body['yaw']==0 for body in self.velocities()))
        self.assertIsNone(self.session.lease)
    def test_repeats_reuse_owner_and_are_rate_limited(self):
        self.session.pulse('w')
        for _ in range(5):
            self.clock.advance(.01); self.session.pulse('w')
        self.assertEqual(len([c for c in self.api.calls if c[0]=='/api/control/claim']),1)
        self.assertEqual(len(self.velocities()),1)
        self.clock.advance(.06); self.session.tick()
        self.assertEqual(len(self.velocities()),2)
    def test_new_direction_replaces_intent_without_second_owner(self):
        self.session.pulse('w'); self.session.pulse('a')
        self.assertEqual(self.velocities()[-1]['x'],0)
        self.assertEqual(self.velocities()[-1]['yaw'],.3)
        self.assertEqual(len([c for c in self.api.calls if c[0]=='/api/control/claim']),1)
    def test_teleop_error_releases_and_latches_client_fault(self):
        self.api.fail_path='/api/teleop'
        with self.assertRaises(ConsoleError): self.session.pulse('w')
        self.assertEqual(self.api.calls[-1][0],'/api/control/release')
        self.assertIsNone(self.session.lease)
        self.api.fail_path=None
        with self.assertRaises(ConsoleError): self.session.pulse('w')
    def test_space_revokes_intent_before_global_stop(self):
        self.session.pulse('w'); self.session.stop_all()
        self.assertEqual(self.api.calls[-1][0],'/api/tasks/stop')
        self.assertIsNone(self.session.intent); self.assertIsNone(self.session.lease)
        count=len(self.api.calls); self.session.tick(); self.assertEqual(len(self.api.calls),count)
    def test_zero_failure_still_attempts_owner_release(self):
        self.session.pulse('w'); self.api.fail_path='/api/teleop'; self.session.close()
        self.assertEqual(self.api.calls[-1][0],'/api/control/release')
    def test_buffered_keys_are_collapsed_and_stop_has_priority(self):
        self.assertEqual(key_from_chunk('wwwwaaaa'),'a')
        self.assertEqual(key_from_chunk('w d'),'stop')
        self.assertEqual(key_from_chunk('wwqww'),'quit')
        self.assertEqual(key_from_chunk('\x1b[A'),'stop')
        self.assertIsNone(key_from_chunk('123'))
    def test_url_rejects_embedded_password_or_non_http(self):
        for value in ['file:///tmp/a','http://user:password@localhost:8766','http://localhost/?token=x']:
            with self.subTest(value=value), self.assertRaises(ValueError): HttpConsole(value)


class TerminalHttpIntegrationTests(unittest.TestCase):
    def test_authenticated_terminal_uses_same_motion_and_control_api(self):
        from robocup_navigation.server import ConsoleApp, ConsoleHTTPServer
        with tempfile.TemporaryDirectory() as directory:
            app=ConsoleApp(directory, access_key='offline-test-access-key')
            server=ConsoleHTTPServer(('127.0.0.1',0),app)
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            api=HttpConsole('http://127.0.0.1:'+str(server.server_port), 'offline-test-access-key',timeout=2)
            session=ManualSession(api)
            try:
                with self.assertRaises(ConsoleError) as error:
                    HttpConsole(api.url,timeout=2).open_session()
                self.assertEqual(error.exception.status,401)
                api.open_session()
                api.request('/api/mode',{'mode':'mapping'})
                deadline=time.monotonic()+3
                while app.robot_mode!='mapping' and time.monotonic()<deadline: time.sleep(.01)
                self.assertEqual(app.robot_mode,'mapping')
                self.assertTrue(api.request('/api/motion',{'enabled':True})['motion_enabled'])
                session.pulse('w')
                self.assertTrue(api.request('/api/state')['control']['teleop_active'])
                old=dict(session.lease)
                session.close()
                self.assertIsNone(api.request('/api/state')['control']['owner'])
                with self.assertRaises(ConsoleError): api.request('/api/teleop',{**old,'x':.1})
                self.assertFalse(api.request('/api/motion',{'enabled':False})['motion_enabled'])
                self.assertEqual(api.request('/api/state')['robot_mode'],'mapping')
            finally:
                session.close();server.shutdown();server.server_close();thread.join(timeout=2);app.close()


if __name__=='__main__': unittest.main()
