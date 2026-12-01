"""Direct-loopback exemption must not bypass LAN or mutation authorization."""
from email.message import Message
from pathlib import Path
from types import SimpleNamespace
import json
import sys
import tempfile
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'robot_ws/src/robocup_navigation'))
from robocup_navigation.server import ConsoleApp, ConsoleHandler, ConsoleHTTPServer


class LocalAccessPolicyTests(unittest.TestCase):
    def handler(self, peer='127.0.0.1', hosts=('127.0.0.1:8766',), enabled=True, extra=None):
        handler=ConsoleHandler.__new__(ConsoleHandler)
        handler.server=SimpleNamespace(server_port=8766,app=SimpleNamespace(allow_local_access=enabled,access_key='test-current-key'))
        handler.client_address=(peer,12345)
        handler.headers=Message()
        for value in hosts:handler.headers['Host']=value
        for key,value in (extra or {}).items():handler.headers[key]=value
        return handler
    def test_exemption_requires_explicit_opt_in(self):
        self.assertFalse(self.handler(enabled=False).access_allowed())
    def test_direct_loopback_hostnames_and_ipv6(self):
        for peer,host in [('127.0.0.1','127.0.0.1:8766'),('127.0.0.1','localhost:8766'),('::1','[::1]:8766')]:
            with self.subTest(peer=peer,host=host):self.assertTrue(self.handler(peer,(host,)).access_allowed())
    def test_missing_duplicate_malformed_or_nonlocal_host_is_not_trusted(self):
        cases=[(),('127.0.0.1:8766','localhost:8766'),('192.168.5.248:8766',),('evil.example:8766',),('localhost:bad',),('localhost:1234',),('localhost',),('user@localhost:8766',),('localhost:8766/path',),('localhost:8766?x=1',),('localhost:8766#fragment',),('local host:8766',)]
        for hosts in cases:
            with self.subTest(hosts=hosts):self.assertFalse(self.handler(hosts=hosts).access_allowed())
    def test_remote_peer_cannot_spoof_local_host_or_forwarded_headers(self):
        extra={'X-Forwarded-For':'127.0.0.1','Forwarded':'for=127.0.0.1','X-Real-IP':'127.0.0.1'}
        self.assertFalse(self.handler(peer='192.168.5.245',hosts=('localhost:8766',),extra=extra).access_allowed())
    def test_remote_access_still_requires_current_key(self):
        for key,expected in [('wrong-old-key',False),('test-current-key',True)]:
            self.assertEqual(self.handler(peer='192.168.5.245',extra={'X-RoboCup-Access-Key':key}).access_allowed(),expected)


class LocalAccessHTTPTests(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory()
        self.app=ConsoleApp(self.directory.name,access_key='local-test-key',allow_local_access=True)
        self.server=ConsoleHTTPServer(('127.0.0.1',0),self.app)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.base='http://127.0.0.1:'+str(self.server.server_port)
    def tearDown(self):
        self.server.shutdown();self.server.server_close();self.thread.join(timeout=2);self.app.close();self.directory.cleanup()
    def request(self,path,body=None,headers=None):
        data=None if body is None else json.dumps(body).encode()
        try:
            with urlopen(Request(self.base+path,data=data,headers=headers or {}),timeout=3) as response:return response.status,json.load(response)
        except HTTPError as error:return error.code,json.load(error)
    def test_local_get_is_free_but_mutations_keep_token_and_origin_checks(self):
        status,session=self.request('/api/session');self.assertEqual(status,200)
        self.assertEqual(self.request('/api/motion',{'enabled':False})[0],403)
        headers={'X-RoboCup-Token':session['token'],'Origin':self.base}
        self.assertEqual(self.request('/api/motion',{'enabled':False},headers)[0],200)
        for origin in ['http://unrelated.example','null']:
            headers['Origin']=origin
            self.assertEqual(self.request('/api/motion',{'enabled':False},headers)[0],403)
    def test_loopback_request_with_foreign_host_still_needs_key(self):
        headers={'Host':'robot.example:'+str(self.server.server_port)}
        self.assertEqual(self.request('/api/session',headers=headers)[0],401)
        headers['X-RoboCup-Access-Key']='local-test-key'
        self.assertEqual(self.request('/api/session',headers=headers)[0],200)


if __name__=='__main__':unittest.main()
