"""Keyboard client for the console HTTP API; never publishes cmd_vel directly."""
from __future__ import annotations

import argparse
import getpass
import json
import os
import select
import signal
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen


class ConsoleError(RuntimeError):
    def __init__(self, message, status=None):
        super().__init__(message)
        self.status = status


class HttpConsole:
    def __init__(self, url='http://127.0.0.1:8766', access_key='', timeout=0.4):
        parsed = urlsplit(url)
        if parsed.scheme not in ('http', 'https') or not parsed.hostname or parsed.username or parsed.password or parsed.query or parsed.fragment:
            raise ValueError('操作台地址必须是没有内嵌凭据的 HTTP/HTTPS 地址')
        self.url = url.rstrip('/')
        self.access_key = access_key
        self.timeout = timeout
        self.token = ''

    def request(self, path, body=None):
        headers = {'Accept': 'application/json'}
        if self.access_key:
            headers['X-RoboCup-Access-Key'] = self.access_key
        payload = None
        if body is not None:
            headers.update({'Content-Type': 'application/json', 'X-RoboCup-Token': self.token})
            payload = json.dumps(body, allow_nan=False).encode('utf-8')
        request = Request(self.url + path, data=payload, headers=headers,
                          method='GET' if body is None else 'POST')
        try:
            with urlopen(request, timeout=self.timeout) as response:
                return json.load(response)
        except HTTPError as error:
            try:
                detail = json.loads(error.read()).get('error')
            except (ValueError, AttributeError):
                detail = None
            raise ConsoleError(str(detail or f'HTTP {error.code}'), error.code) from error
        except (URLError, TimeoutError, OSError, ValueError) as error:
            raise ConsoleError('操作台请求失败或超时，遥控已撤回') from error

    def open_session(self):
        result = self.request('/api/session')
        if not isinstance(result.get('token'), str) or not result['token']:
            raise ConsoleError('操作台未返回有效会话')
        self.token = result['token']


class ManualSession:
    """Bounded key-repeat intent. TTYs have no keyup event: expire on silence."""
    VELOCITIES = {
        'w': {'x': 0.12, 'y': 0.0, 'yaw': 0.0},
        's': {'x': -0.12, 'y': 0.0, 'yaw': 0.0},
        'a': {'x': 0.0, 'y': 0.0, 'yaw': 0.30},
        'd': {'x': 0.0, 'y': 0.0, 'yaw': -0.30},
    }
    KEY_TIMEOUT = 0.20
    SEND_PERIOD = 0.10

    def __init__(self, api, clock=time.monotonic):
        self.api = api
        self.clock = clock
        self.lease = None
        self.intent = None
        self.deadline = 0.0
        self.next_send = 0.0
        self.fault = None

    def pulse(self, key):
        if key not in self.VELOCITIES:
            return
        if self.fault:
            raise ConsoleError('本次终端遥控已中止，请重新启动客户端')
        try:
            # Re-check after any synchronous request: an old keystroke cannot
            # acquire a lease after network delay and become a fresh command.
            deadline = self.clock() + self.KEY_TIMEOUT
            if self.lease is None:
                value = self.api.request('/api/control/claim', {})
                if not value.get('client_id') or not value.get('lease_token'):
                    raise ConsoleError('操作台返回无效租约')
                self.lease = value
            changed = self.intent != key
            self.intent, self.deadline = key, deadline
            if changed:
                self.next_send = 0.0
            self.tick()
        except Exception as error:
            self.fault = str(error)
            self.close()
            raise

    def tick(self):
        if self.intent is None:
            return
        if self.clock() >= self.deadline:
            self.close()
            return
        if self.clock() < self.next_send:
            return
        try:
            self.api.request('/api/teleop', {**self.lease, **self.VELOCITIES[self.intent]})
            self.next_send = self.clock() + self.SEND_PERIOD
        except Exception as error:
            self.fault = str(error)
            self.close()
            raise

    def stop_all(self):
        # Revoke locally before sending the global stop; no key is retained.
        self.intent = None
        self.deadline = self.next_send = 0.0
        self.lease = None
        try:
            self.api.request('/api/tasks/stop', {})
        except Exception as error:
            self.fault = str(error)
            raise

    def close(self):
        lease, self.lease = self.lease, None
        self.intent = None
        self.deadline = self.next_send = 0.0
        if lease:
            # Always attempt release, even when the zero request fails.
            for path, body in (
                ('/api/teleop', {**lease, 'x': 0.0, 'y': 0.0, 'yaw': 0.0}),
                ('/api/control/release', lease),
            ):
                try:
                    self.api.request(path, body)
                except Exception:
                    pass


def key_from_chunk(value):
    """Collapse buffered repeats; stop/quit take precedence over movement."""
    lowered = value.lower()
    if 'q' in lowered or '\x03' in value:
        return 'quit'
    if ' ' in value or '\x1b' in value:
        return 'stop'
    return next((key for key in reversed(lowered) if key in ManualSession.VELOCITIES), None)


class RawTerminal:
    def __init__(self, stream=sys.stdin):
        self.stream = stream
        self.previous = None

    def __enter__(self):
        if os.name != 'posix' or not self.stream.isatty():
            raise ConsoleError('终端遥控需要小车 Linux 交互终端；SSH 登录时分配 TTY')
        import termios
        import tty
        self.termios = termios
        self.fd = self.stream.fileno()
        self.previous = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        return self

    def read(self, timeout):
        if not select.select([self.fd], [], [], timeout)[0]:
            return None
        data = os.read(self.fd, 128)
        if not data:
            raise EOFError('终端已关闭')
        return key_from_chunk(data.decode('utf-8', errors='ignore'))

    def __exit__(self, *_):
        if self.previous is not None:
            self.termios.tcsetattr(self.fd, self.termios.TCSADRAIN, self.previous)


def prepare(api, mapping=False, enable_motion=False, timeout=20.0):
    state = api.request('/api/state')
    if mapping and state['robot_mode'] != 'mapping':
        api.request('/api/mode', {'mode': 'mapping'})
        deadline = time.monotonic() + timeout
        while True:
            state = api.request('/api/state')
            if state['robot_mode'] == 'mapping':
                break
            if state['robot_mode'] == 'error':
                raise ConsoleError(str(state.get('error') or '建图启动失败'))
            if time.monotonic() >= deadline:
                raise ConsoleError('建图启动超时，请在网页查看状态')
            time.sleep(0.1)
    if state['robot_mode'] not in ('mapping', 'navigation'):
        raise ConsoleError('请先在网页开始建图，或显式使用 --mapping')
    if not state.get('motion_enabled'):
        if not enable_motion:
            raise ConsoleError('运动尚未启用；在网页启用，或显式使用 --enable-motion')
        deadline = time.monotonic() + timeout
        while not state.get('motion_control', {}).get('can_enable'):
            reason = state.get('motion_control', {}).get('reason')
            if state['robot_mode'] not in ('mapping', 'navigation') or time.monotonic() >= deadline:
                raise ConsoleError(str(reason or '运动启用条件未就绪'))
            time.sleep(0.1)
            state = api.request('/api/state')
        api.request('/api/motion', {'enabled': True})
    return state


def main():
    parser = argparse.ArgumentParser(description='控制台集成终端遥控；复用 HTTP 控制租约与速度守护')
    parser.add_argument('--url', default='http://127.0.0.1:8766')
    parser.add_argument('--mapping', action='store_true', help='显式通过控制台启动建图')
    parser.add_argument('--enable-motion', action='store_true', help='显式请求启用运动许可，不自动行驶')
    args = parser.parse_args()
    session = None
    previous_signals = {}
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    if os.name == 'posix':
        for signum in (signal.SIGTERM, signal.SIGHUP):
            previous_signals[signum] = signal.signal(signum, interrupted)
    try:
        if os.name != 'posix' or not sys.stdin.isatty():
            raise ConsoleError('请在小车 Linux 终端运行，远程登录使用 ssh -t')
        api = HttpConsole(args.url, os.environ.get('ROBOCUP_CONSOLE_ACCESS_KEY', ''))
        try:
            api.open_session()
        except ConsoleError as error:
            if error.status != 401:
                raise
            api.access_key = getpass.getpass('操作台访问口令：')
            api.open_session()
        prepare(api, args.mapping, args.enable_motion)
        session = ManualSession(api)
        print('终端遥控已就绪：W/S 前后，A/D 转向，空格停止任务，Q 退出。', flush=True)
        print('按键重复续期；约0.2秒无新按键就撤销遥控。初次长按可能短暂停顿。', flush=True)
        with RawTerminal() as terminal:
            while True:
                key = terminal.read(0.03)
                if key == 'quit':
                    break
                if key == 'stop':
                    session.stop_all()
                elif key:
                    session.pulse(key)
                session.tick()
        return 0
    except (KeyboardInterrupt, EOFError):
        return 0
    except Exception as error:
        print('遥控结束：' + str(error), file=sys.stderr)
        return 2
    finally:
        if session:
            session.close()
        for signum, handler in previous_signals.items():
            signal.signal(signum, handler)


if __name__ == '__main__':
    raise SystemExit(main())
