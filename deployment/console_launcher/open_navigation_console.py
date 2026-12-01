"""Desktop entry: ensure the installed console is running, then open its page."""
from pathlib import Path
import argparse
import json
import os
import shutil
import socket
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import urlopen

URL = 'http://127.0.0.1:8766'
UNIT = 'robocup-navigation-console.service'
ROOT = Path('/home/wheeltec/robocup_ws')


def user_environment():
    uid = os.getuid()
    return {**os.environ, 'XDG_RUNTIME_DIR': '/run/user/' + str(uid),
            'DBUS_SESSION_BUS_ADDRESS': 'unix:path=/run/user/' + str(uid) + '/bus'}


def query():
    try:
        with urlopen(URL + '/api/state', timeout=1) as response:
            value = json.load(response)
    except HTTPError as error:
        if error.code == 401 and error.headers.get('Server', '').startswith('RoboCupConsole/'):
            return {'requires_access_key': True}
        raise RuntimeError('8766端口上的服务返回错误，请查看操作台日志') from error
    except (URLError, TimeoutError, OSError):
        return None
    except ValueError as error:
        raise RuntimeError('8766端口被其他服务占用') from error
    if value.get('mode') != 'ros':
        raise RuntimeError('8766端口不是已部署的车端操作台')
    return value


def ensure_running():
    state = query()
    if state is not None:
        return state, False
    # Do not replace an unrelated or hung listener.
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(('127.0.0.1', 8766))
        except OSError as error:
            raise RuntimeError('8766端口已有进程，请查看日志；未重复启动操作台') from error
    result = subprocess.run(['systemctl', '--user', 'start', UNIT], env=user_environment(),
                            capture_output=True, text=True, timeout=25)
    if result.returncode:
        raise RuntimeError('后台服务启动失败：' + result.stderr.strip()[-1200:])
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline:
        state = query()
        if state is not None:
            return state, True
        time.sleep(0.2)
    raise RuntimeError('操作台启动超时，请查看用户服务日志')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true', help='Start/check the backend without opening a GUI')
    args = parser.parse_args()
    try:
        state, started = ensure_running()
        result = {'url': URL, 'started_now': started, 'mode': state.get('mode'),
                  'motion_enabled': state.get('motion_enabled'),
                  'requires_access_key': state.get('requires_access_key', False)}
        if args.check:
            print(json.dumps(result))
        else:
            if not shutil.which('xdg-open'):
                raise RuntimeError('未找到默认浏览器打开工具 xdg-open')
            subprocess.Popen(['xdg-open', URL], stdin=subprocess.DEVNULL,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)
        return 0
    except Exception as error:
        message = str(error)
        log = ROOT / '.runtime/navigation/launcher.log'
        log.parent.mkdir(parents=True, exist_ok=True)
        with log.open('a', encoding='utf-8') as stream:
            stream.write(time.strftime('%Y-%m-%d %H:%M:%S ') + message + '\n')
        print(message, file=sys.stderr)
        if not args.check:
            if shutil.which('zenity'):
                subprocess.Popen(['zenity', '--error', '--title=RoboCup 导航操作台', '--text=' + message])
            elif shutil.which('notify-send'):
                subprocess.Popen(['notify-send', 'RoboCup 导航操作台启动失败', message])
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
