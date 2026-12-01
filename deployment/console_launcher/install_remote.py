"""Install launcher files only; retain the deployed ROS package and map data."""
from pathlib import Path
import datetime
import hashlib
import json
import os
import re
import secrets
import shutil
import signal
import socket
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import Request, urlopen
import xml.etree.ElementTree as ET

ROOT = Path('/home/wheeltec/robocup_ws')
HOME_DIR = Path.home()
UNIT = 'robocup-navigation-console.service'
STAGE = Path(__file__).resolve().parent
RESULT = STAGE / 'result.json'
UID = os.getuid()
ENV = {**os.environ, 'XDG_RUNTIME_DIR': '/run/user/' + str(UID),
       'DBUS_SESSION_BUS_ADDRESS': 'unix:path=/run/user/' + str(UID) + '/bus'}
report = {'status': 'started', 'workspace': str(ROOT), 'uid': UID,
          'robot_motion_requested': False, 'hardware_launch_requested': False, 'steps': []}


def save():
    RESULT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def run(arguments, check=True, timeout=30):
    result = subprocess.run(arguments, env=ENV, capture_output=True, text=True, timeout=timeout)
    report['steps'].append({'command': arguments, 'exit': result.returncode,
                            'stdout': result.stdout[-6000:], 'stderr': result.stderr[-3000:]})
    save()
    if check and result.returncode:
        raise RuntimeError('Command failed: ' + ' '.join(arguments) + ': ' + result.stderr[-1500:])
    return result


def ensure_access_config():
    # Persist this secret only in the robot user's private config file.
    # Never copy its contents or digest into STAGE, report, backups, source
    # manifests, console output, or evidence downloaded to the PC.
    directory = HOME_DIR / '.config/robocup-navigation'
    config = directory / 'console.env'
    if directory.is_symlink() or config.is_symlink():
        raise RuntimeError('Refusing a symlink for private console configuration')
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    if not directory.resolve().is_relative_to(HOME_DIR):
        raise RuntimeError('Private console configuration must stay inside the user home')
    os.chmod(directory, 0o700)
    try:
        descriptor = os.open(config, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError:
        if not config.is_file():
            raise RuntimeError('Private console configuration is not a regular file')
        # Keep every existing setting, including its access key, verbatim.
    else:
        with os.fdopen(descriptor, 'w', encoding='ascii') as stream:
            stream.write('ROBOCUP_CONSOLE_ACCESS_KEY=' + secrets.token_urlsafe(12) + chr(10))
    os.chmod(config, 0o600)


def request(path='/api/state'):
    try:
        headers = {}
        config = HOME_DIR/'.config/robocup-navigation/console.env'
        if config.is_file():
            for line in config.read_text().splitlines():
                if line.startswith('ROBOCUP_CONSOLE_ACCESS_KEY='):
                    headers['X-RoboCup-Access-Key'] = line.partition('=')[2].strip()
        with urlopen(Request('http://127.0.0.1:8766' + path, headers=headers), timeout=2) as response:
            payload = response.read()
            return json.loads(payload) if path.startswith('/api/') else payload
    except (URLError, TimeoutError, OSError):
        return None


def wait_ready():
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        state = request()
        if state is not None:
            return state
        time.sleep(0.2)
    raise RuntimeError('HTTP did not become ready')


def maps_manifest():
    directory = ROOT / '.runtime/navigation/maps'
    return {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in directory.rglob('*') if path.is_file()} if directory.is_dir() else {}


try:
    assert HOME_DIR == Path('/home/wheeltec') and ROOT.resolve() == ROOT
    assert (ROOT / 'install/robocup_navigation/lib/robocup_navigation/navigation_console').is_file()
    assert Path('/run/user/' + str(UID) + '/bus').exists(), 'Desktop user bus is not running'
    ensure_access_config()
    report['package_version_before'] = ET.parse(ROOT/'src/robocup_navigation/package.xml').findtext('version')
    report['maps_before'] = maps_manifest()
    report['old_launcher_sha256'] = hashlib.sha256((ROOT/'start_navigation_console.sh').read_bytes()).hexdigest()
    state_before = request()
    report['state_before'] = state_before
    desktop = Path(run(['xdg-user-dir', 'DESKTOP']).stdout.strip())
    assert desktop.is_absolute() and desktop.resolve().is_relative_to(HOME_DIR)
    desktop.mkdir(parents=True, exist_ok=True)
    unit_path = HOME_DIR / '.config/systemd/user' / UNIT
    desktop_path = desktop / 'RoboCup导航操作台.desktop'
    application_path = HOME_DIR / '.local/share/applications/robocup-navigation-console.desktop'
    destinations = {
        'run_navigation_console_service.sh': ROOT/'run_navigation_console_service.sh',
        'open_navigation_console.py': ROOT/'open_navigation_console.py',
        'robocup_navigation.svg': ROOT/'robocup_navigation.svg',
        UNIT: unit_path,
        'robocup-navigation-console.desktop': desktop_path,
    }
    manifest = json.loads((STAGE/'manifest.json').read_text())
    backups = STAGE/'backups'
    report['files'] = {}
    for name, destination in destinations.items():
        source = STAGE/name
        payload = source.read_bytes()
        assert hashlib.sha256(payload).hexdigest() == manifest[name]
        assert destination.resolve().is_relative_to(HOME_DIR)
        destination.parent.mkdir(parents=True, exist_ok=True)
        if destination.exists() and destination.read_bytes() != payload:
            backup = backups/destination.relative_to(HOME_DIR)
            backup.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(destination, backup)
        temporary = destination.with_name(destination.name + '.robocup-new')
        temporary.write_bytes(payload)
        os.chmod(temporary, 0o755 if destination.suffix in ('.sh', '.py', '.desktop') else 0o644)
        os.replace(temporary, destination)
        report['files'][str(destination)] = hashlib.sha256(payload).hexdigest()
    if application_path.exists() and application_path.read_bytes() != desktop_path.read_bytes():
        backup = backups/application_path.relative_to(HOME_DIR)
        backup.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(application_path, backup)
    application_path.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(desktop_path, application_path)
    run(['desktop-file-validate', str(desktop_path)])
    run(['systemd-analyze', '--user', 'verify', str(unit_path)])
    run(['gio', 'set', '-t', 'string', str(desktop_path), 'metadata::trusted', 'true'], check=False)
    checksum = hashlib.sha256(desktop_path.read_bytes()).hexdigest()
    run(['gio', 'set', '-t', 'string', str(desktop_path), 'metadata::xfce-exe-checksum', checksum], check=False)
    report['desktop_metadata'] = run(['gio', 'info', '-a', 'metadata::*', str(desktop_path)], check=False).stdout
    run(['systemctl', '--user', 'daemon-reload'])
    run(['systemctl', '--user', 'disable', UNIT], check=False)
    run(['systemctl', '--user', 'reset-failed', UNIT], check=False)
    active = run(['systemctl', '--user', 'is-active', UNIT], check=False).stdout.strip()
    preserve_session = bool(state_before and (state_before.get('robot_mode') != 'idle' or state_before.get('processes')))
    report['existing_session_preserved'] = preserve_session
    if preserve_session:
        report['stop_start_test'] = 'not performed: preserve existing mapping/navigation session'
        report['state_after'] = request()
    else:
        if state_before and active != 'active':
            # Only stop a verified idle console of this user, never a global
            # process-name match or an unknown application on port 8766.
            listeners = run(['ss', '-ltnp']).stdout
            candidates = set(re.findall(r'pid=(\d+)', '\n'.join(line for line in listeners.splitlines() if ':8766 ' in line)))
            assert len(candidates) == 1, 'Cannot identify the existing idle console'
            pid = int(next(iter(candidates)))
            process = Path('/proc')/str(pid)
            argv = (process/'cmdline').read_bytes().split(b'\0')
            text_args = [arg.decode(errors='replace') for arg in argv if arg]
            assert process.stat().st_uid == UID and any('navigation_console' in arg for arg in text_args)
            assert '--port' in text_args and text_args[text_args.index('--port')+1] == '8766'
            os.kill(pid, signal.SIGINT)
            deadline = time.monotonic()+12
            while request() is not None and time.monotonic()<deadline:
                time.sleep(.2)
            assert request() is None, 'Existing idle console did not exit'
        run(['systemctl', '--user', 'start', UNIT])
        state = wait_ready()
        assert state['mode'] == 'ros' and state['robot_mode'] == 'idle' and state['motion_enabled'] is False
        assert state['health']['connected'] and not state['processes']
        main_pid = int(run(['systemctl', '--user', 'show', UNIT, '-p', 'MainPID', '--value']).stdout.strip())
        for _ in range(2):
            run(['systemctl', '--user', 'start', UNIT])
            assert int(run(['systemctl', '--user', 'show', UNIT, '-p', 'MainPID', '--value']).stdout.strip()) == main_pid
        report['repeated_start_kept_pid'] = main_pid
        run(['systemctl', '--user', 'stop', UNIT], timeout=75)
        assert request() is None, 'Console still listening after systemd stop'
        # This is the exact backend path used by the desktop icon, without
        # opening a browser through SSH or manipulating the desktop session.
        start_check = run(['/usr/bin/python3', str(ROOT/'open_navigation_console.py'), '--check'], timeout=40)
        report['desktop_backend_start'] = json.loads(start_check.stdout)
        state = wait_ready()
        assert state['robot_mode'] == 'idle' and state['motion_enabled'] is False and not state['processes']
        main_pid = int(run(['systemctl', '--user', 'show', UNIT, '-p', 'MainPID', '--value']).stdout.strip())
        listener = '\n'.join(line for line in run(['ss', '-ltnp']).stdout.splitlines() if ':8766 ' in line)
        assert 'pid=' + str(main_pid) + ',' in listener, 'MainPID does not own the web listener'
        report['main_pid'] = main_pid
        report['listener'] = listener
        report['stop_start_test'] = 'passed'
        report['state_after'] = state
    assert run(['systemctl', '--user', 'is-enabled', UNIT], check=False).stdout.strip() in ('disabled', 'static')
    for path in ['/', '/app.js', '/style.css']:
        with urlopen('http://127.0.0.1:8766'+path, timeout=3) as response:
            assert response.status == 200
    report['maps_after'] = maps_manifest()
    assert report['maps_before'] == report['maps_after'], 'Existing saved maps changed'
    assert report['old_launcher_sha256'] == hashlib.sha256((ROOT/'start_navigation_console.sh').read_bytes()).hexdigest()
    report['package_version_after'] = ET.parse(ROOT/'src/robocup_navigation/package.xml').findtext('version')
    assert report['package_version_before'] == report['package_version_after']
    report['desktop_path'] = str(desktop_path)
    report['user_service_enabled'] = False
    report['gui_click_test'] = 'not performed; desktop entry validated and its --check backend tested'
    report['reboot_test'] = 'not performed; on-demand only, no login or boot autostart'
    report['status'] = 'installed'
    report['completed_at_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat()
    save()
    print(json.dumps({'status':report['status'],'desktop_path':str(desktop_path),'main_pid':report.get('main_pid'),'user_service_enabled':False,'stop_start_test':report['stop_start_test'],'motion_enabled':report['state_after']['motion_enabled'],'package_version':report['package_version_after']},ensure_ascii=False))
except Exception as error:
    report['status'] = 'failed'
    report['error'] = type(error).__name__ + ': ' + str(error)
    save()
    raise
