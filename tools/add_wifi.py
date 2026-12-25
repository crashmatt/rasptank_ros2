#!/usr/bin/env python3
"""Adds a Wi-Fi network to the robot's Pi, next to the ones it already knows.

Run on the Pi: sudo python3 tools/add_wifi.py
It uses whichever known network is in range. The new one works from the next restart.
"""
import getpass
import json
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else '/')  # another folder only for testing


def main():
    if ROOT == Path('/') and os.geteuid() != 0:
        sys.exit('Run it with sudo')
    ssid = input('Network name (exactly as shown, capitals matter): ')
    if not 1 <= len(ssid.encode()) <= 32:
        sys.exit('The name must be 1 to 32 characters. Nothing changed.')
    password = getpass.getpass('Password (not shown): ')
    if not (8 <= len(password) <= 63 and password.isascii() and password.isprintable()):
        sys.exit('A Wi-Fi password has 8 to 63 plain characters. Nothing changed.')
    if getpass.getpass('Password again: ') != password:
        sys.exit("The passwords don't match. Nothing changed.")

    name = re.sub(r'[^A-Za-z0-9]+', '-', ssid).strip('-') or ssid.encode().hex()
    path = ROOT / 'etc/netplan' / f'70-wifi-{name}.yaml'
    old = path.read_text() if path.exists() else None
    # JSON strings are valid YAML, whatever characters are in them
    text = ('network:\n  version: 2\n  wifis:\n    wlan0:\n      access-points:\n'
            f'        {json.dumps(ssid)}:\n          password: {json.dumps(password)}\n')
    path.unlink(missing_ok=True)
    with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w') as f:
        f.write(text)
    check = subprocess.run(['netplan', 'generate', '--root-dir', str(ROOT)], capture_output=True, text=True)
    if check.returncode:
        if old is None:
            path.unlink()
        else:
            path.write_text(old)
        sys.exit(f'The settings were not accepted, so nothing changed:\n{check.stderr}')
    print(f'Added "{ssid}". The robot can use it from the next restart.\nTo remove it: sudo rm {path}')


if __name__ == '__main__':
    main()
