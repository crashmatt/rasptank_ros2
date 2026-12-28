#!/usr/bin/env python3
"""Asks for the phone camera's login and keeps it in a file that only you can read, on this PC."""
import getpass
import json
import os
import pathlib

path = pathlib.Path.home() / '.config/rasptank/phone_camera.json'
user = input('Login: ').strip()
password = getpass.getpass('Password (not shown): ')
fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
with os.fdopen(fd, 'w') as f:
    json.dump({'user': user, 'password': password}, f)
os.chmod(path, 0o600)
print('Saved. Delete it when no longer needed:', path)
