"""Lectura / escritura del fichero de calibracion (JSON) que genera el nodo `calibrate`."""
import json
import os

DEFAULT_FILE = '~/.jetbot_servo_calib.json'


def load(path=DEFAULT_FILE):
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        return {}
    try:
        with open(path) as f:
            return json.load(f)
    except (ValueError, OSError):
        return {}


def save(data, path=DEFAULT_FILE):
    path = os.path.expanduser(path)
    with open(path, 'w') as f:
        json.dump(data, f, indent=2)
    return path
