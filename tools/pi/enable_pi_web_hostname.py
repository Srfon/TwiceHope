#!/usr/bin/env python3
"""Enable hostname-based access to the Raspberry Pi camera Web service."""

import os
import re
import shlex
import socket
import subprocess
import time
from pathlib import Path
from urllib.request import urlopen


SERVICE = "robocup-camera-viewer.service"
BIND = re.compile(r"""\s+--bind(?:=|\s+)(?:"[^"]*"|'[^']*'|\S+)""")


def run(*args):
    subprocess.run(args, check=True)


def camera_command(unit):
    commands = []
    for line in unit.splitlines():
        key, sep, command = line.strip().partition("=")
        if sep and key.strip() == "ExecStart":
            if command.strip():
                commands.append(command.strip())
            else:
                commands.clear()
    if len(commands) != 1:
        raise RuntimeError("Expected one ExecStart command in the camera service.")
    command = BIND.sub("", commands[0])
    return f"{command} --bind 0.0.0.0"


def wait_for_status(port):
    for _ in range(15):
        try:
            with urlopen(f"http://127.0.0.1:{port}/status", timeout=1) as response:
                if response.status == 200:
                    return
        except OSError:
            time.sleep(0.3)
    raise RuntimeError("Camera service did not respond after restart.")


def main():
    if os.geteuid() == 0:
        raise SystemExit("Run as the Pi user who runs the camera service, without sudo.")
    unit = subprocess.check_output(("systemctl", "--user", "cat", SERVICE), text=True)
    command = camera_command(unit)
    port = 8020
    arguments = shlex.split(command)
    for index, argument in enumerate(arguments):
        if argument == "--port":
            port = int(arguments[index + 1])
        elif argument.startswith("--port="):
            port = int(argument.partition("=")[2])

    if subprocess.run(("systemctl", "is-active", "--quiet", "avahi-daemon.service")).returncode:
        run("sudo", "systemctl", "enable", "--now", "avahi-daemon.service")

    config = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    drop_in = config / "systemd/user" / f"{SERVICE}.d" / "90-lan-listen.conf"
    drop_in.parent.mkdir(parents=True, exist_ok=True)
    previous = drop_in.read_bytes() if drop_in.exists() else None
    drop_in.write_text(f"[Service]\nExecStart=\nExecStart={command}\n", encoding="utf-8")
    try:
        run("systemctl", "--user", "daemon-reload")
        run("systemctl", "--user", "restart", SERVICE)
        wait_for_status(port)
    except (OSError, RuntimeError, subprocess.CalledProcessError):
        if previous is None:
            drop_in.unlink(missing_ok=True)
        else:
            drop_in.write_bytes(previous)
        run("systemctl", "--user", "daemon-reload")
        run("systemctl", "--user", "restart", SERVICE)
        raise

    host = socket.gethostname().removesuffix(".local") + ".local"
    print(f"Camera Web  http://{host}:{port}/")
    print(f"Robot Web   http://{host}:8000/  (while robot_mapping5.py is running)")


if __name__ == "__main__":
    main()
