#!/usr/bin/env python3
"""Raspberry PiのカメラWebをホスト名で利用できるように設定する。"""

import argparse
import hashlib
import json
import os
import re
import shlex
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.request import ProxyHandler, build_opener, urlopen


SERVICE = "robocup-camera-viewer.service"
VIEWER_URL = (
    "https://raw.githubusercontent.com/Srfon/TwiceHope/"
    "70374893a9f7e38c849d712b624250ac05d44a69/tools/pi/camera_viewer.py"
)
VIEWER_SHA256 = "54b69d527f7660b8d929e0f91914215734737267a69d1da7dcfb6448f0f2a86a"
BIND = re.compile(r"""\s+--bind(?:=|\s+)(?:"[^"]*"|'[^']*'|\S+)""")


def run(*args):
    subprocess.run(args, check=True)


def systemctl(*args):
    return subprocess.run(("systemctl", "--user", *args), capture_output=True, text=True,
                          env={**os.environ, "LC_ALL": "C"})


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
        raise RuntimeError("カメラサービスの ExecStart を1件に特定できません。")
    command = BIND.sub("", commands[0])
    return f"{command} --bind 0.0.0.0"


def wait_for_status(port):
    local_http = build_opener(ProxyHandler({}))
    for _ in range(15):
        try:
            with local_http.open(f"http://127.0.0.1:{port}/status", timeout=1) as response:
                if {"left", "floor", "right"} <= json.load(response).keys():
                    return
        except (OSError, ValueError, AttributeError):
            pass
        time.sleep(0.3)
    raise RuntimeError(f"起動後にカメラWebの状態を取得できませんでした（ポート {port}）。")


def installed_viewer():
    data = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local/share")
    viewer = data / "robocup-camera-viewer/camera_viewer.py"
    if viewer.is_file():
        return viewer
    nearby = Path(__file__).resolve().with_name("camera_viewer.py")
    if nearby.is_file():
        source = nearby.read_bytes()
    else:
        print("カメラWebのファイルをプロジェクトのGitHubから取得します。", flush=True)
        with urlopen(VIEWER_URL, timeout=15) as response:
            source = response.read()
        if hashlib.sha256(source).hexdigest() != VIEWER_SHA256:
            raise RuntimeError("取得したcamera_viewer.pyのチェックサムが一致しません。")
    viewer.parent.mkdir(parents=True, exist_ok=True)
    viewer.write_bytes(source)
    return viewer


def camera_python():
    home = Path.home()
    for candidate in (home / "RobCup_V3/.venv/bin/python", Path(sys.executable), Path("/usr/bin/python3")):
        if candidate.is_file() and subprocess.run(
            (str(candidate), "-c", "import cv2, numpy"), capture_output=True
        ).returncode == 0:
            return candidate
    raise RuntimeError("OpenCVとNumPyが使えるPythonが見つかりません。Raspberry Pi OSでは sudo apt install python3-opencv python3-numpy で導入できます。")


def configure_camera():
    state = systemctl("show", "--property=LoadState", "--value", SERVICE)
    load_state = state.stdout.strip()
    missing = load_state == "not-found" or any(
        message in state.stderr for message in (
            f"Unit {SERVICE} could not be found", f"No files found for {SERVICE}",
        )
    )
    if state.returncode and not missing:
        raise RuntimeError(f"ユーザーサービスを確認できません。Piの普段のログインユーザーで実行してください。\n{state.stderr.strip()}")
    config = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    units = config / "systemd/user"
    if missing:
        print(f"{SERVICE} を作成します。", flush=True)
        interpreter = camera_python()
        viewer = installed_viewer()
        command = " ".join(json.dumps(str(path).replace("%", "%%"), ensure_ascii=False)
                           for path in (interpreter, viewer))
        target = units / SERVICE
        contents = (
            "[Unit]\nDescription=RoboCup camera Web\n\n"
            f"[Service]\nExecStart={command} --bind 0.0.0.0 --port 8020\n"
            "Restart=on-failure\n\n[Install]\nWantedBy=default.target\n"
        )
    else:
        unit = systemctl("cat", SERVICE)
        if unit.returncode:
            raise RuntimeError(unit.stderr.strip() or "カメラサービスの定義を読み込めません。")
        command = camera_command(unit.stdout)
        target = units / f"{SERVICE}.d" / "90-lan-listen.conf"
        contents = f"[Service]\nExecStart=\nExecStart={command}\n"

    port = 8020
    arguments = shlex.split(command)
    for index, argument in enumerate(arguments):
        if argument == "--port" and index + 1 < len(arguments):
            port = int(arguments[index + 1])
        elif argument.startswith("--port="):
            port = int(argument.partition("=")[2])

    target.parent.mkdir(parents=True, exist_ok=True)
    previous = target.read_bytes() if target.exists() else None
    target.write_text(contents, encoding="utf-8")
    try:
        run("systemctl", "--user", "daemon-reload")
        run("systemctl", "--user", "restart", SERVICE)
        wait_for_status(port)
        if missing:
            run("systemctl", "--user", "enable", SERVICE)
    except (OSError, RuntimeError, subprocess.CalledProcessError):
        subprocess.run(("journalctl", "--user", "-u", SERVICE, "-n", "8", "--no-pager"), check=False)
        if missing:
            systemctl("stop", SERVICE)
        if previous is None:
            target.unlink(missing_ok=True)
        else:
            target.write_bytes(previous)
        run("systemctl", "--user", "daemon-reload")
        if not missing:
            systemctl("restart", SERVICE)
        raise
    return port


def connect_tailscale():
    if shutil.which("tailscale") is None:
        with TemporaryDirectory(prefix="robocup-tailscale-") as directory:
            installer = Path(directory) / "install.sh"
            run("curl", "-fsSL", "https://tailscale.com/install.sh", "-o", str(installer))
            run("sh", str(installer))
    print("TailscaleのログインURLが出た場合は、Windowsと同じアカウントで認証してください。", flush=True)
    run("sudo", "tailscale", "up")
    run("sudo", "tailscale", "set", "--hostname=robocup-pi")
    state = json.loads(subprocess.check_output(("tailscale", "status", "--json"), text=True))
    return (state.get("Self") or {}).get("DNSName", "").rstrip(".") or "robocup-pi"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tailscale", action="store_true", help="別のネットワークからの接続を設定する")
    args = parser.parse_args()
    if os.geteuid() == 0:
        raise SystemExit("Piの普段のログインユーザーで、sudoを付けずに実行してください。")

    try:
        port = configure_camera()
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"カメラWebの設定に失敗しました。\n{exc}")

    try:
        if args.tailscale:
            host = connect_tailscale()
        else:
            if subprocess.run(("systemctl", "is-active", "--quiet", "avahi-daemon.service")).returncode:
                run("sudo", "systemctl", "enable", "--now", "avahi-daemon.service")
            host = socket.gethostname().removesuffix(".local") + ".local"
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"カメラWebは起動しました。ホスト名で接続するための設定に失敗しました。\n{exc}")
    print(f"カメラWeb  http://{host}:{port}/")
    print(f"走行Web    http://{host}:8000/  (robot_mapping5.py 起動中)")


if __name__ == "__main__":
    main()
