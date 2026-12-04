"""
Deploy bantay_sunog project directory to Raspberry Pi 3B via SFTP (or OpenSSH fallback).
"""

import io
import os
import stat
import subprocess
import tarfile
import tempfile

try:
    import paramiko
except ImportError:
    paramiko = None

PI_HOST = "10.42.0.1"
PI_USER = "dan"
PI_PASS = "123"
LOCAL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bantay_sunog")
REMOTE_DIR = "/home/dan/bantay_sunog"
EXCLUDED_DIRS = ("__pycache__", ".git", ".pytest_cache", "datasets", "training", "logs")


def _iter_deploy_files():
    """Yield (local_file, relative_posix_path) excluding caches, logs, and training data."""
    for root, dirs, files in os.walk(LOCAL_DIR):
        dirs[:] = [d for d in dirs if d not in EXCLUDED_DIRS]
        rel_path = os.path.relpath(root, LOCAL_DIR)
        for f in files:
            if f.endswith((".pyc", ".pyo")):
                continue
            local_file = os.path.join(root, f)
            rel_file = f if rel_path == "." else os.path.join(rel_path, f).replace("\\", "/")
            yield local_file, rel_file


def sftp_mkdirs(sftp, remote_path):
    dirs = []
    head, _ = os.path.split(remote_path)
    while head and head != "/":
        dirs.append(head)
        head, _ = os.path.split(head)
    for d in reversed(dirs):
        try:
            sftp.mkdir(d)
        except IOError:
            pass
    try:
        sftp.mkdir(remote_path)
    except IOError:
        pass


def _deploy_via_paramiko():
    print(f"Connecting to {PI_HOST} as {PI_USER} (SFTP)...")
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(PI_HOST, username=PI_USER, password=PI_PASS, timeout=10)
    sftp = client.open_sftp()

    print(f"Creating remote directory {REMOTE_DIR}...")
    sftp_mkdirs(sftp, REMOTE_DIR)

    total_files = 0
    for local_file, rel_file in _iter_deploy_files():
        remote_file = f"{REMOTE_DIR}/{rel_file}"
        remote_parent = os.path.dirname(remote_file)
        sftp_mkdirs(sftp, remote_parent)
        print(f"Uploading: {rel_file} -> {remote_file}")
        sftp.put(local_file, remote_file)
        total_files += 1

    sftp.close()
    print(f"Successfully deployed {total_files} files to {REMOTE_DIR}!")

    _, stdout, _ = client.exec_command(f"find {REMOTE_DIR} -type f | sort")
    print("\n--- Remote Files on Pi ---")
    print(stdout.read().decode())
    client.close()


def _deploy_via_ssh():
    print(f"Connecting to {PI_HOST} as {PI_USER} (OpenSSH fallback)...")
    tar_buf = io.BytesIO()
    total_files = 0
    with tarfile.open(fileobj=tar_buf, mode="w:gz") as tf:
        for local_file, rel_file in _iter_deploy_files():
            print(f"Packing: {rel_file}")
            tf.add(local_file, arcname=rel_file)
            total_files += 1
    tar_bytes = tar_buf.getvalue()

    askpass_fd, askpass_path = tempfile.mkstemp(prefix="bs_askpass_", suffix=".sh")
    try:
        with os.fdopen(askpass_fd, "w") as fh:
            fh.write(f"#!/bin/sh\nprintf '%s\\n' '{PI_PASS}'\n")
        os.chmod(askpass_path, stat.S_IRWXU)

        env = os.environ.copy()
        env["SSH_ASKPASS"] = askpass_path
        env["SSH_ASKPASS_REQUIRE"] = "force"
        env["DISPLAY"] = env.get("DISPLAY", ":0")

        ssh_base = [
            "ssh",
            "-o", "StrictHostKeyChecking=no",
            "-o", "ConnectTimeout=10",
            f"{PI_USER}@{PI_HOST}",
        ]
        subprocess.run(
            ssh_base + [f"mkdir -p {REMOTE_DIR} && tar -xzf - -C {REMOTE_DIR}"],
            input=tar_bytes,
            env=env,
            check=True,
        )
        print(f"Successfully deployed {total_files} files to {REMOTE_DIR}!")

        res = subprocess.run(
            ssh_base + [f"find {REMOTE_DIR} -type f | sort"],
            env=env,
            capture_output=True,
            text=True,
            check=True,
        )
        print("\n--- Remote Files on Pi ---")
        print(res.stdout)
    finally:
        if os.path.exists(askpass_path):
            os.unlink(askpass_path)


def deploy():
    if paramiko is not None:
        _deploy_via_paramiko()
    else:
        _deploy_via_ssh()


if __name__ == "__main__":
    deploy()
