"""第 1 组：服务器批测辅助工具（paramiko SSH，非框架文件）。

把正式批测搬到远端服务器运行，本机可随时关机；批测在服务器上以 nohup 独立进程执行，
断开 SSH 不影响。子命令：

    python server_tools.py probe           # 探测服务器环境（系统/Python/CPU/磁盘）
    python server_tools.py push            # 打包并上传项目代码（不含 results/）
    python server_tools.py setup           # 服务器安装 eclipse-sumo==1.27.1 等依赖
    python server_tools.py start           # nohup 启动正式批测（幂等：断点续跑）
    python server_tools.py status          # 查看批测进度（日志尾部 + 已完成轮次）
    python server_tools.py pull            # 下载批测结果回本地 results/formal_server/
    python server_tools.py exec "<命令>"    # 在服务器上执行任意命令

连接信息从 server.local.json 或 V2X_SERVER_* 环境变量读取，禁止提交密码。
"""
import argparse
import io
import json
import os
import sys
import tarfile
import time
from pathlib import Path

import paramiko

# 本地连接信息不进入 Git；环境变量优先于 server.local.json。
_SERVER_FILE = Path(__file__).resolve().with_name("server.local.json")
_SERVER = json.loads(_SERVER_FILE.read_text(encoding="utf-8")) if _SERVER_FILE.exists() else {}
HOST = os.environ.get("V2X_SERVER_HOST", _SERVER.get("host", ""))
PORT = int(os.environ.get("V2X_SERVER_PORT", _SERVER.get("port", 22)))
USER = os.environ.get("V2X_SERVER_USER", _SERVER.get("user", ""))
PWD = os.environ.get("V2X_SERVER_PASSWORD", _SERVER.get("password", ""))
REMOTE_DIR = "/home/srtp2025_wang/leslie/v2x_control"  # 服务器工作目录（用户指定）
# 服务器统一使用 miniconda 的 Python（系统 python3 被 PEP668 锁定无法装包）
PYS = "$HOME/miniconda3/bin/python3"
LOCAL_ROOT = Path(__file__).resolve().parent
EXCLUDE = {"results", "validation", "__pycache__", ".git", ".vscode", "server.local.json", ".env"}


def connect():
    if not HOST or not USER:
        raise ValueError("请先配置 server.local.json 或 V2X_SERVER_HOST / V2X_SERVER_USER")
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(HOST, PORT, USER, PWD, timeout=20,
                   look_for_keys=False, allow_agent=False)
    return client


def run(client, command, timeout=600, stream=False):
    """执行命令；stream=True 用于长任务（这里仅短命令）。"""
    stdin, stdout, stderr = client.exec_command(command, timeout=timeout,
                                                get_pty=False)
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    code = stdout.channel.recv_exit_status()
    return code, out, err


def probe():
    client = connect()
    try:
        code, out, err = run(client, """
echo "=== OS ==="; cat /etc/os-release 2>/dev/null | head -2
echo "=== CPU ==="; nproc; grep -m1 'model name' /proc/cpuinfo
echo "=== MEM ==="; free -h | head -2
echo "=== DISK ==="; df -h $HOME | tail -1
echo "=== PYTHON ==="; which python3; python3 --version; which pip3 || which pip
echo "=== GPU ==="; nvidia-smi --query-gpu=name,memory.total --format=csv,noheader 2>/dev/null || echo "无 nvidia-smi（不影响，本任务纯 CPU）"
echo "=== EXISTING ==="; ls -d ~/* 2>/dev/null | head -20
""")
        print(out or err)
    finally:
        client.close()


def push():
    """打包项目（排除 results 等）并上传解压。"""
    archive = LOCAL_ROOT / "_server_push.tar.gz"
    with tarfile.open(archive, "w:gz") as tar:
        for item in sorted(LOCAL_ROOT.iterdir()):
            if item.name in EXCLUDE or item.name == archive.name:
                continue
            tar.add(item, arcname=item.name)
    print(f"本地包：{archive} ({archive.stat().st_size // 1024} KB)")
    client = connect()
    try:
        run(client, f"mkdir -p {REMOTE_DIR}")
        sftp = client.open_sftp()
        sftp.put(str(archive), f"{REMOTE_DIR}/_server_push.tar.gz")
        sftp.close()
        code, out, err = run(client, f"cd {REMOTE_DIR} && tar xzf _server_push.tar.gz && ls")
        print(out or err)
        print(f"已上传并解压到 {REMOTE_DIR}")
    finally:
        client.close()
    archive.unlink(missing_ok=True)


def setup():
    client = connect()
    try:
        code, out, err = run(client, (
            f"cd {REMOTE_DIR} && P={PYS} && $P --version && "
            # 服务器 pip 默认指向清华镜像（403 不可用），本次安装临时用官方源，不改共享配置
            "$P -m pip install -q -i https://pypi.org/simple 'eclipse-sumo==1.27.1' "
            "'traci==1.27.1' 'sumolib==1.27.1' 2>&1 | tail -3; "
            "SP=$($P -c \"import sysconfig;print(sysconfig.get_paths()['purelib'])\"); "
            "echo SP=$SP; ls -d $SP/sumo; "
            "$SP/sumo/bin/sumo --version | head -1; "
            "$P -c \"import sys;sys.path.insert(0,'.');"
            "from controllers.group1_centralized import CentralizedController;"
            "print('controller import OK')\""),
            timeout=900)
        print(out, err, sep="")
        if code != 0:
            sys.exit(f"setup 失败（exit {code}）")
    finally:
        client.close()


def start():
    client = connect()
    try:
        code, out, err = run(client, "pgrep -af 'resume_formal|run_experiments' || true")
        if any("python" in line for line in out.splitlines()):
            print("已在运行：", out.strip())
            return
        # 启动器：已有批次则断点续跑，否则新建正式批次；nohup 独立于 SSH 会话
        launcher = f"""#!/bin/bash
cd {REMOTE_DIR} || exit 1
P={PYS}
SP=$($P -c "import sysconfig;print(sysconfig.get_paths()['purelib'])")
export SUMO_HOME=$SP/sumo
echo "python: $($P --version)"; echo "SUMO_HOME=$SUMO_HOME"
if compgen -G 'results/formal/batch_*/batch_plan.json' > /dev/null; then
    $P resume_formal.py
else
    $P run_experiments.py --formal --controllers group1
fi
echo "EXIT_CODE=$?"
"""
        sftp = client.open_sftp()
        with sftp.file(f"{REMOTE_DIR}/run_batch.sh", "w") as fh:
            fh.write(launcher)
        sftp.close()
        run(client, f"chmod +x {REMOTE_DIR}/run_batch.sh")
        # < /dev/null 断开后台进程对 SSH 通道 stdin 的继承，否则 exec 读不到 EOF 会挂起
        code, out, err = run(client,
                             f"cd {REMOTE_DIR} && nohup bash run_batch.sh > batch.log 2>&1 < /dev/null & echo launched")
        print(out or err)
        time.sleep(3)
        status()
    finally:
        client.close()


def status():
    client = connect()
    try:
        code, out, err = run(client, (
            f"cd {REMOTE_DIR} && (pgrep -af 'resume_formal' || echo '进程未运行') && "
            "echo '=== 日志尾部 ===' && tail -15 batch.log 2>/dev/null && "
            "echo '=== 已完成轮次 ===' && find results -name summary.json 2>/dev/null | wc -l"))
        print(out or err)
    finally:
        client.close()


def pull():
    client = connect()
    try:
        sftp = client.open_sftp()
        local = LOCAL_ROOT / "results" / "formal_server"
        local.mkdir(parents=True, exist_ok=True)
        # 递归下载批测目录
        def walk(remote, target):
            target.mkdir(parents=True, exist_ok=True)
            for entry in sftp.listdir_attr(remote):
                rpath = f"{remote}/{entry.filename}"
                if stat_is_dir(entry):
                    walk(rpath, target / entry.filename)
                else:
                    sftp.get(rpath, str(target / entry.filename))
        code, out, err = run(client, f"cd {REMOTE_DIR} && find results/formal -maxdepth 1 -type d -name 'batch_*' | sort | tail -1")
        batch = out.strip()
        if not batch:
            print("服务器上还没有批测目录")
            return
        walk(f"{REMOTE_DIR}/{batch}", local / Path(batch).name)
        sftp.close()
        print(f"已下载 {batch} -> {local / Path(batch).name}")
    finally:
        client.close()


def stat_is_dir(entry):
    import stat as stat_mod
    return stat_mod.S_ISDIR(entry.st_mode)


def exec_cmd(command):
    # 兼容 b64: 前缀：绕过 Windows PowerShell 传参时对空格/引号的拆分
    if command.startswith("b64:"):
        import base64
        command = base64.b64decode(command[4:]).decode("utf-8")
    client = connect()
    try:
        code, out, err = run(client, command, timeout=1200)
        print(out)
        if err:
            print("[stderr]", err, file=sys.stderr)
        if code:
            sys.exit(code)
    finally:
        client.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    for name in ("probe", "push", "setup", "start", "status", "pull"):
        sub.add_parser(name)
    p = sub.add_parser("exec")
    p.add_argument("command")
    args = parser.parse_args()
    if args.cmd == "exec":
        exec_cmd(args.command)
    else:
        globals()[args.cmd]()


if __name__ == "__main__":
    main()
