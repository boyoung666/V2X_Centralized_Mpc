"""教师维护工具：由节点 / 道路 / 连接源文件重建路网。"""
import argparse
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config import Config
from sumo_runtime import resolve_sumo_binary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="教师维护：重建路网，学生无需执行。")
    parser.add_argument("--output", type=Path, default=Config.NET_DIR / "corridor.net.xml")
    args = parser.parse_args()
    binary = Path(resolve_sumo_binary()).with_name("netconvert.exe" if sys.platform == "win32" else "netconvert")
    subprocess.run([str(binary), "--node-files", str(Config.NET_DIR / "corridor.nod.xml"),
                    "--edge-files", str(Config.NET_DIR / "corridor.edg.xml"),
                    "--connection-files", str(Config.NET_DIR / "corridor.con.xml"),
                    "--output-file", str(args.output.resolve())], check=True)
