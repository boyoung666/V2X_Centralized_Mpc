"""Windows 独立 SUMO 安装路径和自带 TraCI 接口检查。"""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sumo_runtime import resolve_sumo_binary


class WindowsEnvironmentTests(unittest.TestCase):
    def test_explicit_sumo_home_wins_over_python_package_and_path(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "独立 SUMO"
            (root / "bin").mkdir(parents=True)
            binary = root / "bin" / ("sumo.exe" if os.name == "nt" else "sumo")
            binary.touch()
            with patch.dict(os.environ, {"SUMO_HOME": str(root)}), patch("sumo_runtime.importlib.util.find_spec") as package:
                self.assertEqual(Path(resolve_sumo_binary()), binary)
                package.assert_not_called()

    def test_invalid_sumo_home_has_clear_error_without_silent_fallback(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {"SUMO_HOME": directory}):
            with self.assertRaisesRegex(FileNotFoundError, "SUMO_HOME"):
                resolve_sumo_binary()

    @unittest.skipUnless(os.name == "nt", "学生统一使用 Windows")
    def test_standard_windows_installation_is_found_without_path_configuration(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "Program Files" / "Eclipse" / "Sumo"
            (root / "bin").mkdir(parents=True)
            binary = root / "bin" / "sumo.exe"
            binary.touch()
            environment = {"SUMO_HOME": "", "ProgramFiles": str(root.parents[1]), "ProgramFiles(x86)": ""}
            with patch.dict(os.environ, environment), patch("sumo_runtime.importlib.util.find_spec", return_value=None):
                self.assertEqual(Path(resolve_sumo_binary()), binary)

    def test_sumo_tools_can_load_traci_without_pip_or_conda(self):
        with tempfile.TemporaryDirectory() as directory:
            tools = Path(directory) / "tools"
            (tools / "traci").mkdir(parents=True)
            (tools / "traci" / "__init__.py").write_text("marker = 'from-sumo-tools'\n", encoding="utf-8")
            # 在隔离子进程中验证，不污染后续真实 SUMO 回归的模块缓存。
            source = Path(__file__).resolve().parents[1]
            code = f"import sys;sys.path.insert(0, {str(source)!r});from sumo_runtime import load_traci;assert load_traci().marker == 'from-sumo-tools'"
            environment = {**os.environ, "SUMO_HOME": directory}
            subprocess.run([sys.executable, "-I", "-c", code], env=environment, check=True, timeout=30)


if __name__ == "__main__":
    unittest.main()
