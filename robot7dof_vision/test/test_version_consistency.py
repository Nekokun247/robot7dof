"""Prevent stale version reporting after a package release."""
import ast
from pathlib import Path
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET


class TestVersionConsistency(unittest.TestCase):
    def test_package_and_engine_cli_versions_match(self):
        root = Path(__file__).resolve().parents[1]
        package_version = ET.parse(root / "package.xml").getroot().findtext("version")
        setup_ast = ast.parse((root / "setup.py").read_text(encoding="utf-8"))
        versions = [
            ast.literal_eval(keyword.value)
            for node in ast.walk(setup_ast)
            if isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "setup"
            for keyword in node.keywords
            if keyword.arg == "version"
        ]
        self.assertEqual(versions, [package_version])
        cli_version = subprocess.check_output(
            [sys.executable, "-m", "robot7dof_vision.vision_engine", "--version"],
            cwd=root, text=True,
        ).strip()
        self.assertEqual(cli_version, package_version)


if __name__ == "__main__":
    unittest.main()
