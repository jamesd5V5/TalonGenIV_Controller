"""Every module imports: catches a syntax error in a file no other test touches (the hub, the CLI)."""

import importlib
import pkgutil
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


class ImportTests(unittest.TestCase):
    def test_every_module_imports(self):
        names = ["cli", "session", "executive", "fleet", "fleet_hub"]
        for package in ("behaviors", "functions", "link", "telemetry", "tools"):
            names += [f"{package}.{m.name}" for m in pkgutil.iter_modules([str(ROOT / package)])]
        for name in names:
            with self.subTest(module=name):
                importlib.import_module(name)


if __name__ == "__main__":
    unittest.main()
