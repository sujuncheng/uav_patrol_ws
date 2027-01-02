"""Exercise the visual pipeline even when the operator has selected fixed flight."""
import os
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import yaml

from patrol_mission.parameters import read


class VisualCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        # Isolate subprocesses too. Never toggle the operator's live YAML.
        source = Path(__file__).resolve().parents[1]/"config"
        cls._visual = TemporaryDirectory(prefix="patrol visual ")
        root = Path(cls._visual.name)
        for file in source.glob("*.yaml"):
            if file.name == "fixed.yaml":
                opts = read(file)
                (root/file.name).write_text(yaml.safe_dump(dict(opts, enabled=False), sort_keys=False))
            else:
                shutil.copy2(file, root/file.name)
        cls._environment = patch.dict(os.environ, PATROL_CONFIG_DIR=str(root))
        cls._environment.start()

    @classmethod
    def tearDownClass(cls):
        cls._environment.stop()
        cls._visual.cleanup()
        super().tearDownClass()
