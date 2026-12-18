"""Portable sweep regression tests. No MATLAB, WSL or private data."""
from pathlib import Path
import json
import shutil
import tempfile
import unittest
from unittest.mock import patch

import pandas as pd

import x6pro_tau_replay as replay


class PortableSweepTests(unittest.TestCase):
    def test_reproduce_without_logs(self):
        with tempfile.TemporaryDirectory(prefix="tau test ") as folder:
            with patch.object(replay, "ROOT", Path(folder) / "tracking_test"):
                # The model revision is read relative to the repository.
                project = Path(folder) / "config"
                project.mkdir()
                shutil.copyfile(replay.BASE.parents[2] / "config/project.json", project / "project.json")
                out = replay.reproduce()
            for file in ("turn_tau_samples.csv", "turn_tau_summary.csv"):
                actual = pd.read_csv(out / file)
                expected = pd.read_csv(replay.PUBLISHED / file)
                pd.testing.assert_frame_equal(actual, expected, rtol=0, atol=1e-7)
            page = (out / "turn_tau.html").read_text(encoding="utf-8")
            self.assertNotIn("@@DATA@@", page)
            data = json.JSONDecoder().raw_decode(page.split("const D=", 1)[1])[0]
            self.assertEqual([r["case"] for r in data["tau"]["rows"]], ["F", "35", "50", "70", "100"])

    def test_relative_lists(self):
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder).resolve()
            campaign = directory / "campaign"
            campaign.mkdir()
            runs = campaign / "tau_runs.txt"
            runs.write_text("archive:35\n../50\n../70\n../100\n", encoding="utf-8-sig")
            self.assertEqual(replay.read_list(campaign), [None, directory/"50", directory/"70", directory/"100"])
            runs.write_text("archive:35\n../50\n../50\n../100\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                replay.read_list(campaign)

    def test_corrupt_baseline(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder) / "copy"
            shutil.copytree(replay.BASE, base)
            (base / "35ms.npz").write_bytes(b"truncated")
            with patch.object(replay, "BASE", base), self.assertRaisesRegex(ValueError, "35 ms"):
                replay.check_baseline()
