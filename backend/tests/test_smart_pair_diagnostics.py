# Parallax3D - drone photogrammetry for Windows
# Copyright (C) 2026 Parallax3D Team, IIT Roorkee
# SPDX-License-Identifier: AGPL-3.0-or-later
import ast
import json
import logging
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from scipy import spatial

from opendm.matching_diagnostics import export_matching_diagnostics


class SmartPairDiagnosticsTest(unittest.TestCase):
    def test_export_counts_and_pruning(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "reports").mkdir()
            (root / "config.yaml").write_text("matching_prune_far_pairs: true\n")
            pairs = {
                "a::b": {"pair_status": "OK", "verified_matches": 100},
                "a::c": {"pair_status": "LOW_RAW_MATCHES"},
                "b::c": {"pair_status": "LOW_INLIER_RATIO"},
            }
            (root / "reports" / "matches.json").write_text(json.dumps({
                "pair_reports": pairs, "num_pairs_pruned_far": 7,
                "pairs_selected_for_matching": 3, "wall_time": 12.5,
            }))
            with patch("opendm.matching_diagnostics.log.ODM_INFO"):
                summary = export_matching_diagnostics(directory)
            self.assertEqual(summary["total_verified_pairs"], 1)
            self.assertEqual(summary["total_failed_pairs"], 1)
            self.assertEqual(summary["total_rejected_pairs"], 1)
            self.assertEqual(summary["success_rate_percent"], 33.33)
            self.assertEqual(summary["pair_selection"]["num_pairs_pruned_far"], 7)
            saved = json.loads((root / "stats" / "feature_matching_summary.json").read_text())
            self.assertEqual(saved, summary)

    def test_missing_report_has_no_success_rate(self):
        with tempfile.TemporaryDirectory() as directory:
            (Path(directory) / "config.yaml").write_text("{}")
            with patch("opendm.matching_diagnostics.log.ODM_INFO"):
                summary = export_matching_diagnostics(directory)
            self.assertFalse(summary["pair_diagnostics_available"])
            self.assertIsNone(summary["success_rate_percent"])

    def test_pruning_preserves_connectivity_and_gps_neighbors(self):
        # Load the pure selection functions without native OpenSfM bindings.
        source = Path(__file__).resolve().parents[1] / "SuperBuild/install/bin/opensfm/opensfm/pairs_selection.py"
        tree = ast.parse(source.read_text(encoding="utf-8-sig"))
        functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                     and node.name in {"candidate_graph_stats", "prune_far_pairs"}]
        module = ast.Module(body=[ast.ImportFrom(module="__future__", names=[ast.alias(name="annotations")], level=0)] + functions, type_ignores=[])
        namespace = {
            "np": np, "spatial": spatial, "logger": logging.getLogger(__name__),
            "PRUNE_NEIGHBOURHOOD_K": 8, "PRUNE_DISTANCE_FACTOR": 2.5,
            "has_gps_info": lambda exif: exif is not None,
            "get_gps_point": lambda exif, reference: (exif, 0),
        }
        exec(compile(ast.fix_missing_locations(module), str(source), "exec"), namespace)
        prune = namespace["prune_far_pairs"]
        images = [str(i) for i in range(20)]
        exifs = {im: np.array([i if i < 10 else i + 100, 0, 0]) for i, im in enumerate(images)}
        chain = {(images[i], images[i + 1]) for i in range(19)}
        far = (images[0], images[-1])
        kept, removed = prune(chain | {far}, chain, images, exifs, None)
        self.assertEqual(kept, chain)
        self.assertEqual(removed, 1)
        kept, removed = prune(chain, set(), images, exifs, None)
        self.assertEqual(kept, chain)
        self.assertEqual(removed, 0)
        exifs[images[0]] = None
        self.assertEqual(prune(chain | {far}, chain, images, exifs, None), (chain | {far}, 0))


if __name__ == "__main__":
    unittest.main()
