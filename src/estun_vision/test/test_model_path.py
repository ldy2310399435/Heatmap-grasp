"""Offline regression checks for source and installed workspace layouts."""

import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from estun_vision import model_path


class ModelPathTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.weights = self.root / model_path.DEFAULT_MODEL_PATH
        self.weights.parent.mkdir()
        self.weights.write_bytes(b"offline path fixture")

    def test_source_checkout_from_unrelated_working_directory(self):
        module = self.root / "src/estun_vision/estun_vision/model_path.py"
        with patch.object(model_path, "__file__", str(module)), patch.object(
            Path, "cwd", return_value=self.root / "unrelated"
        ):
            self.assertEqual(
                model_path.resolve_model_path(model_path.DEFAULT_MODEL_PATH),
                self.weights.resolve(),
            )

    def test_colcon_installed_package_finds_workspace_weights(self):
        module = self.root / (
            "install/estun_vision/lib/python3.10/site-packages/estun_vision/model_path.py"
        )
        with patch.object(model_path, "__file__", str(module)), patch.object(
            Path, "cwd", return_value=self.root / "unrelated"
        ):
            self.assertEqual(
                model_path.resolve_model_path(model_path.DEFAULT_MODEL_PATH),
                self.weights.resolve(),
            )

    def test_explicit_absolute_path_with_spaces_and_parentheses(self):
        explicit = self.root / "other models/custom (2).pt"
        explicit.parent.mkdir()
        explicit.write_bytes(b"different model")
        self.assertEqual(model_path.resolve_model_path(str(explicit)), explicit.resolve())

    def test_explicit_missing_model_does_not_fall_back_to_default(self):
        missing = self.root / "missing.pt"
        with self.assertRaisesRegex(RuntimeError, "does not exist"):
            model_path.resolve_model_path(str(missing))

    def test_environment_variable_in_explicit_path(self):
        with patch.dict(os.environ, {"ESTUN_TEST_MODEL": str(self.weights)}):
            self.assertEqual(
                model_path.resolve_model_path("${ESTUN_TEST_MODEL}"),
                self.weights.resolve(),
            )


if __name__ == "__main__":
    unittest.main()
