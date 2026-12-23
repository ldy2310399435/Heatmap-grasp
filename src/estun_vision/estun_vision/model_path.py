"""Resolve local model files without depending on a particular user's paths."""

import os
from pathlib import Path


DEFAULT_MODEL_PATH = "yoloPT(czx)/best(4).pt"


def resolve_model_path(model_path: str) -> Path:
    """Find a local model from an absolute path, the cwd, or workspace ancestors.

    Walking the module's parents supports both a source checkout and colcon's
    installed Python package layout. Missing files fail before YOLO can try to
    interpret a model name as a download request.
    """
    if not model_path.strip():
        raise RuntimeError("model_path must name an existing local model file.")
    requested = Path(os.path.expandvars(model_path)).expanduser()
    if requested.is_absolute():
        candidates = [requested]
    else:
        candidates = [Path.cwd() / requested]
        candidates.extend(parent / requested for parent in Path(__file__).resolve().parents)

    checked = []
    for candidate in candidates:
        candidate = candidate.resolve()
        if candidate in checked:
            continue
        checked.append(candidate)
        if candidate.is_file():
            return candidate

    locations = "\n  ".join(str(path) for path in checked)
    raise RuntimeError(
        f"YOLO model file does not exist: {model_path}\nChecked:\n  {locations}\n"
        "Keep the weights beside the workspace source, or pass an absolute "
        "model_path:=/path/to/model.pt."
    )
