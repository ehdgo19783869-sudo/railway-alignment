"""프리셋 파일 읽기 (presets\\설계기준.toml, presets\\차량.toml)."""
import tomllib
from pathlib import Path

PRESET_DIR = Path(__file__).resolve().parents[1] / "presets"


def load_presets(path):
    try:
        with open(path, "rb") as f:
            return tomllib.load(f).get("preset", [])
    except Exception:
        return []


def load_train_presets():
    return load_presets(PRESET_DIR / "차량.toml")


def load_criteria_presets():
    return load_presets(PRESET_DIR / "설계기준.toml")
