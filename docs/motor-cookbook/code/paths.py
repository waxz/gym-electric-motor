"""Where the demos find their data: $MOTOR_COOKBOOK_DATA first, then the cookbook's data/ folder. Returns the first
existing path, else the location in data/ (the demo then prints "skipped")."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
_BASES = [os.environ.get("MOTOR_COOKBOOK_DATA"), os.path.join(HERE, "..", "data")]


def data_path(rel: str) -> str:
    for base in _BASES:
        if base and os.path.exists(os.path.join(base, rel)):
            return os.path.normpath(os.path.join(base, rel))
    return os.path.normpath(os.path.join(HERE, "..", "data", rel))
