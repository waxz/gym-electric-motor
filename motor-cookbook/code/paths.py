"""Where the demos find their data: $MOTOR_COOKBOOK_DATA, then motor-cookbook/data/, then the robot_world data/
folder next to the cookbook (../../data). Returns the first existing path, else the cookbook location."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
_BASES = [os.environ.get("MOTOR_COOKBOOK_DATA"), os.path.join(HERE, "..", "data"), os.path.join(HERE, "..", "..", "data")]
_EXTRA = {   # files that live elsewhere in robot_world
    "anydrive/sea_params_anydrive_grandtour.json": os.path.join(HERE, "..", "..", "real2sim",
                                                                "sea_params_anydrive_grandtour.json"),
}


def data_path(rel: str) -> str:
    for base in _BASES:
        if base and os.path.exists(os.path.join(base, rel)):
            return os.path.normpath(os.path.join(base, rel))
    if rel in _EXTRA and os.path.exists(_EXTRA[rel]):
        return os.path.normpath(_EXTRA[rel])
    return os.path.normpath(os.path.join(HERE, "..", "data", rel))
