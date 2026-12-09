"""Classify the green-highlighted points in the room comparison export."""

import joblib
import numpy as np

from train_classifier import MODEL_PATH, SCRIPT_DIR, shape_features


PLY_PATH = SCRIPT_DIR.parent / "comparison_output" / "room" / "after.ply"
VERTEX_FIELDS = [
    b"property double x",
    b"property double y",
    b"property double z",
    b"property uchar red",
    b"property uchar green",
    b"property uchar blue",
]
VERTEX_DTYPE = np.dtype([
    ("x", "<f8"), ("y", "<f8"), ("z", "<f8"),
    ("red", "u1"), ("green", "u1"), ("blue", "u1"),
])


def load_green_xyz(path):
    """Read pure-green vertices from the binary XYZ/RGB export."""
    with path.open("rb") as ply:
        header = []
        for line in ply:
            line = line.strip()
            if line == b"end_header":
                break
            if not line.startswith((b"comment ", b"obj_info ")):
                header.append(line)
        else:
            raise ValueError(f"Missing PLY header terminator in {path}")

        if (header[:2] != [b"ply", b"format binary_little_endian 1.0"]
                or len(header) < 3 or not header[2].startswith(b"element vertex ")
                or header[3:] != VERTEX_FIELDS):
            raise ValueError(f"Expected a binary little-endian XYZ/RGB vertex export in {path}")

        count = int(header[2].split()[-1])
        vertices = np.fromfile(ply, dtype=VERTEX_DTYPE, count=count)
        if len(vertices) != count:
            raise ValueError(f"Incomplete vertex data in {path}")

    green = ((vertices["red"] == 0) & (vertices["green"] == 255)
             & (vertices["blue"] == 0))
    highlighted = vertices[green]
    if not len(highlighted):
        raise ValueError(f"No green-highlighted vertices in {path}")
    return np.column_stack([highlighted[axis] for axis in ("x", "y", "z")])


def main():
    xyz = load_green_xyz(PLY_PATH)
    bundle = joblib.load(MODEL_PATH)
    model = bundle["model"]
    class_names = bundle["class_names"]
    scores = model.predict_proba(shape_features(xyz).reshape(1, -1))[0]
    predicted_id = model.classes_[scores.argmax()]

    print(f"Green points used: {len(xyz):,}")
    print(f"Predicted label: {class_names[predicted_id]}")
    for label, score in zip(model.classes_, scores):
        print(f"{class_names[label]} score: {score:.2%}")


if __name__ == "__main__":
    main()
