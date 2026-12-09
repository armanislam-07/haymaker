"""Train a box-versus-chair classifier on ScanObjectNN point clouds."""

from pathlib import Path

import h5py
import joblib
import numpy as np
from sklearn.ensemble import RandomForestClassifier


SCRIPT_DIR = Path(__file__).resolve().parent
DATA_DIR = SCRIPT_DIR / "training_data" / "h5_files" / "main_split_nobg"
MODEL_PATH = SCRIPT_DIR / "box_chair_random_forest.joblib"
# Zero-based class order published by ScanObjectNN.
CLASS_NAMES = {2: "box", 4: "chair"}
FEATURE_NAMES = (
    "shortest_to_longest_extent",
    "middle_to_longest_extent",
    "smallest_variance_fraction",
    "middle_variance_fraction",
    "median_radius_over_max_extent",
    "p90_radius_over_max_extent",
    "occupied_voxel_fraction",
)


def shape_features(xyz):
    """Return seven dimensionless measurements for one (N, 3) cloud."""
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or len(xyz) == 0:
        raise ValueError("Expected a nonempty (N, 3) XYZ array")
    if not np.isfinite(xyz).all():
        raise ValueError("XYZ coordinates must be finite")

    extents = np.ptp(xyz, axis=0)
    longest = extents.max()
    if longest == 0:
        return np.zeros(len(FEATURE_NAMES))

    centered = (xyz - xyz.mean(axis=0)) / longest
    variances = np.linalg.eigvalsh(centered.T @ centered).clip(min=0)
    radius = np.linalg.norm(centered, axis=1)

    # Fit a 4 x 4 x 4 grid around the object, preserving its proportions.
    grid_size = 4
    scaled = (xyz - xyz.min(axis=0)) / longest
    cells = (scaled * grid_size).astype(int).clip(0, grid_size - 1)
    cell_ids = np.ravel_multi_index(cells.T, (grid_size,) * 3)
    occupied_fraction = np.count_nonzero(np.bincount(cell_ids)) / grid_size**3

    return np.array([
        *(np.sort(extents)[:2] / longest),
        *(variances[:2] / variances.sum()),
        *np.percentile(radius, [50, 90]),
        occupied_fraction,
    ])


def load_split(path):
    with h5py.File(path, "r") as dataset:
        xyz = dataset["data"][:, :, :3]
        labels = dataset["label"][:]
        print(f"{path.name} data shape: {dataset['data'].shape}")
        print(f"{path.name} label shape: {labels.shape}")
    return xyz, labels.ravel()


def feature_matrix(clouds):
    return np.vstack([shape_features(cloud) for cloud in clouds])


def show_example(cloud):
    """Print two point-cloud projections directly in the terminal."""
    width, height = 28, 12
    shifted = cloud - cloud.min(axis=0)
    longest = shifted.max()
    scaled = shifted / longest if longest else shifted
    print(f"{'XY projection':{width}}  XZ projection")
    views = []
    columns = np.rint(scaled[:, 0] * (width - 1)).astype(int)
    for axis in (1, 2):
        rows = height - 1 - np.rint(scaled[:, axis] * (height - 1)).astype(int)
        view = np.full((height, width), " ")
        view[rows, columns] = "#"
        views.append(view)
    for left, right in zip(*views):
        print("".join(left) + "  " + "".join(right).rstrip())


def main():
    print(f"Dataset: {DATA_DIR}")
    xyz, labels = load_split(DATA_DIR / "training_objectdataset.h5")
    for label, name in CLASS_NAMES.items():
        indices = np.flatnonzero(labels == label)
        if indices.size == 0:
            raise ValueError(f"Training data has no {name} examples with ID {label}")
        index = indices[0]
        print(f"{name} (ID {label}): {indices.size} training objects")
        print(f"  Example at row {index}, first five XYZ points:")
        print(np.array2string(xyz[index, :5], precision=5))
        show_example(xyz[index])

    keep = np.isin(labels, list(CLASS_NAMES))
    model = RandomForestClassifier(n_estimators=200, random_state=42, n_jobs=-1)
    model.fit(feature_matrix(xyz[keep]), labels[keep])
    joblib.dump({
        "model": model,
        "class_names": CLASS_NAMES,
        "feature_names": FEATURE_NAMES,
    }, MODEL_PATH)
    print(f"Saved model to {MODEL_PATH}")

    test_path = DATA_DIR / "test_objectdataset.h5"
    if not test_path.is_file():
        print(f"Evaluation pending: {test_path.name} is missing from {DATA_DIR}")
        return

    test_xyz, test_labels = load_split(test_path)
    for label, name in CLASS_NAMES.items():
        clouds = test_xyz[test_labels == label]
        if len(clouds) == 0:
            print(f"{name}: no examples in the test split")
            continue
        predictions = model.predict(feature_matrix(clouds))
        correct = np.count_nonzero(predictions == label)
        print(f"{name}: {correct}/{len(clouds)} correct ({correct / len(clouds):.1%})")


if __name__ == "__main__":
    main()
