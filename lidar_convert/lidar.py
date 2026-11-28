"""Offline LAS/LAZ comparison in original coordinate units; no registration.

Install: python -m pip install numpy open3d "laspy[lazrs]"
Run: python lidar_convert/lidar.py --no-view
"""

import argparse
from pathlib import Path
import sys
import time

import laspy
import numpy as np
import open3d as o3d


ROOT = Path(__file__).resolve().parents[1]
GRAY = (0.6, 0.6, 0.6)
RED = (1.0, 0.0, 0.0)
GREEN = (0.0, 1.0, 0.0)


def point_cloud(points):
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(points)
    return cloud


def load_scan(path):
    print(f"Loading {path}", flush=True)
    las = laspy.read(path)
    points = np.column_stack((las.x, las.y, las.z))
    if not len(points) or not np.isfinite(points).all():
        raise ValueError(f"{path}: scan must contain finite XYZ points.")
    # Print WKT without requiring pyproj just to inspect the coordinate units.
    wkt = next((v.string for v in las.header.vlrs if hasattr(v, "string")), None)
    print(f"  {len(points):,} points; XYZ bounds {points.min(0)} to {points.max(0)}")
    print(f"  Coordinate system: {wkt or 'unspecified; verify matching units/CRS manually'}")
    return point_cloud(points), wkt


def shared_coverage(before, after):
    """Use XY coverage: changes can extend beyond the other scan's Z bounds."""
    lo = np.maximum(before.get_min_bound()[:2], after.get_min_bound()[:2])
    hi = np.minimum(before.get_max_bound()[:2], after.get_max_bound()[:2])
    if np.any(hi <= lo):
        raise ValueError("Scans have no overlapping XY footprint. Check coordinates/alignment.")
    area = np.prod(hi - lo)
    masks = []
    for name, cloud in (("Before", before), ("After", after)):
        points = np.asarray(cloud.points)
        mask = ((points[:, :2] >= lo) & (points[:, :2] <= hi)).all(axis=1)
        masks.append(mask)
        fraction = area / np.prod(cloud.get_max_bound()[:2] - cloud.get_min_bound()[:2])
        print(f"{name} XY bounding-box overlap: {fraction:.1%}; "
              f"{mask.sum():,}/{len(points):,} points inside shared footprint")
    if not all(mask.any() for mask in masks):
        raise ValueError("Bounding boxes overlap, but a scan has no points in that overlap.")
    print("Bounding-box overlap is a coverage estimate; gaps/occlusions may remain.")
    return masks


def check_alignment(before, after, distances, masks, threshold):
    """Heuristic: require >=50% close matches, residual <= threshold/2,
    and median signed XYZ offset <= threshold/4 in each direction.
    This checks close surfaces without moving either scan; it cannot establish
    semantic correspondence on repeated surfaces or detect all registration errors.
    """
    checks = []
    for name, source, target, dist, mask in zip(
        ("Before -> after", "After -> before"),
        (before, after), (after, before), distances, masks,
    ):
        overlap_dist = dist[mask]
        close = np.flatnonzero(mask & (dist <= threshold))
        fraction = len(close) / mask.sum()
        residual = float(np.median(dist[close])) if len(close) else float("inf")
        # Deterministic sample keeps the diagnostic cheap on million-point scans.
        sample = close[np.linspace(0, len(close) - 1, min(4000, len(close)), dtype=int)]
        tree = o3d.geometry.KDTreeFlann(target)
        source_points, target_points = np.asarray(source.points), np.asarray(target.points)
        offsets = []
        for index in sample:
            _, nearest, _ = tree.search_knn_vector_3d(source_points[index], 1)
            offsets.append(target_points[nearest[0]] - source_points[index])
        offset = np.median(offsets, axis=0) if offsets else np.full(3, np.inf)
        print(f"{name} alignment: {fraction:.1%} within {threshold:g}; "
              f"overlap NN median/p90={np.median(overlap_dist):.4f}/"
              f"{np.percentile(overlap_dist, 90):.4f}; "
              f"close-match median={residual:.4f}; median XYZ offset={offset}")
        checks.append(fraction >= 0.1 and residual <= threshold / 2
                      and np.linalg.norm(offset) <= threshold / 4)
    passed = all(checks)
    print(f"Alignment sanity check: {'PASS' if passed else 'UNCERTAIN'}. "
          "This is a geometric heuristic; inspect stable surfaces in the linked views.")
    return passed


def compare(before, after, threshold, allow_uncertain=False):
    masks = shared_coverage(before, after)
    print("Computing full-resolution nearest-neighbor distances in both directions...", flush=True)
    distances = (
        np.asarray(before.compute_point_cloud_distance(after)),
        np.asarray(after.compute_point_cloud_distance(before)),
    )
    aligned = check_alignment(before, after, distances, masks, threshold)
    if not aligned and not allow_uncertain:
        raise ValueError("Alignment is uncertain. Review stable features/alignment first; "
                         "--allow-uncertain-alignment permits exploratory candidate export/viewing.")
    flagged = []
    for name, dist, coverage in zip(("removals (before)", "additions (after)"), distances, masks):
        raw = dist > threshold
        eligible = raw & coverage
        print(f"Candidate {name}: {raw.sum():,} total; {eligible.sum():,} in shared footprint; "
              f"{(raw & ~coverage).sum():,} outside coverage (excluded from clustering)")
        flagged.append(eligible)
    return flagged


def seeded_highlight(crop, seeds, floor_z, clearance=0.02, radius=0.10):
    """Expand seeds to connected above-floor components inside this crop.

    DBSCAN with min_points=1 gives radius-connected components, so sparsely
    sampled lower sides can connect to the original seeds. Removing the floor
    first prevents it from connecting the box to the surrounding walls.
    """
    points = np.asarray(crop.points)
    eligible = points[:, 2] > floor_z + clearance
    highlighted = np.zeros(len(points), dtype=bool)
    if not (eligible & seeds).any():
        return highlighted
    indices = np.flatnonzero(eligible)
    above_floor = crop.select_by_index(indices)
    labels = np.asarray(above_floor.cluster_dbscan(radius, 1, print_progress=False))
    seeded_labels = np.unique(labels[seeds[indices]])
    highlighted[indices] = np.isin(labels, seeded_labels)
    return highlighted


def select_crops(before, after, flagged, eps, min_points, padding,
                 highlight_floor_z=None, floor_clearance=0.02, highlight_radius=0.10):
    changed = np.concatenate([
        np.asarray(before.points)[flagged[0]], np.asarray(after.points)[flagged[1]],
    ])
    if not len(changed):
        print("No candidate changes in shared coverage; no crops or exports created.")
        return None
    print(f"Clustering {len(changed):,} candidate points (eps={eps:g}, min_points={min_points})...",
          flush=True)
    labels = np.asarray(point_cloud(changed).cluster_dbscan(eps, min_points, print_progress=False))
    valid = labels >= 0
    if not valid.any():
        print("No changed cluster found (all points are DBSCAN noise). "
              "Try increasing --cluster-eps or decreasing --min-points. No exports created.")
        return None
    counts = np.bincount(labels[valid])
    largest = int(counts.argmax())
    selected = changed[labels == largest]
    lo, hi = selected.min(0) - padding, selected.max(0) + padding
    box = o3d.geometry.AxisAlignedBoundingBox(lo, hi)
    print(f"Largest of {len(counts):,} clusters: {len(selected):,} points; "
          f"noise: {(~valid).sum():,}. Shared padded XYZ box: {lo} to {hi}")
    crops = []
    for name, cloud, mask, color in zip(
        ("Before", "After"), (before, after), flagged, (RED, GREEN),
    ):
        indices = np.asarray(box.get_point_indices_within_bounding_box(cloud.points), dtype=int)
        if not len(indices):
            print(f"{name} crop is empty in the selected shared box. "
                  "Increase --padding or check scan coverage; no exports created.")
            return None
        crop = cloud.select_by_index(indices)
        seeds = mask[indices]
        highlighted = (seeds if highlight_floor_z is None else seeded_highlight(
            crop, seeds, highlight_floor_z, floor_clearance, highlight_radius,
        ))
        colors = np.tile(GRAY, (len(indices), 1))
        colors[highlighted] = color
        crop.colors = o3d.utility.Vector3dVector(colors)
        crops.append(crop)
        print(f"{name} crop: {len(indices):,} points; "
              f"{seeds.sum():,} original change seeds; "
              f"{highlighted.sum():,} total highlighted; {(~highlighted).sum():,} gray context")
        if highlight_floor_z is not None:
            if highlighted.any():
                print(f"  Highlight Z range: {np.asarray(crop.points)[highlighted, 2].min():g} to "
                      f"{np.asarray(crop.points)[highlighted, 2].max():g}")
            else:
                print("  No above-floor components contain change seeds; crop remains gray.")
    return crops


def export_crops(crops, output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)
    for name, crop in zip(("before.ply", "after.ply"), crops):
        path = output_dir / name
        if not o3d.io.write_point_cloud(str(path), crop, write_ascii=False, compressed=False):
            raise OSError(f"Failed to write {path}")
        print(f"Exported {path} (original XYZ coordinates, RGB colors)", flush=True)


def show_crops(crops, names, seconds=0):
    """Two adjacent Open3D windows; changing either camera updates its partner."""
    viewers = []

    def camera(viewer):
        return viewer.get_view_control().convert_to_pinhole_camera_parameters()

    def same_camera(a, b):
        return (np.allclose(a.extrinsic, b.extrinsic, rtol=0, atol=1e-8)
                and np.allclose(a.intrinsic.intrinsic_matrix, b.intrinsic.intrinsic_matrix,
                                rtol=0, atol=1e-8))

    def copy_camera(source, target):
        if not target.get_view_control().convert_from_pinhole_camera_parameters(
            source, allow_arbitrary=True,
        ):
            raise RuntimeError("Open3D could not synchronize the viewer cameras.")

    try:
        # Give both controllers the same scene bounds, including on reset (R).
        lo = np.minimum(crops[0].get_min_bound(), crops[1].get_min_bound())
        hi = np.maximum(crops[0].get_max_bound(), crops[1].get_max_bound())
        bounds = o3d.geometry.AxisAlignedBoundingBox(lo, hi)
        for i, (crop, name) in enumerate(zip(crops, names)):
            viewer = o3d.visualization.Visualizer()
            viewers.append(viewer)
            title = f"{'Before' if i == 0 else 'After'}: {name} | " + (
                "red = candidate removals" if i == 0 else "green = candidate additions")
            if not viewer.create_window(title, width=800, height=650, left=20 + 820 * i, top=60):
                raise RuntimeError("Open3D could not create the 3D windows (display/OpenGL unavailable).")
            if not viewer.add_geometry(crop):
                raise RuntimeError("Open3D could not add the crop to the viewer.")
            # Temporary corner points establish identical bounds without drawing extra geometry.
            extent = point_cloud(np.asarray(bounds.get_box_points()))
            viewer.add_geometry(extent)
            viewer.remove_geometry(extent, reset_bounding_box=False)
            viewer.get_render_option().point_size = 2.0
            viewer.get_render_option().background_color = np.array([0.08, 0.08, 0.08])
        copy_camera(camera(viewers[0]), viewers[1])
        previous = [camera(v) for v in viewers]
        print("3D viewer opened: linked side-by-side views; gray = context. "
              "Drag to rotate, wheel to zoom, Shift+drag to pan. "
              "Inspect stable surfaces before treating candidates as changes. Close either window to exit.",
              flush=True)
        start = time.monotonic()
        while True:
            if not all(v.poll_events() for v in viewers):
                break
            current = [camera(v) for v in viewers]
            for i in (0, 1):
                if not same_camera(current[i], previous[i]):
                    copy_camera(current[i], viewers[1 - i])
                    break
            previous = [camera(v) for v in viewers]
            for viewer in viewers:
                viewer.update_renderer()
            if seconds and time.monotonic() - start >= seconds:
                break
            time.sleep(0.01)
        return True
    except RuntimeError as error:
        print(f"Viewer unavailable: {error} Exports are already saved.", file=sys.stderr)
        return False
    finally:
        for viewer in viewers:
            viewer.destroy_window()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    # Prefer the original dated filenames; supplied undated samples are a fallback.
    samples = ROOT / "sample data"
    before = samples / "2018_scan.las"
    after = samples / "2022_scan.laz"
    parser.add_argument("--before", type=Path, default=before if before.exists() else samples / "scan1.las")
    parser.add_argument("--after", type=Path, default=after if after.exists() else samples / "scan2.las")
    parser.add_argument("--threshold", type=float, default=0.5)
    parser.add_argument("--cluster-eps", type=float, default=1.0)
    parser.add_argument("--min-points", type=int, default=20)
    parser.add_argument("--padding", type=float, default=5.0)
    parser.add_argument("--highlight-floor-z", type=float, default=None, metavar="Z",
                        help="Opt in to highlighting seeded above-floor components at floor Z")
    parser.add_argument("--highlight-floor-clearance", type=float, default=0.02,
                        help="Exclude Z <= floor Z + clearance from highlight clustering (default: 0.02)")
    parser.add_argument("--highlight-radius", type=float, default=0.10,
                        help="Above-floor component connection radius (default: 0.10 coordinate units)")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "comparison_output")
    parser.add_argument("--no-view", action="store_true", help="Compare/export without opening windows")
    parser.add_argument("--viewer-seconds", type=float, default=0,
                        help="Auto-close viewer after N seconds (0 waits for user)")
    parser.add_argument("--allow-uncertain-alignment", action="store_true",
                        help="Export/view exploratory candidates even if alignment checks are uncertain")
    args = parser.parse_args(argv)
    positive = ("threshold", "cluster_eps", "highlight_radius")
    for name in (*positive, "padding", "viewer_seconds", "highlight_floor_clearance"):
        value = getattr(args, name)
        if not np.isfinite(value) or value < 0 or (name in positive and value == 0):
            parser.error(f"--{name.replace('_', '-')} must be finite and "
                         f"{'positive' if name in positive else 'nonnegative'}")
    if args.highlight_floor_z is not None and not np.isfinite(args.highlight_floor_z):
        parser.error("--highlight-floor-z must be finite")
    if args.min_points < 1:
        parser.error("--min-points must be at least 1")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        before, before_wkt = load_scan(args.before)
        after, after_wkt = load_scan(args.after)
        if before_wkt and after_wkt and before_wkt != after_wkt:
            raise ValueError("Scan coordinate-system metadata differs. Verify CRS/units before comparing.")
        flagged = compare(before, after, args.threshold, args.allow_uncertain_alignment)
        if args.highlight_floor_z is not None:
            print(f"Seeded highlight mode: floor Z={args.highlight_floor_z:g}; "
                  f"clearance={args.highlight_floor_clearance:g}; "
                  f"connection radius={args.highlight_radius:g} (coordinate units). "
                  "Nearest-neighbor detection and crop selection are unchanged.")
        crops = select_crops(before, after, flagged, args.cluster_eps, args.min_points, args.padding,
                             args.highlight_floor_z, args.highlight_floor_clearance, args.highlight_radius)
        if crops is None:
            print("Any files from earlier runs in the output directory have not been updated.")
            return 0
        export_crops(crops, args.output_dir)
        if args.no_view:
            print("3D viewer skipped (--no-view).")
        elif not show_crops(crops, (args.before.name, args.after.name), args.viewer_seconds):
            return 2
        return 0
    except (OSError, ValueError, RuntimeError, laspy.errors.LaspyException) as error:
        print(f"Comparison failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
