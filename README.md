# Overall 

## System Design

![System Design](./docs/system_design.png)


## Offline LiDAR comparison

The MVP lives in `lidar_convert/lidar.py`. It reads aligned LAS/LAZ scans,
computes full-resolution nearest-neighbor distances in both directions, and
reports candidate removals (before) and additions (after) separately. It does
not register scans or classify objects.

Install dependencies and run from the repository root:

```powershell
python -m pip install numpy open3d "laspy[lazrs]"
python lidar_convert/lidar.py
```

By default it uses `sample data/2018_scan.las` and `sample data/2022_scan.laz`.
When those filenames are absent, it uses `scan1.las` as before and `scan2.las`
as after. The supplied undated samples' acquisition years are unknown.
Default paths resolve relative to the repository, so the script also works from
another working directory. Specify another pair explicitly:

```powershell
python lidar_convert/lidar.py --before "sample data/2018_scan.las" --after "sample data/2022_scan.laz"
python lidar_convert/lidar.py --no-view
```

The starting distance threshold is `0.5` **coordinate units**. The supplied
samples specify US survey feet. Defaults are `--cluster-eps 1.0`,
`--min-points 20`, and `--padding 5.0`; distances and padding are never converted.

Before reporting candidates, the script checks XY bounding-box overlap and
nearest-neighbor residuals/median signed offsets on likely stable surfaces in
both directions. An uncertain alignment stops the default run;
`--allow-uncertain-alignment` enables exploratory export/viewing. This diagnostic
requires at least 50% of overlap points within the threshold in each direction,
close-match median distance at most half the threshold, and median offset-vector
length at most one quarter of the threshold. It is a heuristic, not proof of
registration: check matching stable surfaces in the
linked views before interpreting differences. Scan density, occlusion, gaps,
and vegetation can also produce candidates. Bounding-box overlap cannot detect
all coverage gaps. Points outside the shared XY footprint are reported but
excluded from cluster selection.

DBSCAN clusters the combined additions/removals. The largest cluster by point
count defines one padded XYZ bounding box, used to crop **both original scans**.
All candidate points inside each crop are colored, including nearby clusters;
surrounding points remain gray. No changes, all-noise clustering, or either crop
being empty produces an explanatory message and no new exports. Existing files
from earlier runs are left untouched in those cases.

For the synthetic room, opt in to expanding change seeds to the whole connected
box above the floor:

```powershell
.\.venv\Scripts\python.exe lidar_convert/lidar.py --before "sample data/room_before.las" --after "sample data/room_after.las" --highlight-floor-z 0 --output-dir "comparison_output/room"
```

This keeps nearest-neighbor detection and crop selection unchanged. In each crop,
points at or below floor Z + `--highlight-floor-clearance` (default `0.02`) are
excluded from clustering and remain gray. The remaining points form connected
components using `--highlight-radius` (default `0.10`); only components containing
original change seeds are colored red/green. Counts distinguish original seeds
from total highlighted points, and the highlighted Z range is logged. Both the
viewer and exported PLYs use these colors. All values use coordinate units
(meters for this synthetic room); choose enough padding to include the box base.
The floor must be flat at the supplied Z, and objects must be separated from the
walls by more than the connection radius to keep walls out of seeded components.
Omitting `--highlight-floor-z` preserves the original seed-only coloring.

Two adjacent Open3D windows show before (red removals) and after (green
additions), with gray context. Rotate, zoom, or pan in either window to update
both cameras. Drag to rotate, use the wheel to zoom, and Shift+drag to pan.
Close either window to exit. Export happens before the viewer opens, so it also
works without a display using `--no-view`. For a short viewer check, use
`--viewer-seconds 8`.

The colored `comparison_output/before.ply` and `comparison_output/after.ply`
retain the original XYZ coordinates, without display translations or centering.
Each successful run overwrites these files. Set `--output-dir` to choose another
destination. Exit codes: 0 for a completed run (including no usable cluster),
1 for comparison/export failure, and 2 if export succeeded but the viewer failed.
