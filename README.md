# LiDAR Loop Closure Detection in C++

A C++17 implementation of Scan Context-based LiDAR place recognition, integrated with KISS-ICP odometry. Developed as an academic project in the Mobile Sensing and Robotics specialization at the University of Bonn.

The project detects candidate revisits by comparing compact descriptors of sequential 3D LiDAR scans. It is a loop-closure **detection** pipeline, not a complete SLAM back end: accepted matches are exported to CSV, but are not added as constraints to a pose graph.

## Pipeline

```text
Sequential LiDAR scans (PLY + per-point timestamps)
    |
    v
Data loader --> KISS-ICP frame registration
    |
    v (downsampled frame from KISS-ICP)
Scan Context descriptor (20 rings x 60 sectors)
    |
    v
Ring key --> retrieve up to 10 eligible historical candidates
    |
    v
Circular sector alignment + cosine distance
    |
    v
Absolute distance and best/second-best ratio checks
    |
    v
Accepted loop-closure candidates --> CSV
```

Each scan is added to the descriptor history after the detection step.

## Implementation highlights

- Polar grid representation: maximum height per ring-sector cell, with empty cells set to zero.
- Ring keys: row-wise descriptor means used for approximately yaw-invariant candidate retrieval (exactly invariant to circular column shifts).
- Candidate ranking: Euclidean distance between ring keys, with temporal exclusion of recent frames.
- Yaw alignment: exhaustive circular shifts over the 60 sectors, scored by the mean cosine distance across nonempty paired columns.
- Acceptance: at least two eligible candidates, finite best and second-best distances, a positive second-best distance, and both distance and ratio thresholds.
- Modular C++17 implementation using Eigen, STL containers, move semantics and `std::optional`.

## Software design decisions

| Design choice | Rationale |
| --- | --- |
| Separate static CMake libraries | Keep the data loader, odometry wrapper and place-recognition logic modular; propagate public header dependencies through target-based CMake. |
| Persistent KISS-ICP instance | Preserve the odometry pose, motion estimate and local map between sequential frames. The wrapper initializes its instance once using a member initializer list. |
| `const` references and const member functions | Avoid unnecessary copies of point clouds and descriptors for read-only operations; keep descriptor calculations separate from history updates. |
| Move semantics | Transfer the downsampled point cloud out of the KISS-ICP result and move descriptors and ring keys into the history. |
| Named result structs and `std::optional` | Make pose, alignment and match outputs explicit; represent the absence of an accepted match without sentinel indices. |
| Two-stage matching | Rank historical 20-dimensional ring keys first; compare full 20 × 60 descriptors only for shortlisted candidates. |

## Descriptor matching

For each sensor-frame point, the radial distance and azimuth determine its polar-grid cell. The descriptor stores the maximum of `z + sensor_height` in each occupied cell. Cells start at negative infinity so negative heights are not discarded; untouched cells are subsequently set to zero.

The ring key is the mean of each descriptor row. It reduces the descriptor from 1,200 to 20 values, sacrificing angular detail in exchange for a cheaper initial search. Candidates must be at least 500 frames older than the query; the closest ring keys are ranked by Euclidean distance.

For each shortlisted candidate, the implementation evaluates all 60 circular sector shifts. At each shift, it computes `1 - mean(cosine_similarity)` over paired columns with nonzero norms. The minimum-distance shift gives an approximate relative yaw, quantized in 6-degree increments. The absolute distance and best-to-second-best ratio checks reject weak or ambiguous matches. This is descriptor-based matching, not full geometric registration of the two loop scans.

## Configuration

The current implementation uses fixed parameters in `scan_context/scan_context.hpp` and `scan_context/scan_context.cpp`:

| Parameter | Value |
| --- | ---: |
| Rings | 20 |
| Sectors | 60 |
| Maximum radius | 80 m |
| Sensor height offset | 2 m |
| Minimum temporal separation | 500 frames |
| Candidate count | 10 |
| Acceptance distance | < 0.4 |
| Best/second-best distance ratio | < 0.75 |
| Yaw resolution | 6 degrees |

## Build

Requirements: a C++17 compiler (GCC or Clang on Linux), CMake 3.23 or newer, Git, `patch`, and network access to fetch dependencies. Eigen 3.4.0 and KISS-ICP v1.3.0 are specified by the existing CMake dependency configuration; KISS-ICP supplies its own additional dependencies.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

An optional `-DUSE_SYSTEM_EIGEN3=ON` can use a locally installed Eigen3 if it is found by CMake.

## Dataset and execution

The original course dataset is not distributed with this repository. Supply a compatible, authorized dataset using this directory layout:

```text
/path/to/dataset/
└── PLY/
    ├── 000000.ply
    ├── 000001.ply
    └── ...
```

The supplied loader is specific to the course data format: it skips a PLY header ending with `end_header` and reads the remaining binary payload as consecutive records of four native-endian 64-bit doubles (`x`, `y`, `z`, timestamp). File names are sorted lexicographically. Standard PLY files with different property layouts or encodings are not supported without adapting the loader. Use timestamp values compatible with KISS-ICP.

From the repository root:

```bash
./build/loop_closure /path/to/dataset
```

The argument is the **parent directory of `PLY/`**, not `PLY/` itself.

The executable processes all available scans and writes `loop_closure.csv` in the current working directory (overwriting any previous output). Each row has four fields, without a header:

```text
query_index, match_index, descriptor_distance, yaw_rad
```

Indices are zero-based. The yaw is the signed descriptor-alignment shift in radians, not a verified relative 6-DoF pose.

## Evaluation and limitations

The CSV contains candidate detections, not ground-truth labels. Geometric verification, pose-graph optimization, and quantitative precision/recall evaluation against independently verified revisit labels are outside the current implementation. Parameters are fixed and dataset-specific; candidate retrieval sorts historical ring keys directly and is not indexed for large-scale deployment. The 500-frame exclusion is based on frame count rather than elapsed time or traveled distance. The yaw estimate is quantized and does not provide translation or a full relative pose.

The original dataset and generated results are intentionally excluded. No reproducible benchmark or accuracy claim is made without a shareable dataset and ground truth.

## Project structure

```text
.
├── CMakeLists.txt
├── main.cpp
├── 3rdparty/        # dependency configuration and existing notices
├── dataloader/      # course-provided data-loading and CSV utilities
├── odometry/        # KISS-ICP wrapper
├── scan_context/    # descriptor, retrieval, alignment and detection
└── PLY/            # empty placeholder; datasets are not committed
```

## Attribution

- Academic project developed at the University of Bonn. The supplied course starter includes the data loader and third-party dependency configuration; these are distinct from the project-specific Scan Context implementation, odometry wrapper and application code.
- Scan Context: G. Kim and A. Kim, *Scan Context: Egocentric Spatial Descriptor for Place Recognition within 3D Point Cloud Map*, IROS 2018.
- [KISS-ICP](https://github.com/PRBonn/kiss-icp), integrated as an external odometry dependency.
- [Eigen](https://eigen.tuxfamily.org/), used for linear algebra.

Third-party license notices are preserved under `3rdparty/`. No blanket license is asserted for course-provided material. The course data loader does not contain an explicit license notice; redistribution rights for that component are not established by the licenses of the external dependencies.
