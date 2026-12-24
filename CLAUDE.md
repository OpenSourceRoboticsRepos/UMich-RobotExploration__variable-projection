# CLAUDE.md

Guidance for working in this repository (written for the replication, not by the authors).

## What it is

SPARSER / "Sparse Variable Projection in Robotic Perception" (ICRA 2026, arXiv 2512.07969; a longer
follow-up is arXiv 2609.24708). A C++17 library that solves pose-graph optimisation (PGO), range-aided
SLAM, sensor network localisation (SNL) and structure from motion (SfM) as quadratic costs over
orthonormal rotations, with the translations and landmarks eliminated once by a matrix-free Schur complement.

## Build

`cmake -S . -B build && cmake --build build` with Eigen, SuiteSparse, BLAS and LAPACK. The submodules
`libs/Optimization` and `libs/Preconditioners` have ssh URLs. `-march=native` is on by default
(`-DENABLE_VECTORIZATION=OFF` turns it off); `-DENABLE_GPU=ON` adds the CUDA solver.

## Architecture

- `src/Problem.cpp`: measurements to sparse matrices, `updateProblemData()`, the matrix-free Schur product,
  preconditioner, manifold projection and retraction. `src/PyfgTextParser.cpp` reads `.pyfg` files.
- `src/Solver.cpp`: Riemannian trust region (TNT from `libs/Optimization`) and all its limits;
  `VARPRO_MAX_ITERATIONS` and `VARPRO_MAX_COMPUTATION_TIME` override the 500 iterations and 500 s.
- Formulations (`include/VarPro/Types.h`): `Explicit` = "Original", `ExplicitVarPro` = "Orig. + VP",
  `Implicit` = "Ours", `Dense` = explicit Schur complement (only in the follow-up paper). In the JSON
  results they are 0, 1, 2 and 3.
- `examples/cpp/paper_experiments.cpp`: the standard benchmark. It skips every folder that already has a
  `results.json` with the formulations asked for, and the repository ships those files. The default
  config path is the authors' own checkout: pass a config file.
- `examples/sphere_sweep.py`, `examples/run_cosmobench_irls_gnc_sweep.py`, `irls_robust.cpp`: experiments of
  the follow-up paper.

## Data

`examples/data/{pgo,raslam,snl}` are complete. For `sfm` only the initialisations are tracked; the `.pyfg`
files are in `sfm.zip` (252 MB) in the folder named in `examples/data/sfm_data_link.txt`.

## Docker (replication)

`Dockerfile`, `Dockerfile.dockerignore` and `docker/`:
- `run_benchmark.py`: runs data sets of Table II in scratch folders, `--set quick|bundled|small|large|all|timing`.
- `evaluate.py`: the metric of the paper (first iteration within 1 % of the median final cost of "ours",
  medians over the runs) and the criteria; `table2.json` holds Table II, `reference_costs.json` the final costs
  in the authors' results of September 2025.
- `fetch_paper_inits.sh`: range-aided SLAM initialisations of the ICRA-era commit 14934a50.
- `run_tests.sh`: CPU unit tests.
