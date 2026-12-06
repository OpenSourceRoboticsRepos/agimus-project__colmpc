# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

**colmpc** adds collision-avoidance residuals to [Crocoddyl](https://github.com/loco-3d/crocoddyl) for trajectory optimisation / MPC of a robot arm (Franka Panda in the examples). Header-only C++ templates plus Boost.Python bindings (`import colmpc`).

- `ResidualDistanceCollision` (UR 2024 paper): signed distance between the closest points of one collision pair (coal/pinocchio `GeometryModel` + pair index), with analytic Jacobian. Used as an inequality constraint `d >= safety_threshold`.
- `ResidualModelVelocityAvoidance` (ICRA 2025 paper, "velocity damper"): `d_dot + ksi * (d - ds) / (di - ds)`-style constraint that combines the distance and the approach velocity of the two bodies. **Only ellipsoids and spheres** are supported (closed-form distance derivatives).
- Extras: `ResidualDistanceCollision2` + `colmpc.StateMultibody` / `colmpc.DifferentialActionModelFreeFwdDynamics` (variant that shares geometry data through the data collector), `ActivationModelExp`, `ActivationModelQuadExp`, `ActivationModelDistanceQuad`.

## Dependencies

README and `docker/base.sh` / `colmpc.repos` still pin eigenpy 3.9.0, coal 3.0.0, pinocchio 3.3.0, crocoddyl 2.1.0, mim_solvers v0.0.5, but **HEAD (v0.4.0) needs crocoddyl >= 3 (`crocoddyl::ActivationModelBase`) and pinocchio >= 3.4 (`pinocchio/multibody/coal.hpp`)**. The Nix CI (flake.lock) and the replication image use current releases: crocoddyl 3.2.1, pin 4.1.0, coal 3.0.3, eigenpy 3.13, mim-solvers 0.3.0 (cmeel wheels from PyPI). Python extras: pyyaml, meshcat (viewer), numdifftools (tests), pytest.

## Build

```bash
cmake -B build -S . -DBUILD_PYTHON_INTERFACE=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build build -j8 && cmake --build build -t install
```

jrl-cmakemodules is used from the system if found, otherwise FetchContent'ed.

## Layout

```
include/colmpc/   residual-distance-collision.{hpp,hxx}, residual-velocity-avoidance.{hpp,hxx},
                  residual-distance-collision-2.*, free-fwddyn.*, multibody.hpp, activation-*.hpp, quadratic-exp.hpp
python/           Boost.Python bindings (main.cpp registers everything) -> module colmpc
examples/         main_ocp.py (-s 1..3; meshcat viewer + ENTER loop), benchmark.py (timing, -v velocity),
                  create_ocp.py (OCP builders: create_ocp_nocol/_distance/_distance_2/_velocity, CSQP),
                  param_parsers.py + scenes.yaml (scene 1..3: obstacles, robot ellipsoids, collision pairs, weights),
                  wrapper_panda.py (Panda URDF in examples/models, gripper joints locked -> nq=7)
tests/            test_collisions.py, test_velocity_avoidance.py (finite-diff checks w/ numdifftools),
                  test_integration.py (reads tests_benchmark/*.json via relative path: run from tests/)
docker/           upstream: base.Dockerfile+base.sh (deps from source), colmpc.Dockerfile (clones main), pip.Dockerfile
```

## Tests / run

```bash
cd tests && python -m pytest -q test_collisions.py test_velocity_avoidance.py test_integration.py
python examples/benchmark.py -s 1 [-v]        # headless timing loop
python examples/main_ocp.py -s 1              # needs meshcat (port 7000) and interactive ENTER
```

## Docker (replication)

Files added for the replication (untracked): `CLAUDE.md`, `docker/Dockerfile.demo`, `docker/demo/run_demo.sh`, `docker/demo/ocp_scenes.py`. Upstream `docker/*.Dockerfile` are left untouched (they are broken, see the replication log).

```bash
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/agimus-project__colmpc:demo .   # ~2 min, pip wheels in /opt/venv
docker run --rm --name osrr_colmpc osrr/agimus-project__colmpc:demo
```

The image installs the deps as cmeel wheels into `/opt/venv` (`LD_LIBRARY_PATH` points at `cmeel.prefix/lib`) and builds colmpc with `CMAKE_PREFIX_PATH=$(cmeel cmake)`. The demo runs the upstream unit tests, then solves scenes 1-3 with no collision constraint, the distance constraint and the velocity-damper constraint (CSQP, 100 iterations max), checks the trajectories with coal distance queries and prints `[demo] RESULT: PASS|FAIL`. CPU only; no GPU needed.

Gotchas:
- `tests/test_integration.py` is broken at HEAD (calls `Scene.create_scene(rmodel, cmodel, test)`, but `tests/scenes.py` defines `create_scene(self, cmodel, scene=1)`).
- With these wheels, `solver.xs[i]` indexed directly from Python can return a dangling view (first coordinate reads 0); copy with `np.array(solver.xs)` first.
- The prebuilt `ghcr.io/agimus-project/colmpc:base-latest` is stale (hpp-fcl + pinocchio 3.2, no `coal`).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/agimus-project__colmpc:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/agimus-project__colmpc:demo osrr/agimus-project__colmpc:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
