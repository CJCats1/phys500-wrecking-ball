# GPU-only build verification

The GPU-only cleanup was checked on the development Linux desktop with an
OpenGL 4.3-capable driver. A new build directory configured and compiled without
Chrono, Eigen, or OpenMP. Dynamic-library inspection found no Chrono/OpenMP
linkage. A separate configuration downloaded raylib and both UI dependencies
through CMake rather than using the local UI checkouts.

All seven registered graphical GPU checks passed:

- Smoke startup/rendering.
- Isolated spring/material forces.
- Guided wall impact, driving, turning, and crane/winch control.
- Undisturbed wall/rest behavior.
- Block friction regression.
- Coupled elastic contact scene.
- Double-pendulum guided sequence.

Run them with `-DWRECKING_GPU_TESTS=ON` and `ctest --test-dir build` from a
working graphical session. These are bounded regression checks, not proof of
full-system convergence or calibrated material accuracy. The existing solver
and elastic notes retain their measured values and limitations. CPU-reference
tests were removed along with their implementation.
