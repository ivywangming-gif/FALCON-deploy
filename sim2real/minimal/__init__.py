"""Offline-only minimal FALCON harness retaining the original policy classes."""

import os

# Process-local startup policy, before native libraries load. Numerical equivalence
# and measured speedup are recorded in round2/evidence/original-ik-thread-limits.
# No host settings, solver parameters, policy frequency or weights are changed.
THREAD_ENV = {
    name: "1"
    for name in (
        "OPENBLAS_NUM_THREADS",
        "OMP_NUM_THREADS",
        "VECLIB_MAXIMUM_THREADS",
        "MKL_NUM_THREADS",
        "NUMEXPR_NUM_THREADS",
        "BLIS_NUM_THREADS",
    )
}
os.environ.update(THREAD_ENV)
