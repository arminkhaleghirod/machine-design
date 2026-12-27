"""A machine modelled as code. See BRIEF.md for the rules and project.py for what it is."""
import os

# One math thread per process. Builds run many processes at once, and letting each start 32 threads stalls them all.
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
