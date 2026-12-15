# SPDX-License-Identifier: Apache-2.0
# Startup GC helpers adapted from f1tenth_benchmarks 9b24294.
"""Runtime acceleration helpers: safe Numba disk caching and startup GC freeze."""

from contextlib import contextmanager
import gc
import os
from time import perf_counter


def numba_cache_enabled():
    """Enable Numba on-disk caching only when NUMBA_CACHE_DIR points to a writable directory.

    This keeps read-only test/CI mounts safe while letting Jetson vehicle launches
    reuse compiled ARM64 machine code across restarts via NUMBA_CACHE_DIR.
    """
    cache_dir = os.environ.get('NUMBA_CACHE_DIR', '').strip()
    if not cache_dir:
        return False
    try:
        os.makedirs(cache_dir, exist_ok=True)
    except OSError:
        return False
    return os.access(cache_dir, os.W_OK)


def reclaim_startup_gc_garbage(*, freeze_survivors=False):
    """Run a full CPython GC pass right after startup/Numba JIT warmup.

    Reclaims cyclic Numba/LLVM compiler temporary objects upfront and optionally
    moves static startup objects into CPython's permanent generation via
    `gc.freeze()` so mid-run Gen-2 GC does not stall real-time control steps.
    """
    started = perf_counter()
    collected = gc.collect()
    frozen_count = 0
    frozen = False
    if freeze_survivors and hasattr(gc, 'freeze'):
        gc.freeze()
        frozen = True
        frozen_count = gc.get_freeze_count() if hasattr(gc, 'get_freeze_count') else 0
    return dict(
        collected=int(collected),
        elapsed_ms=float((perf_counter() - started) * 1000.0),
        frozen=frozen,
        frozen_count=int(frozen_count),
    )


@contextmanager
def frozen_startup_gc():
    """Reclaim startup GC garbage and freeze static survivors for a timed loop.

    Preserves any pre-existing or outer nested process-global `gc.freeze()` policy.
    """
    prior_frozen = gc.get_freeze_count() if hasattr(gc, 'get_freeze_count') else 0
    established_freeze = (prior_frozen == 0)
    stats = reclaim_startup_gc_garbage(freeze_survivors=established_freeze)
    if not established_freeze:
        stats['frozen'] = True
        stats['frozen_count'] = int(prior_frozen)
    stats['preserved_existing_freeze'] = not established_freeze
    try:
        yield stats
    finally:
        if established_freeze and stats['frozen'] and hasattr(gc, 'unfreeze'):
            gc.unfreeze()
