"""Device profiles and conservative Linux CPU-core selection (no ROS/model imports)."""
import math
import os
from pathlib import Path


def profile(device, input_size='auto', max_rate='auto'):
    if device not in ('cpu', 'cuda'):
        raise ValueError('Profile requires a resolved cpu/cuda device')
    size = (350 if device == 'cpu' else 518) if str(input_size) == 'auto' else int(input_size)
    rate = (10.0 if device == 'cpu' else 30.0) if str(max_rate) == 'auto' else float(max_rate)
    if size < 56 or size % 14 or not math.isfinite(rate) or rate <= 0:
        raise ValueError('Invalid input_size or max_rate')
    return size, rate


def select_cpu_cores(allowed, count, root=Path('/sys/devices/system/cpu')):
    """One logical CPU per physical core, preferring higher-capacity cores.

    Never select a CPU outside the process affinity. Unknown topology leaves
    affinity unchanged rather than guessing machine-specific CPU numbers.
    """
    def number(path):
        try:
            return int(path.read_text().strip())
        except (OSError, ValueError):
            return None
    rows = []
    for cpu in sorted(allowed):
        base = root / ('cpu%d' % cpu)
        core = number(base / 'topology/core_id')
        package = number(base / 'topology/physical_package_id')
        if core is None or package is None:
            return []
        rows.append(dict(cpu=cpu, core=(package, core),
                         capacity=number(base / 'cpu_capacity'),
                         kind=number(base / 'topology/core_type'),
                         frequency=number(base / 'cpufreq/cpuinfo_max_freq')))
    if not rows:
        return []
    # Linux hybrid x86: core_type 2 is a performance core; 1 is an atom core.
    if all(r['kind'] in (1, 2) for r in rows) and any(r['kind'] == 2 for r in rows):
        rows = [r for r in rows if r['kind'] == 2]
    elif all(r['capacity'] is not None for r in rows):
        largest = max(r['capacity'] for r in rows)
        rows = [r for r in rows if r['capacity'] == largest]
    elif all(r['frequency'] is not None for r in rows):
        largest = max(r['frequency'] for r in rows)
        # Allow small per-core turbo differences; exclude clearly slower clusters.
        rows = [r for r in rows if r['frequency'] >= .9 * largest]
    selected, seen = [], set()
    for row in rows:
        if row['core'] not in seen:
            selected.append(row['cpu'])
            seen.add(row['core'])
        if len(selected) == count:
            break
    return selected


def configure_cpu_threads(threads, affinity='auto'):
    if threads < 1 or affinity not in ('auto', 'none'):
        raise ValueError('num_threads must be positive; cpu_affinity must be auto or none')
    if affinity == 'none' or not hasattr(os, 'sched_getaffinity'):
        return threads, []
    try:
        selected = select_cpu_cores(os.sched_getaffinity(0), threads)
        if selected:
            os.sched_setaffinity(0, selected)
            return min(threads, len(selected)), selected
    except OSError:
        pass  # Restricted containers/unsupported OS: keep normal scheduler behaviour.
    return threads, []
