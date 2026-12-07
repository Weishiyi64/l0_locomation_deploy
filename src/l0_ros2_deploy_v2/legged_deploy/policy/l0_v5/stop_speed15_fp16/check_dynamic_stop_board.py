"""Run the packaged STOP estimator and four RKNN cores without a robot connection."""

import argparse
import json
from pathlib import Path
import sys
from time import perf_counter_ns

import numpy as np


def measure(model, rows, expected, repeats):
    timings = {name: [] for name in rows}
    routes = {}
    outputs = {}
    for _ in range(repeats + 1):
        for name, row in rows.items():
            t0 = perf_counter_ns()
            planned = model.predict(row[:28], row[28:32], row[32:35], row[35:56], row[56:77],
                                    enable_candidate=True)
            elapsed_ms = (perf_counter_ns()-t0)/1e6
            if _:
                timings[name].append(elapsed_ms)
            if (planned.start.shape != (28,) or planned.lower.ndim != 2
                    or planned.lower.shape[1] != 21 or not len(planned.lower)
                    or not np.isfinite(planned.start).all()
                    or not np.isfinite(planned.lower).all()):
                raise ValueError(f'Invalid reference for {name}')
            if planned.path != expected[name]:
                raise ValueError(f'Route for {name} was {planned.path}, expected {expected[name]}')
            if planned.stages is not None:
                boundary, lift, land = planned.stages
                if not 2 <= boundary < lift < land < len(planned.lower):
                    raise ValueError(f'Invalid phase markers for {name}')
            if planned.path == 'airborne_fast' and (planned.stages is not None
                    or not 1.1 < planned.timing_factor <= 4.2):
                raise ValueError(f'Invalid airborne timing for {name}')
            if planned.path == 'wide_fast' and not 1.2 <= planned.timing_factor <= 3.:
                raise ValueError(f'Invalid landing timing for {name}')
            route = dict(path=planned.path, samples=len(planned.lower), support=planned.support,
                         stages=None if planned.stages is None else planned.stages.tolist(),
                         timing_factor=planned.timing_factor,source_path=planned.source_path)
            if routes.setdefault(name, route) != route:
                raise ValueError(f'Nondeterministic metadata for {name}')
            if not np.allclose(outputs.setdefault(name, planned.lower), planned.lower, atol=1e-5):
                raise ValueError(f'Nondeterministic reference for {name}')
    for name, ms in timings.items():
        routes[name]['latency_ms'] = dict(zip(('p50','p95','p99','max'), map(float, np.percentile(ms, [50,95,99,100]))))
    return routes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument('--repeats', type=int, default=100)
    parser.add_argument("--sonic035000", action="store_true")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('--repeats must be positive')
    folder = args.bundle.resolve()
    sys.path.insert(0, str(folder/'enhanced/scripts/upright_stop'))
    from dynamic_stop_rknn import RK3588DynamicStop

    expected = json.loads((folder/'sensor-fixtures.json').read_text())
    if args.sonic035000:
        expected["real-018"] = "sonic035000_braking"
    with np.load(folder/'sensor-fixtures.npz', allow_pickle=False) as data:
        rows = {name: data[name] for name in expected}
    if any(row.shape != (77,) or not np.isfinite(row).all() for row in rows.values()):
        raise ValueError('Fixtures must contain the synchronized 77-value input row')
    model = RK3588DynamicStop(folder/'baseline', folder/'enhanced', sonic035000=args.sonic035000)
    try:
        print(json.dumps(measure(model, rows, expected, args.repeats), indent=2))
    finally:
        model.close()


if __name__ == '__main__':
    main()
