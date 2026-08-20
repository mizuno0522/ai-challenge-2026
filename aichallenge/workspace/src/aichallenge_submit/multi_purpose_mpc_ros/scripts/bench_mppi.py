"""MPPI の solve 時間を実測する（core/mppi.py の docstring が参照する bench は不在だった）。"""
import sys, time
from pathlib import Path
import numpy as np
_PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_PKG))
sys.path.insert(0, str(_PKG / "scripts"))
from mppi_isolated import load_ref                        # noqa: E402
from multi_purpose_mpc_ros.core.mppi import MPPI, MPPIConfig   # noqa: E402

ref = load_ref()
obst = [(ref.x[40] + 1.0, ref.y[40], 0.0, 0.0), (ref.x[70], ref.y[70], 2.0, 0.0)]
print(f"{'K':>5} {'N':>4}  {'solve中央':>9} {'p95':>7}  {'可能な周期':>9}")
for K, N in [(256, 33), (256, 20), (128, 33), (512, 33), (1024, 33), (256, 50)]:
    cfg = MPPIConfig(num_samples=K, horizon=N)
    m = MPPI(cfg, ref)
    st = np.array([ref.x[10], ref.y[10], ref.psi[10], 6.0])
    ts = []
    for i in range(120):
        t0 = time.perf_counter()
        m.solve(st, obst, lateral_offset=1.0)
        ts.append(1e3 * (time.perf_counter() - t0))
    ts = np.array(ts[20:])
    print(f"{K:>5} {N:>4}  {np.median(ts):7.2f}ms {np.percentile(ts,95):6.2f}ms"
          f"  {1000/np.percentile(ts,95):7.1f}Hz")
