# Run #5 independent audit — read-only counterexamples

Candidate exact `fc0f5bd96a7251850593876df0538c385107eb3e`. Fresh independent auditor reproduced all four findings; coordinating agent reran the following equivalent probe (no repository edit, bytecode writes disabled). Use Python dependencies in a suitable environment. This is a targeted diagnostic, not replacement of pinned CI or a native execution test.

```bash
# Run in exact clean candidate root.
git rev-parse HEAD; git status --porcelain
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=research/src OPENBLAS_NUM_THREADS=1 python3 - <<'PY'
import numpy as np
from math import hypot
from dataclasses import replace
from dista_research.swf_backend import SwfBackend
from dista_research.adaptive_eskf import AdaptiveEskf
from dista_research.swf_config import AcousticCandidate, AcousticPacket, PoseState, PlaneState, SwfConfig, EskfConfig, KeyframeInput
from dista_research.so3 import s2_tangent_basis
s = PoseState(np.eye(3), *(np.zeros(3) for _ in range(4)))
n = np.array([0., 0., 1.])
p = PlaneState(n, s2_tangent_basis(n), 2.)
cfg = SwfConfig(window_size=3, r_bc=np.eye(3))
c = AcousticCandidate(hypot(.14, 4)/(331.3+.606*25),25.,0.)
pkt = AcousticPacket(100, True, 25., (c,))
def frame(fid,t,pkt):
    return KeyframeInput(fid,t,True,None,(),None,np.zeros(3),acoustic_packet=pkt)
b = SwfBackend(cfg)
ok,e = b.bootstrap_from_observations(
    [np.array([0.,0.,9.80665])],[np.zeros(3)],(),
    np.eye(3),470.,470.,pkt,100,10)
print("R5-01 bootstrap:",ok,e.d_perp_m,e.sigma_d_m,b._last_seen_acoustic_t_ns)
print("R5-01 replay:",b.process_keyframe(frame(11,200,pkt)).acoustic_accepted,len(b._acoustic_links),b._last_seen_acoustic_t_ns)
b = SwfBackend(cfg)
b.initialize_static(s,p,100,frame_id=10)
for i,t in enumerate((1<<63,300,400),11):
    e = b.process_keyframe(frame(i,100*(i-9),replace(pkt,timestamp_boottime_ns=t)))
    print("R5-02:",t,e.acoustic_accepted,b._last_seen_acoustic_t_ns)
a = AdaptiveEskf(EskfConfig(swf=cfg))
a.initialize(s,p,100)
P = np.zeros((19,19))
P[6,6],P[17,17] = 1e8,-1e-6
e = a.initialize(s,p,200,cov_19x19=P)
print("R5-03:",e.timestamp_boottime_ns,e.sigma_d_m,a._p[17,17])
a.initialize(s,p,100)
try:
    a.initialize(replace(s,position_w_m=np.array([4.,0.,0.])),p,200,cov_19x19=np.eye(19)*1e307)
except ValueError as exc:
    print("R5-04:",exc,a._timestamp_ns)
try:
    a.current_estimate()
except ValueError as exc:
    print("R5-04 subsequent estimate:",exc)
PY
git status --porcelain
```

Actual combined stdout/stderr, exit code 0 (the diagnostic prints failures; exit 0 does not mean the estimator passed):

```text
fc0f5bd96a7251850593876df0538c385107eb3e
/workspace/scratch/cb69d7209181/module-c-run5-20261226/audit/candidate/research/src/dista_research/so3.py:375: RuntimeWarning: overflow encountered in matmul
  var = float((j @ p_arr @ j.T)[0, 0])
R5-01 bootstrap: True 2.0012246250733576 0.02000024999843752 None
R5-01 replay: True 1 100
R5-02: 9223372036854775808 True 9223372036854775808
R5-02: 300 False 9223372036854775808
R5-02: 400 False 9223372036854775808
R5-03: 200 0.0 -1e-06
R5-04: computed wall distance variance is not finite 200
R5-04 subsequent estimate: computed wall distance variance is not finite
```

`git status --porcelain` emitted no entries before or after. Native analogues are static review only. See [audit report](../module_c_independent_audit_run5.md) and [CI evidence](module_c_ci_run_51920645762.json).
