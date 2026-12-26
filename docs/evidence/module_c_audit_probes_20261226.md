# Module C audit — selected reproducible diagnostics (2026-12-26)

Exact CI candidate: `4820fe032376dc04da1a69b54bd374a9f0e1b41a`. Local source: clean `39749a1c2dbbebf086b22b3f4625d4463780bc81`; GitHub compare reports docs/workflow-only differences. These are coordinator-run read-only diagnostic probes following separate independent audit reproduction, NOT full fresh gates. Python 3.12.16, NumPy 2.3.5, SciPy 1.17.0. No source edits, no skips or sanitizer disablement.

## Exact CI artifact warning evidence

[Run #2 evidence ZIP](https://github.com/khanhpn308/dista/actions/runs/51889540629/artifacts/17889887602), downloaded SHA-256 `2639aadcdaacb35c1c342183af3336ac0983aa8dbad534680cc86a89d43f7534`; matches recorded GitHub metadata.

| clang-tidy diagnostic category | Actual warning lines |
|---|---:|
| `cppcoreguidelines-pro-bounds-avoid-unchecked-container-access` | 793 |
| `cppcoreguidelines-pro-bounds-constant-array-index` | 277 |
| `misc-include-cleaner` | 168 |
| `misc-const-correctness` | 60 |
| `modernize-use-auto` | 42 |
| `performance-use-std-move` | 18 |
| `bugprone-misplaced-widening-cast` | 8 |
| `modernize-use-emplace` | 4 |
| `clang-analyzer-security.ArrayBound` | 3 |
| `cppcoreguidelines-pro-bounds-array-to-pointer-decay` | 3 |
| `clang-analyzer-unix.Stream` | 3 |
| `misc-no-recursion` | 3 |
| `modernize-use-string-view` | 3 |
| `modernize-return-braced-init-list` | 2 |
| `cppcoreguidelines-owning-memory` | 2 |
| `modernize-use-nodiscard` | 1 |
| `cppcoreguidelines-pro-type-const-cast` | 1 |
| `cppcoreguidelines-avoid-do-while` | 1 |
| `clang-analyzer-optin.performance.Padding` | 1 |
| `misc-use-internal-linkage` | 1 |
| `bugprone-reserved-identifier` | 1 |
| `cppcoreguidelines-macro-usage` | 1 |
| `bugprone-signed-bitwise` | 1 |
| `cppcoreguidelines-avoid-c-arrays,modernize-avoid-c-arrays` | 1 |
| `bugprone-random-generator-seed` | 1 |
| `cppcoreguidelines-avoid-const-or-ref-data-members` | 1 |
| `modernize-min-max-use-initializer-list` | 1 |

Total: 1401; unique lines: 1399. GCC warning excerpt (actual log):

```text
/usr/include/c++/13/bits/stl_algo.h:1859:32: warning: array subscript 16 is outside array bounds of ‘std::array<dista::dsp::OmpPath, 4> [1]’ [-Warray-bounds=]
/home/runner/work/dista/dista/native-core/src/sonar_dsp.cpp:628:37: note: at offset 256 into object ‘raw’ of size 64
```

## Python reproduction (exit 0; defects observed)

Run from repository root with Python dependencies:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=research/src python3 /path/to/python_probe.py
```

Probe (SHA-256 `d98755f08caf64380da1647f12064bfd14777a4eb83e9f216f4c00e544d57db4`):

```python
"""Read-only diagnostic reproduction, not an acceptance gate."""
import math
import numpy as np
from dista_research.adaptive_eskf import AdaptiveEskf, EskfConfig
from dista_research.so3 import s2_tangent_basis
from dista_research.swf_backend import SwfBackend
from dista_research.swf_config import (
    SwfConfig, PoseState, PlaneState, AcousticCandidate, AcousticPacket, KeyframeInput
)

def main():
    n = np.array([0., 0., 1.])
    z = np.zeros(3)
    state = PoseState(np.eye(3), z, z, z, z)
    plane = PlaneState(n, s2_tangent_basis(n), 2.)
    be = SwfBackend(SwfConfig(window_size=3, r_bc=np.eye(3)))
    be.initialize_static(state, plane, t_ns=100, frame_id=10)
    print("missing measurements:", "initial_sigma_m", be.last_estimate.sigma_d_m)
    for fid in range(11, 16):
        e = be.process_keyframe(KeyframeInput(fid, 100*(fid-9), True, None, (), None, z))
        print(fid, e.initialized, e.window_len, e.sigma_d_m, "prior_trace",
              None if be.prior is None else np.trace(be.prior.lambda_p))

    be = SwfBackend(SwfConfig(window_size=5, r_bc=np.eye(3)))
    be.initialize_static(state, plane, t_ns=0, frame_id=0)
    eskf = AdaptiveEskf(EskfConfig())
    eskf.initialize(state, plane, 0)
    print("replay:", "packet_time_ns accepted links sigma_m last_sensor_time_ns")
    for fid, ns in enumerate((100_000_000, 100_000_000, 50_000_000), 1):
        p = AcousticPacket(ns, True, 25., (AcousticCandidate(
            math.hypot(.14, 4.)/(331.3+.606*25.), 25., 0.),))
        e = be.process_keyframe(KeyframeInput(
            fid, fid*100_000_000, True, None, (), None, z, acoustic_packet=p))
        print("SWF", p.timestamp_boottime_ns, e.acoustic_accepted, len(be._acoustic_links),
              e.sigma_d_m, be._prev_accepted_t_ns)
        accepted = eskf.update_acoustic(p, 0., z)
        print("ESKF", p.timestamp_boottime_ns, accepted, eskf.current_estimate().sigma_d_m,
              eskf._last_acoustic_t_ns)

if __name__ == "__main__":
    main()
```

Actual stdout (SHA-256 `b9520eab49f277b043d19d336358abe70305f8dddc448e86faaa87904585cacd`):

```text
missing measurements: initial_sigma_m 0.0500000999999
11 True 2 0.05 prior_trace 400000800.0
12 True 3 0.05 prior_trace 400000800.0
13 True 3 0.05 prior_trace 800.0
14 True 3 0.0 prior_trace 0.0
15 True 3 0.0 prior_trace 0.0
replay: packet_time_ns accepted links sigma_m last_sensor_time_ns
SWF 100000000 True 1 0.014119974229860215 100000000
ESKF 100000000 True 0.013981287192067406 100000000
SWF 100000000 True 2 0.013988934815655411 100000000
ESKF 100000000 True 0.009934933272888904 100000000
SWF 50000000 True 3 0.013610963942139538 50000000
ESKF 50000000 True 0.008125216421574304 50000000
```

## Native diagnostic reproduction (NOT a new gate)

Linked previously built local ASan/UBSan archive `native-core/build-asan/libdista_core.a` (SHA-256 `21f876e36e5dc0bac13d3d495a3bb95626022bab076f265a6ea12428a7399014`) with g++ 14.2.0; this archive is local diagnostic, not a fresh independently verified CI build. All sanitizer flags retained. Native binary produced both symptoms then LSan exited 1 in ptrace environment; do not claim sanitizer PASS. Local doctor also BLOCKED: required executable not found in PATH: ruff.

Compile from repository root with the existing sanitizer build:

```bash
g++ -std=c++17 -O1 -DNDEBUG -fsanitize=address,undefined -fno-omit-frame-pointer \
  -I native-core/include -isystem native-core/build-asan/_deps/eigen-src \
  /path/to/native_probe.cpp native-core/build-asan/libdista_core.a \
  native-core/build-asan/_deps/pffft-build/libpffft.a -o /tmp/native_probe
/tmp/native_probe
```

Probe (SHA-256 `7003f7506b768612358d6f6aca0e9e66fa44434f5e41a4e3b0a33502c731ebeb`):

```cpp
#include "dista/swf/swf_backend.hpp"
#include <cmath>
#include <iostream>
int main() {
 using namespace dista::swf;
 SwfConfig cfg; cfg.window_size=3; cfg.r_bc=Eigen::Matrix3d::Identity();
 PoseState state{};
 PlaneState plane{}; plane.normal_w=Eigen::Vector3d(0,0,1); plane.d_m=2.;
 if (!dista::vio::S2TangentBasis(plane.normal_w,&plane.basis_bn)) return 2;
 SwfBackend be; SwfEstimate e{};
 if (!be.Init(cfg) || !be.InitializeStatic(state,plane,100,10,0.,true,0.4363323129985824,0.05,&e)) return 3;
 std::cout<<"initial sigma="<<e.sigma_d_m<<std::endl;
 for(int fid=11;fid<=15;++fid) {
    KeyframeInput f{}; f.frame_id=fid; f.timestamp_boottime_ns=100LL*(fid-9);
    if(!be.ProcessKeyframe(f,&e)) {std::cout<<"failed "<<fid<<std::endl;return 4;}
    std::cout<<"fid="<<fid<<" initialized="<<e.initialized<<" window="<<e.window_len<<" sigma="<<e.sigma_d_m<<std::endl;
 }
 SwfBackend sonar; cfg.window_size=5; if(!sonar.Init(cfg) || !sonar.InitializeStatic(state,plane,0,0,0.,true,0.4363323129985824,0.05,&e))return 5;
 for(int fid=1;fid<=3;++fid) {
   KeyframeInput f{}; f.frame_id=fid; f.timestamp_boottime_ns=fid*100000000LL;
   f.has_acoustic_packet=true; auto &p=f.acoustic_packet;
   p.timestamp_boottime_ns=fid<=2 ? 100000000LL:50000000LL;
   p.is_unclipped=true; p.has_temperature=true; p.temperature_c=25.;p.num_candidates=1;
   p.candidates[0].tau_echo_s=std::hypot(.14,4.)/(331.3+.606*25.);
   p.candidates[0].psr=25.;p.candidates[0].radial_vel_mps=0.;
   if(!sonar.ProcessKeyframe(f,&e)) return 6;
   std::cout<<"fid="<<fid<<" packet="<<p.timestamp_boottime_ns<<" accepted="<<e.acoustic_accepted<<" sigma="<<e.sigma_d_m<<std::endl;
 }
}
```

Actual output (SHA-256 `f49c8fb971e63f23e3018f15ea923afd6fe3399b7b052a7e3c263ff9fa117930`):

```text
initial sigma=0.0500001
fid=11 initialized=1 window=2 sigma=0.05
fid=12 initialized=1 window=3 sigma=0.05
fid=13 initialized=1 window=3 sigma=0.05
fid=14 initialized=1 window=3 sigma=0
fid=15 initialized=1 window=3 sigma=0
fid=1 packet=100000000 accepted=1 sigma=0.01412
fid=2 packet=100000000 accepted=1 sigma=0.0139889
fid=3 packet=50000000 accepted=1 sigma=0.013611
==11==LeakSanitizer has encountered a fatal error.
==11==HINT: For debugging, try setting environment variable LSAN_OPTIONS=verbosity=1:log_threads=1
==11==HINT: LeakSanitizer does not work under ptrace (strace, gdb, etc)
exit=1
```

No physical-device evidence. Full re-verification must occur on a new clean candidate via unchanged GitHub workflow after approved remediation.
