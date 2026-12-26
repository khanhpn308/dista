# Cycle 1 — selected local diagnostic outputs

These are actual local excerpts, not GitHub CI test evidence. Python final staging revision `1ba2a746bed41a8b13bd71f5ae983cef3ce6b45a`; native assertions/build used the preceding implementation before final small refinements to tests and zero-duration/default-covariance handling. Both native process exits 1; the local LSan restriction is not waived. No gate/pin/sanitizer altered.

```
[swf_eval] SNR= 10.0 dB done: SWF success=1/1, marginalizations=3 | ESKF success=1/1
F01 SWF replay, rejected-first, fresh recovery, reset PASS (diagnostic)
F02 SWF prior, both margin policies, stale and recovery PASS (diagnostic)
F01 ESKF replay and cov unchanged PASS (diagnostic)
F04 invalid ESKF time/cov and recovery PASS (diagnostic)
one-trial MC smoke success (not full MC): {}

----------------------------------------------------------------------
Ran 27 tests in 2.092s

OK
BLOCKED: harness/out/20261226T051241Z-70fb67a5/result.json

[----------] Global test environment tear-down
[==========] 14 tests from 2 test suites ran. (26957 ms total)
[  PASSED  ] 14 tests.
==5==LeakSanitizer has encountered a fatal error.
==5==HINT: For debugging, try setting environment variable LSAN_OPTIONS=verbosity=1:log_threads=1
==5==HINT: LeakSanitizer does not work under ptrace (strace, gdb, etc)

[----------] Global test environment tear-down
[==========] 12 tests from 3 test suites ran. (463 ms total)
[  PASSED  ] 12 tests.
==5==LeakSanitizer has encountered a fatal error.
==5==HINT: For debugging, try setting environment variable LSAN_OPTIONS=verbosity=1:log_threads=1
==5==HINT: LeakSanitizer does not work under ptrace (strace, gdb, etc)
CMAKE_BUILD_TYPE:STRING=RelWithDebInfo
DISTA_ENABLE_SANITIZERS:BOOL=ON
```

Native initial build: 44/44 tasks completed; provisional test binary outputs 14 and 12 successful GoogleTest assertions, respectively, followed by actual LeakSanitizer fatal error. Harness doctor blocked due missing pinned ruff; full runner not executed locally. Python probe exit 0, harness self-test exit 0. MC one trial is smoke only. Full final CI result and exact clean GitHub candidate provenance pending.
