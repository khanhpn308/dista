# Cycle 2 local diagnostic evidence

Local staging SHA 8a62231741f56b06d4ffde8dd995b0a017a45fea. Python AST identical for exact Ruff-format diff; compileall and git diff --check exit 0. Local doctor BLOCKED missing ruff. Direct Python probe exit 0. Standalone sanitized allocation event positive control output below; process exit 1 (LSan ptrace; no sanitizer disabled). Not exact hosted gate evidence or full MC.

```
[swf_eval] SNR= 10.0 dB done: SWF success=1/1, marginalizations=3 | ESKF success=1/1
F01 SWF replay, rejected-first, fresh recovery, reset PASS (diagnostic)
F02 SWF prior, both margin policies, stale and recovery PASS (diagnostic)
F01 ESKF replay and cov unchanged PASS (diagnostic)
F04 invalid ESKF time/cov and recovery PASS (diagnostic)
one-trial MC smoke success (not full MC): {}
hooks=1 before=0 after=1
==11==LeakSanitizer has encountered a fatal error.
==11==HINT: For debugging, try setting environment variable LSAN_OPTIONS=verbosity=1:log_threads=1
==11==HINT: LeakSanitizer does not work under ptrace (strace, gdb, etc)
```
