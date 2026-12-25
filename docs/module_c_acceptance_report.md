# Module C acceptance follow-up — WIP snapshot

Date: 2026-12-26 (Asia/Saigon). Exact clean candidate: `39749a1c2dbbebf086b22b3f4625d4463780bc81`. Code tree `8ca311372a1c9578f3bb12731376f4671f7ea8e7`. Base `981b87318c94b925d61d17a07d2641efbbd2c1d4`. Scope: owner-approved continued acceptance/fix of failures; [plan](PLAN_module_c_acceptance.md); no merge or release.

## Fixes and verification

- Four pre-existing strict-mypy diagnostics resolved by explicit NumPy float64 interfaces. No equation, dependency, ABI or gate threshold changes.
- Module B exact golden export differed at 56 float values on baseline (max absolute discrepancy 1.0963452368e-15). Canonicalized only expected-output subtrees to 14 decimal places. Existing golden reference (not a fresh output from the current estimator) migrated using that same serializer: 490 float cells, max absolute change 7.1054273576e-15, unchanged inputs and tolerance fields (float64 atol 1e-10). Exact equality test retained, added precision/input/tolerance regression. Schema shape unchanged; explicit decimal-precision metadata added.
- Baseline Python harness `20261225T210421Z-5f9770a4`: FAIL, same one golden and four mypy errors.
- Candidate exact SHA Python harness `20261225T210730Z-03e7727c`: PASS, all 3 gates, 97 tests, 0 failures/errors/skips. Harness self-tests 27/27 passed.
- Environment doctor PASS after verified official SDK archives and Gradle wrapper SHA-256 installed. Native and Android official gates in progress at snapshot. Do not interpret them as PASS yet.
- No independent audit or device verification: all gates must PASS first.

## In-progress Monte Carlo snapshot

Candidate exact SHA, Python 3.12.16/NumPy 2.3.5/SciPy 1.17.0. Seed 20261225, 100 trials/SNR x 7, 5 s, 10 Hz, sensor bootstrap, 10 ms simulated clock offset, known temperature, W=10. Progress written after each trial by read-only wrapper, with original estimator/aggregation unchanged.

Recorded **294/700** completed trials; per SNR: {-5: 43, 0: 42, 5: 42, 10: 43, 15: 43, 20: 41, 25: 40}. SWF success 294/294, ESKF success 294/294, 10878 margins, 0 resets, 0 failed trials. **BLOCKED** as a statistical acceptance gate until all 700 results are available and NEES/CRLB/ZZB evaluated. This is an actual partial snapshot, not a complete experiment claim.

Per-trial simulation outputs and provenance manifests: [evidence directory](evidence/module_c_acceptance_mc/). These are generated simulation summaries (not raw sensor recordings). The resume utility uses the original seeded evaluator and replays only verified cached result rows; no test is skipped or deemed PASS merely because a partial cache exists.

Resume on exact clean candidate by copying the evidence directory outside the checkout first:

```bash
cp -r docs/evidence/module_c_acceptance_mc /tmp/module-c-acceptance-mc
git checkout --detach 39749a1c2dbbebf086b22b3f4625d4463780bc81
export PYTHONPATH="$PWD/research/src" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
for snr in -5 0 5 10 15 20 25; do
  python3 /tmp/module-c-acceptance-mc/observer_resume.py --snr "$snr" \
    --out-dir /tmp/module-c-acceptance-mc --sha 39749a1c2dbbebf086b22b3f4625d4463780bc81 &
done
wait
```

A subsequent final report will replace this progress snapshot. No merge, no Stage 4 integration or production APK claim.
