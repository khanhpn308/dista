#!/usr/bin/env bash
# Verify 16 KB ELF LOAD segment alignment and 16 KB zip alignment for Android APKs / .so files.
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 <path-to-apk-or-so> [more-paths...]" >&2
  exit 2
fi

SDK_ROOT="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-$HOME/Android/Sdk}}"
LLVM_OBJDUMP="${LLVM_OBJDUMP:-$(find "$SDK_ROOT/ndk" -maxdepth 8 -name llvm-objdump -type f 2>/dev/null | sort -V | tail -n 1 || true)}"
ZIPALIGN="${ZIPALIGN:-$(find "$SDK_ROOT/build-tools" -maxdepth 3 -name zipalign -type f 2>/dev/null | sort -V | tail -n 1 || true)}"

if [[ -z "$LLVM_OBJDUMP" || ! -x "$LLVM_OBJDUMP" ]]; then
  LLVM_OBJDUMP="$(command -v llvm-objdump || true)"
fi
if [[ -z "$LLVM_OBJDUMP" ]]; then
  echo "BLOCKED: llvm-objdump not found (check ANDROID_HOME/ndk)." >&2
  exit 2
fi

check_so() {
  local so_path="$1"
  local label="$2"
  local loads
  loads="$("$LLVM_OBJDUMP" -p "$so_path" | grep -E '^\s*LOAD\b' || true)"
  if [[ -z "$loads" ]]; then
    echo "FAIL: $label has no ELF LOAD segments" >&2
    return 1
  fi
  local bad=0
  while IFS= read -r line; do
    local align
    align="$(echo "$line" | sed -nE 's/.*align[[:space:]]+2\*\*([0-9]+).*/\1/p')"
    if [[ -z "$align" || "$align" -lt 14 ]]; then
      echo "UNALIGNED ($label): $line" >&2
      bad=1
    fi
  done <<< "$loads"
  if [[ "$bad" -eq 0 ]]; then
    echo "ALIGNED (16KB+): $label"
  fi
  return "$bad"
}

overall=0
for target in "$@"; do
  if [[ ! -f "$target" ]]; then
    echo "BLOCKED: file not found: $target" >&2
    exit 2
  fi
  if [[ "$target" == *.so ]]; then
    check_so "$target" "$target" || overall=1
  elif [[ "$target" == *.apk ]]; then
    if [[ -n "$ZIPALIGN" && -x "$ZIPALIGN" ]]; then
      if "$ZIPALIGN" -c -P 16 -v 4 "$target" >/dev/null 2>&1; then
        echo "ZIPALIGN 16KB OK: $target"
      else
        echo "FAIL: zipalign -c -P 16 -v 4 failed for $target" >&2
        overall=1
      fi
    else
      echo "BLOCKED: zipalign not found under $SDK_ROOT/build-tools" >&2
      exit 2
    fi
    tmpdir="$(mktemp -d)"
    trap 'rm -rf "$tmpdir"' EXIT
    unzip -qq -o "$target" 'lib/arm64-v8a/*.so' 'lib/x86_64/*.so' -d "$tmpdir" 2>/dev/null || true
    so_count=0
    while IFS= read -r -d '' so_file; do
      so_count=$((so_count + 1))
      rel="${so_file#"$tmpdir"/}"
      check_so "$so_file" "$target::$rel" || overall=1
    done < <(find "$tmpdir" -name '*.so' -print0)
    rm -rf "$tmpdir"
    trap - EXIT
    if [[ "$so_count" -eq 0 ]]; then
      echo "BLOCKED: no 64-bit native .so libraries found inside $target" >&2
      exit 2
    fi
  else
    echo "BLOCKED: unsupported file type (expected .apk or .so): $target" >&2
    exit 2
  fi
done

exit "$overall"
