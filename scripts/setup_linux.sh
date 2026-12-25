#!/usr/bin/env bash
# One-shot idempotent Linux dependency installer for the Dista monorepo.
# Tested on Ubuntu 24.04 LTS (native Linux & WSL2). Reads all pinned versions
# directly from harness/profile.json so there is zero version drift.
#
# Usage:
#   bash scripts/setup_linux.sh [--skip-apt] [--verify-only] [--sdk-root <dir>]

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROFILE_PATH="${REPO_ROOT}/harness/profile.json"

SKIP_APT=0
VERIFY_ONLY=0
SDK_ROOT="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-$HOME/Android/Sdk}}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-apt)
      SKIP_APT=1
      shift
      ;;
    --verify-only)
      VERIFY_ONLY=1
      shift
      ;;
    --sdk-root)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --sdk-root requires a directory argument" >&2
        exit 2
      fi
      SDK_ROOT="$2"
      shift 2
      ;;
    -h|--help)
      sed -n '2,10p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      echo "ERROR: unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

log() {
  printf '\n\033[1;34m[dista-setup]\033[0m %s\n' "$*"
}

warn() {
  printf '\033[1;33m[dista-setup WARN]\033[0m %s\n' "$*" >&2
}

die() {
  printf '\033[1;31m[dista-setup ERROR]\033[0m %s\n' "$*" >&2
  exit 1
}

if [[ "$(uname -s)" != "Linux" ]]; then
  die "This script targets Linux (detected: $(uname -s))."
fi

if [[ ! -f "$PROFILE_PATH" ]]; then
  die "Cannot find harness/profile.json at ${PROFILE_PATH}"
fi

if [[ "$SDK_ROOT" == /mnt/* ]]; then
  die "ANDROID_HOME/SDK_ROOT must live on a native Linux filesystem, not /mnt/* (${SDK_ROOT})."
fi

export PATH="$HOME/.local/bin:$PATH"

run_sudo() {
  if [[ "${EUID}" -eq 0 ]]; then
    "$@"
  elif command -v sudo >/dev/null 2>&1; then
    sudo "$@"
  else
    die "Need root or sudo to run: $*"
  fi
}

detect_jdk_major() {
  local java_bin="$1"
  local out
  out="$("$java_bin" -version 2>&1 || true)"
  echo "$out" | sed -nE 's/.*version "([0-9]+).*/\1/p' | head -n 1
}

find_jdk_home() {
  local required_major="$1"
  local candidate
  if [[ -n "${JAVA_HOME:-}" && -x "${JAVA_HOME}/bin/java" ]]; then
    if [[ "$(detect_jdk_major "${JAVA_HOME}/bin/java")" == "$required_major" ]]; then
      echo "$JAVA_HOME"
      return 0
    fi
  fi
  for candidate in \
    "/usr/lib/jvm/java-${required_major}-openjdk-amd64" \
    "/usr/lib/jvm/java-${required_major}-openjdk-arm64" \
    "/usr/lib/jvm/temurin-${required_major}-jdk-amd64" \
    "/usr/lib/jvm/temurin-${required_major}-jdk-arm64" \
    /usr/lib/jvm/*jdk*"${required_major}"* \
    /usr/lib/jvm/*"${required_major}"*; do
    if [[ -d "$candidate" && -x "$candidate/bin/java" ]]; then
      if [[ "$(detect_jdk_major "$candidate/bin/java")" == "$required_major" ]]; then
        echo "$candidate"
        return 0
      fi
    fi
  done
  if command -v java >/dev/null 2>&1; then
    if [[ "$(detect_jdk_major "$(command -v java)")" == "$required_major" ]]; then
      local real_java
      real_java="$(readlink -f "$(command -v java)")"
      dirname "$(dirname "$real_java")"
      return 0
    fi
  fi
  return 1
}

find_sdkmanager() {
  local sdk_dir="$1"
  local found
  found="$(find "$sdk_dir/cmdline-tools" -maxdepth 3 -type f -name sdkmanager 2>/dev/null | sort -V | tail -n 1 || true)"
  if [[ -n "$found" && -x "$found" ]]; then
    echo "$found"
    return 0
  fi
  return 1
}

upsert_shell_block() {
  local rc_file="$1"
  local block_content="$2"
  local begin_marker="# >>> DISTA_LINUX_ENV >>>"
  local end_marker="# <<< DISTA_LINUX_ENV <<<"

  touch "$rc_file"
  python3 - "$rc_file" "$begin_marker" "$end_marker" "$block_content" <<'PY'
import sys
from pathlib import Path

rc_path = Path(sys.argv[1])
begin_m, end_m, block = sys.argv[2], sys.argv[3], sys.argv[4]
text = rc_path.read_text(encoding="utf-8") if rc_path.exists() else ""

lines = text.splitlines()
out = []
inside = False
for line in lines:
    if line.strip() == begin_m:
        inside = True
        continue
    if line.strip() == end_m:
        inside = False
        continue
    if not inside:
        out.append(line)

while out and out[-1] == "":
    out.pop()

if out:
    out.append("")
out.append(begin_m)
out.extend(block.splitlines())
out.append(end_m)
out.append("")
rc_path.write_text("\n".join(out), encoding="utf-8")
PY
}

# Read pinned versions from harness/profile.json
read_profile_vars() {
  python3 - "$PROFILE_PATH" <<'PY'
import json, shlex, sys
p = json.load(open(sys.argv[1], encoding="utf-8"))
tc = p["toolchain"]
vals = {
    "PY_MIN_VER": tc["python"]["min_version"],
    "CLANG_FORMAT_VER": tc["native"]["clang_format"],
    "CLANG_TIDY_VER": tc["native"]["clang_tidy"],
    "JDK_MAJOR": str(tc["android"]["jdk_major"]),
}
for k, v in vals.items():
    print(f"{k}={shlex.quote(v)}")
PY
}

if [[ "$VERIFY_ONLY" -eq 0 && "$SKIP_APT" -eq 0 ]]; then
  if command -v apt-get >/dev/null 2>&1; then
    log "Step 1/6: Installing system packages via apt-get (C++, CMake, Ninja, Python, JDK 21, utilities)..."
    run_sudo env DEBIAN_FRONTEND=noninteractive apt-get update -y
    run_sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y \
      build-essential \
      binutils \
      ca-certificates \
      cmake \
      curl \
      git \
      gnupg \
      ninja-build \
      openjdk-21-jdk \
      pkg-config \
      python3 \
      python3-dev \
      python3-pip \
      python3-venv \
      unzip \
      wget \
      zip
    if ! command -v gh >/dev/null 2>&1; then
      if apt-cache show gh >/dev/null 2>&1; then
        run_sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y gh || true
      else
        warn "GitHub CLI (gh) not in default apt repos; install optionally from https://cli.github.com/"
      fi
    fi
  else
    warn "apt-get not found; skipping OS package install. Ensure g++, cmake, ninja, python3>=3.12, openjdk-21, git, curl, unzip are installed."
  fi
fi

command -v python3 >/dev/null 2>&1 || die "python3 is required to parse harness/profile.json."
eval "$(read_profile_vars)"

if [[ "$VERIFY_ONLY" -eq 0 ]]; then
  log "Step 2/6: Installing uv (for Python venv & pinned clang-format/clang-tidy)..."
  if ! command -v uv >/dev/null 2>&1; then
    curl -LsSf https://astral.sh/uv/install.sh | sh
    export PATH="$HOME/.local/bin:$PATH"
  fi
  command -v uv >/dev/null 2>&1 || die "uv installation failed or ~/.local/bin is not writable."
  uv --version

  log "Step 3/6: Creating project virtualenv (.venv) and installing research[dev,plot]..."
  VENV_DIR="${REPO_ROOT}/.venv"
  if [[ ! -x "${VENV_DIR}/bin/python" ]]; then
    uv venv --python ">=${PY_MIN_VER}" "${VENV_DIR}"
  fi
  uv pip install --python "${VENV_DIR}/bin/python" --upgrade pip
  uv pip install --python "${VENV_DIR}/bin/python" -e "${REPO_ROOT}/research[dev,plot]"

  log "Step 4/6: Installing pinned clang-format==${CLANG_FORMAT_VER} and clang-tidy==${CLANG_TIDY_VER} via uv tool..."
  uv tool install --force "clang-format==${CLANG_FORMAT_VER}"
  uv tool install --force "clang-tidy==${CLANG_TIDY_VER}"

  log "Step 5/6: Installing Android SDK command-line tools and pinned packages into ${SDK_ROOT}..."
  JAVA_HOME_DETECTED="$(find_jdk_home "$JDK_MAJOR" || true)"
  if [[ -z "$JAVA_HOME_DETECTED" ]]; then
    die "JDK ${JDK_MAJOR} not found. Install openjdk-${JDK_MAJOR}-jdk and re-run."
  fi
  export JAVA_HOME="$JAVA_HOME_DETECTED"
  export PATH="$JAVA_HOME/bin:$PATH"

  mkdir -p "$SDK_ROOT"
  SDKMANAGER="$(find_sdkmanager "$SDK_ROOT" || true)"
  if [[ -z "$SDKMANAGER" ]]; then
    log "Downloading official Android SDK cmdline-tools for Linux..."
    TMP_DIR="$(mktemp -d)"
    trap 'rm -rf "$TMP_DIR"' EXIT
    python3 - "$TMP_DIR/cmdline-tools.zip" <<'PY'
import hashlib, sys, urllib.request, xml.etree.ElementTree as ET
from pathlib import Path

repo_url = "https://dl.google.com/android/repository/repository2-3.xml"
xml_bytes = urllib.request.urlopen(repo_url, timeout=30).read()
root = ET.fromstring(xml_bytes)

candidates = []
for pkg in root.findall(".//remotePackage"):
    path = pkg.attrib.get("path", "")
    if not path.startswith("cmdline-tools;"):
        continue
    rev = pkg.find("revision")
    maj = int(rev.findtext("major", "0")) if rev is not None else 0
    min_ = int(rev.findtext("minor", "0")) if rev is not None else 0
    is_latest = 1 if path == "cmdline-tools;latest" else 0
    for arch in pkg.findall(".//archive"):
        if arch.findtext("host-os") != "linux":
            continue
        complete = arch.find("complete")
        if complete is None:
            continue
        url = complete.findtext("url")
        checksum = complete.findtext("checksum")
        if url:
            candidates.append((maj, min_, is_latest, url, checksum or ""))

if not candidates:
    raise SystemExit("ERROR: Could not resolve Linux cmdline-tools package from Google repository XML")

candidates.sort()
_, _, _, rel_url, expected_sha1 = candidates[-1]
dl_url = rel_url if rel_url.startswith("http") else f"https://dl.google.com/android/repository/{rel_url}"
out_path = Path(sys.argv[1])
print(f"Downloading {dl_url} ...")
urllib.request.urlretrieve(dl_url, out_path)

if expected_sha1:
    h = hashlib.sha1()
    with out_path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    actual = h.hexdigest()
    if actual.lower() != expected_sha1.lower():
        raise SystemExit(f"ERROR: SHA-1 mismatch for {dl_url}: expected {expected_sha1}, got {actual}")
    print(f"SHA-1 verified: {actual}")
PY
    mkdir -p "$TMP_DIR/extract"
    unzip -qq "$TMP_DIR/cmdline-tools.zip" -d "$TMP_DIR/extract"
    mkdir -p "$SDK_ROOT/cmdline-tools"
    rm -rf "$SDK_ROOT/cmdline-tools/latest"
    mv "$TMP_DIR/extract/cmdline-tools" "$SDK_ROOT/cmdline-tools/latest"
    rm -rf "$TMP_DIR"
    trap - EXIT
    SDKMANAGER="$SDK_ROOT/cmdline-tools/latest/bin/sdkmanager"
  fi

  export ANDROID_HOME="$SDK_ROOT"
  export ANDROID_SDK_ROOT="$SDK_ROOT"

  log "Accepting Android SDK licenses and installing pinned packages from harness/profile.json..."
  set +o pipefail
  yes | "$SDKMANAGER" --sdk_root="$SDK_ROOT" --licenses >/dev/null || true
  set -o pipefail

  mapfile -t SDK_PKGS < <(python3 "${REPO_ROOT}/harness/runner.py" sdk-packages)
  "$SDKMANAGER" --sdk_root="$SDK_ROOT" "${SDK_PKGS[@]}"

  log "Warming Gradle Wrapper (downloads and verifies pinned Gradle SHA-256)..."
  "${REPO_ROOT}/android/gradlew" -p "${REPO_ROOT}/android" --version

  SDKMANAGER_BIN_DIR="$(dirname "$SDKMANAGER")"
  SHELL_BLOCK="$(cat <<EOF
export JAVA_HOME="${JAVA_HOME}"
export ANDROID_HOME="${SDK_ROOT}"
export ANDROID_SDK_ROOT="${SDK_ROOT}"
export PATH="\$HOME/.local/bin:\$JAVA_HOME/bin:\$ANDROID_HOME/platform-tools:${SDKMANAGER_BIN_DIR}:\$PATH"
EOF
)"
  upsert_shell_block "$HOME/.bashrc" "$SHELL_BLOCK"
  if [[ -f "$HOME/.profile" ]]; then
    upsert_shell_block "$HOME/.profile" "$SHELL_BLOCK"
  fi
  log "Updated ~/.bashrc (and ~/.profile if present) with Dista Linux environment exports."
fi

log "Step 6/6: Verifying installed toolchains and harness self-tests..."
JAVA_HOME_DETECTED="$(find_jdk_home "$JDK_MAJOR" || true)"
if [[ -n "$JAVA_HOME_DETECTED" ]]; then
  export JAVA_HOME="$JAVA_HOME_DETECTED"
  export PATH="$JAVA_HOME/bin:$PATH"
fi
export ANDROID_HOME="$SDK_ROOT"
export ANDROID_SDK_ROOT="$SDK_ROOT"
SDKMANAGER="$(find_sdkmanager "$SDK_ROOT" || true)"
if [[ -n "$SDKMANAGER" ]]; then
  export PATH="$(dirname "$SDKMANAGER"):$PATH"
fi
export PATH="$ANDROID_HOME/platform-tools:$HOME/.local/bin:$PATH"

if [[ -x "${REPO_ROOT}/.venv/bin/python" ]]; then
  export PATH="${REPO_ROOT}/.venv/bin:$PATH"
fi

cd "$REPO_ROOT"
python3 -m unittest discover -s harness/tests -v
python3 harness/runner.py doctor --env

cat <<EOF

========================================================================
Dista Linux environment setup COMPLETE!
Next steps in a new shell:
  source ~/.bashrc
  source .venv/bin/activate
  python3 harness/runner.py doctor
  python3 harness/runner.py run ci

Read docs/CHECKPOINT.md to resume work from the exact handoff point.
========================================================================
EOF
