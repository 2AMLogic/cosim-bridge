#!/usr/bin/env bash
# Install the pinned ngspice release from its tarball.
#
# Downloads the release archive, checks it against a SHA-256 the caller
# supplies, configures the source and runs make install under the prefix
# given: the release's own defaults (XSPICE and the KLU solver on), with X,
# readline and fftw3 off, which batch mode never uses and which would otherwise
# need their development packages. ngspice is only ever run as an external
# black-box program (CONTRIBUTING.md): its source is compiled here, never
# read. The configure, make and install logs are shown only when they fail.
#
# Usage: scripts/install-ngspice.sh <prefix>
#   <prefix>            where bin/ngspice and its library are installed.
#   NGSPICE_VERSION     the release, as its tarball is named (required).
#   NGSPICE_SHA256      the tarball's SHA-256 (required). CI's cache key
#                       repeats it, so the two pins must agree.
#   NGSPICE_BUILD_JOBS  make's -j. Default: nproc.
#
# Exit status: 0 installed, 1 a step failed, 2 usage or environment error.
set -euo pipefail

say() { printf '[install-ngspice] %s\n' "$*"; }
fail() { say "error: $*" >&2; exit 1; }
usage_error() { say "error: $*" >&2; exit 2; }

[[ $# -eq 1 && -n ${1:-} ]] || usage_error "usage: scripts/install-ngspice.sh <prefix>"
prefix="$1"
for name in NGSPICE_VERSION NGSPICE_SHA256; do
  [[ -n ${!name:-} ]] || usage_error "$name is not set; CI pins both in .github/workflows/ci.yml"
done
[[ $NGSPICE_SHA256 =~ ^[0-9a-f]{64}$ ]] || usage_error "NGSPICE_SHA256 is not a SHA-256 digest"
jobs="${NGSPICE_BUILD_JOBS:-$(nproc)}"

archive="ngspice-${NGSPICE_VERSION}.tar.gz"
url="https://sourceforge.net/projects/ngspice/files/ng-spice-rework/${NGSPICE_VERSION}/${archive}/download"
work="$(mktemp -d "${TMPDIR:-/tmp}/ngspice-${NGSPICE_VERSION}.XXXXXX")"
trap 'rm -rf -- "$work"' EXIT

say "downloading ${url}"
curl -fsSL --retry 3 -o "$work/$archive" "$url"
echo "$NGSPICE_SHA256  $work/$archive" | sha256sum --check --strict -

tar -xzf "$work/$archive" -C "$work"
source_dir="$work/ngspice-${NGSPICE_VERSION}"
[[ -x "$source_dir/configure" ]] || fail "$archive holds no configure script"

say "configuring"
(cd "$source_dir" && ./configure --prefix="$prefix" --with-x=no --with-readline=no --with-fftw3=no) \
  >"$work/configure.log" 2>&1 || { cat "$work/configure.log"; fail "configure failed"; }

say "building with -j$jobs"
make -C "$source_dir" -j"$jobs" >"$work/make.log" 2>&1 ||
  { tail -n 60 "$work/make.log"; fail "make failed"; }

say "installing under $prefix"
make -C "$source_dir" install >"$work/install.log" 2>&1 ||
  { tail -n 60 "$work/install.log"; fail "make install failed"; }

say "installed:"
"$prefix/bin/ngspice" --version
