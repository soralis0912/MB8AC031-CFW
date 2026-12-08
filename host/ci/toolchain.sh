#!/bin/sh
# Build a bare cross toolchain (binutils + the C compiler only, no libc, no
# libgcc) from the upstream GNU release tarballs.  This is the recipe in
# docs/toolchain.md as a script, for CI and for anyone who wants it done in
# one go.
#
#     host/ci/toolchain.sh fr30-elf       $HOME/opt/fr30-elf
#     host/ci/toolchain.sh arm-none-eabi  $HOME/opt/arm-none-eabi
#
# Needs a host C/C++ compiler, make, curl, xz, and the GMP / MPFR / MPC and
# zlib development files (Debian/Ubuntu: build-essential libgmp-dev
# libmpfr-dev libmpc-dev zlib1g-dev).  BINUTILS_VERSION / GCC_VERSION /
# JOBS / WORK override the defaults below.
#
# Every tarball is checked against a SHA-256 before it is unpacked.  The
# sums below are for the default versions; they were taken from tarballs
# whose GPG signatures checked out against the GNU keyring
# (https://ftp.gnu.org/gnu/gnu-keyring.gpg).  Another version needs its
# sum in BINUTILS_SHA256 / GCC_SHA256, or the script stops.
set -eu

target=${1:?usage: toolchain.sh <target> <prefix>}
prefix=${2:?usage: toolchain.sh <target> <prefix>}
binutils=${BINUTILS_VERSION:-2.43.1}
gcc=${GCC_VERSION:-14.2.0}
jobs=${JOBS:-$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 2)}
work=${WORK:-$(mktemp -d)}
mirror=${GNU_MIRROR:-https://ftpmirror.gnu.org/gnu}

case $binutils in
    2.43.1) binutils_sum=13f74202a3c4c51118b797a39ea4200d3f6cfbe224da6d1d95bb938480132dfd ;;
    *)      binutils_sum= ;;
esac
case $gcc in
    14.2.0) gcc_sum=a7b39bc69cbf9e25826c5a60ab26477001f7c08d85cec04bc0e29cabed6f3cc9 ;;
    *)      gcc_sum= ;;
esac
binutils_sum=${BINUTILS_SHA256:-$binutils_sum}
gcc_sum=${GCC_SHA256:-$gcc_sum}
[ -n "$binutils_sum" ] || { echo "no SHA-256 for binutils $binutils: set BINUTILS_SHA256" >&2; exit 1; }
[ -n "$gcc_sum" ] || { echo "no SHA-256 for gcc $gcc: set GCC_SHA256" >&2; exit 1; }

mkdir -p "$work"
cd "$work"

sha256() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$1" | cut -d' ' -f1
    else
        shasum -a 256 "$1" | cut -d' ' -f1
    fi
}

# fetch <dir> <file> <sha256>.  A mirror is not trusted, so the sum decides;
# a file already here is checked the same way.
fetch() {
    # ftpmirror.gnu.org redirects to a nearby mirror; ftp.gnu.org is the
    # fallback when that mirror is having a bad day
    if [ -f "$2" ] && [ "$(sha256 "$2")" != "$3" ]; then
        rm -f "$2"
    fi
    [ -f "$2" ] || curl -fsSL --proto '=https' --retry 3 -o "$2" "$mirror/$1/$2" ||
        curl -fsSL --proto '=https' --retry 3 -o "$2" "https://ftp.gnu.org/gnu/$1/$2"
    got=$(sha256 "$2")
    if [ "$got" != "$3" ]; then
        echo "$2: SHA-256 $got, expected $3" >&2
        rm -f "$2"
        exit 1
    fi
}

fetch binutils "binutils-$binutils.tar.xz" "$binutils_sum"
fetch "gcc/gcc-$gcc" "gcc-$gcc.tar.xz" "$gcc_sum"
[ -d "binutils-$binutils" ] || tar xf "binutils-$binutils.tar.xz"
[ -d "gcc-$gcc" ] || tar xf "gcc-$gcc.tar.xz"

# makeinfo is often missing; MAKEINFO=true keeps the doc step from failing.
# The bundled zlib breaks stdio.h on macOS, so use the system one.
rm -rf build-binutils && mkdir build-binutils && cd build-binutils
"../binutils-$binutils/configure" --target="$target" --prefix="$prefix" \
    --disable-gdb --disable-sim --disable-nls --disable-werror \
    --with-system-zlib
make -j"$jobs" MAKEINFO=true all-binutils all-gas all-ld
make MAKEINFO=true install-binutils install-gas install-ld
cd ..

# all-gcc only: the firmware is -ffreestanding and needs neither libgcc nor
# a libc, and `make all` would stop trying to build libgcc
rm -rf build-gcc && mkdir build-gcc && cd build-gcc
PATH="$prefix/bin:$PATH" "../gcc-$gcc/configure" --target="$target" \
    --prefix="$prefix" --enable-languages=c --without-headers --with-newlib \
    --with-system-zlib --disable-nls --disable-shared --disable-threads \
    --disable-libssp --disable-libquadmath --disable-libatomic \
    --disable-libgomp --disable-werror --disable-bootstrap
PATH="$prefix/bin:$PATH" make -j"$jobs" MAKEINFO=true all-gcc
make MAKEINFO=true install-gcc
cd ..

"$prefix/bin/$target-gcc" --version | head -n 1
