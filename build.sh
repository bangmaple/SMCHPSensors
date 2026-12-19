#!/usr/bin/env bash
# build.sh: SMCHPSensors.kext (VirtualSMC plugin), command-line build without Xcode:
#   OUTDIR=<dir> VERSION=1.2.2 VSMC=<VirtualSMC checkout> DEPS=<dir with MacKernelSDK/ and Lilu/> bash build.sh
#   VirtualSMC SDK = acidanthera/VirtualSMC ebea726 (headers only), Lilu 05001c3 (1.7.3,
#   headers only), MacKernelSDK 3f75008, Apple clang.  Builds twice and checks the sha is identical; stages smc/.
set -euo pipefail
HERE="${OUTDIR:?}"
SRC=${SRC:-$(cd "$(dirname "$0")" && pwd)/SMCHPSensors}; VSMC=${VSMC:?VirtualSMC checkout}
DEPS=${DEPS:?dir with MacKernelSDK and Lilu}; SDK=$DEPS/MacKernelSDK; LILU=$DEPS/Lilu/Lilu
VERSION=${VERSION:-1.2.2}; RES=$(clang -print-resource-dir)
one() {
  local OUT=$1 W; W=$(mktemp -d "${TMPDIR:-/tmp}/smchps.XXXX")
  mkdir -p "$W/inc"; ln -s "$LILU/Headers" "$W/inc/Headers"; ln -s "$VSMC/VirtualSMCSDK" "$W/inc/VirtualSMCSDK"
  local FLAGS=(-arch x86_64 -mmacosx-version-min=10.8 -mkernel -fapple-kext -O2 -fno-common -fno-builtin
    -fno-stack-protector -nostdinc -fvisibility=hidden -fvisibility-inlines-hidden -fno-asynchronous-unwind-tables -mmmx -msse -msse2 -mfpmath=sse
    -DKERNEL -DKERNEL_PRIVATE -DDRIVER_PRIVATE -D__APPLE_API_PRIVATE -DPRODUCT_NAME=SMCHPSensors -DMODULE_VERSION=$VERSION
    -I"$W/inc" -I"$SDK/Headers" -isystem "$RES/include"
    -ffile-prefix-map="$SRC"=SMCHPSensors -ffile-prefix-map="$VSMC"=VirtualSMC -ffile-prefix-map="$DEPS"=deps -ffile-prefix-map="$W"=build
    -Wno-unknown-warning-option -Wno-ossharedptr-misuse -Wno-vla -Wno-stdlibcxx-not-found -Wno-deprecated-declarations
    -Wno-inconsistent-missing-override -Wno-macro-redefined)
  clang++ "${FLAGS[@]}" -std=gnu++14 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit \
    -c "$SRC/SMCHPSensors.cpp" -o "$W/s.o" 2> "$W/warn.txt" || { cat "$W/warn.txt" >&2; exit 1; }
  cat > "$W/kmod.c" <<K
#include <mach/mach_types.h>
extern kern_return_t SMCHPSensors_kern_start(kmod_info_t *ki, void *d);
extern kern_return_t SMCHPSensors_kern_stop(kmod_info_t *ki, void *d);
__attribute__((visibility("default"))) KMOD_EXPLICIT_DECL(org.hackintosh.hp.SMCHPSensors, "$VERSION", SMCHPSensors_kern_start, SMCHPSensors_kern_stop)
__private_extern__ kmod_start_func_t *_realmain = SMCHPSensors_kern_start;
__private_extern__ kmod_stop_func_t  *_antimain = SMCHPSensors_kern_stop;
__private_extern__ int _kext_apple_cc = __APPLE_CC__;
K
  clang "${FLAGS[@]}" -c "$W/kmod.c" -o "$W/kmod.o"
  local K=$OUT/SMCHPSensors.kext; rm -rf "$K"; mkdir -p "$K/Contents/MacOS"
  sed "s/VERSION/$VERSION/g" "$SRC/Info.plist" > "$K/Contents/Info.plist"; plutil -lint "$K/Contents/Info.plist" >/dev/null
  clang++ -arch x86_64 -mmacosx-version-min=10.8 -nostdlib -Wl,-kext,-export_dynamic -Wl,-undefined,dynamic_lookup \
    -o "$K/Contents/MacOS/SMCHPSensors" "$W/s.o" "$W/kmod.o" -L"$SDK/Library/x86_64" -lkmodc++ -lkmod "$RES/lib/darwin/libclang_rt.cc_kext.a"
  [ -s "$W/warn.txt" ] && { echo "warnings:"; cat "$W/warn.txt"; }
  rm -rf "$W"
}
B=$(mktemp -d "${TMPDIR:-/tmp}/smchpsb.XXXX"); trap 'rm -rf "$B"' EXIT
one "$B/1"; one "$B/2"
a=$(shasum -a 256 "$B/1/SMCHPSensors.kext/Contents/MacOS/SMCHPSensors" | cut -c1-64); b=$(shasum -a 256 "$B/2/SMCHPSensors.kext/Contents/MacOS/SMCHPSensors" | cut -c1-64)
echo "builds: $a / $b"; [ "$a" = "$b" ] || { echo "not reproducible" >&2; exit 1; }
echo "undefined symbols:"; nm -u "$B/1/SMCHPSensors.kext/Contents/MacOS/SMCHPSensors" | tr '\n' ' '; echo
rm -rf "$HERE/smc/SMCHPSensors.kext"; mkdir -p "$HERE/smc"; ditto "$B/1/SMCHPSensors.kext" "$HERE/smc/SMCHPSensors.kext"
echo "clang: $(clang --version | head -1)"
shasum -a 256 "$HERE/smc/SMCHPSensors.kext/Contents/MacOS/SMCHPSensors" "$HERE/smc/SMCHPSensors.kext/Contents/Info.plist"
