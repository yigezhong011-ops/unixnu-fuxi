#!/bin/bash
# NativeAdrenoMetal.bundle (NativeMetal V2) for iOS 27 fuxi, ported from marble build_ios18_native_metal.py
# (compile_cpp_objects + main link/sign steps; no MarblePhoneUI.dylib, no baseline-addon extras).
set -e
export PATH=$HOME/ci/env/bin:$PATH
NM=$HOME/nm; R=$NM/NativeMetal; MS=$NM/mesa-85fda3b3; MB=$NM/mesa-native-ios27; O=$NM/out; OBJ=$O/obj
SDK=$(xcrun --sdk iphoneos --show-sdk-path); T="-target arm64e-apple-ios27.0 -isysroot $SDK"
mkdir -p $OBJ
COMMON="xcrun clang++ $T -std=c++20 -O2 -g -fstack-protector-strong -Wno-missing-field-initializers -Wno-unused-parameter -Wno-deprecated-declarations"
PM4="-I$R/schema/include -I$R/cpp/pm4-a740/include -I$R/cpp/pm4-a740/third_party/mesa-registers/generated"
AIR="-DHAVE_FUNC_ATTRIBUTE_PACKED=1 -DNM_AIR_HAS_MESA=1 -DNDEBUG -I$R/schema/include -I$R/cpp/air-to-nir/include -isystem $MS/include -isystem $MS/src -isystem $MS/src/compiler -isystem $MS/src/compiler/nir -isystem $MS/src/freedreno -isystem $MS/src/freedreno/common -isystem $MS/src/freedreno/ir3 -isystem $MB/src -isystem $MB/src/compiler -isystem $MB/src/compiler/nir -isystem $MB/src/freedreno/ir3 -isystem $MB/src/freedreno/isa"
xcrun clang $T -std=c11 -O2 -g -fstack-protector-strong -c $R/objc/NativeAdrenoMetalV2/RustPacBoundary.c -o $OBJ/RustPacBoundary.o &
for s in ib_writer emitter sysmem_3d gmem_a740 ubwc_a740 descriptors_a740; do $COMMON $PM4 -DNDEBUG -c $R/cpp/pm4-a740/src/$s.cpp -o $OBJ/pm4_$s.o & done
wait
for s in mtlb_parser bitcode_reader air_metadata air_to_nir ir3_pipeline air_to_nir_cabi air_cache; do $COMMON $AIR -c $R/cpp/air-to-nir/src/$s.cpp -o $OBJ/air_$s.o & done
$COMMON -fobjc-arc -DNDEBUG -c $O/FuxiSupport.mm -o $OBJ/FuxiSupport.o &
$COMMON -fobjc-arc -DNDEBUG $PM4 -I$R/cpp/air-to-nir/include -I$R/objc/NativeAdrenoMetalV2 -c $R/objc/NativeAdrenoMetalV2/NativeAdrenoMetalV2.mm -o $OBJ/NativeAdrenoMetalV2.o &
wait
ls $OBJ | wc -l
B=$O/NativeAdrenoMetal.bundle; rm -rf $B; mkdir -p $B
LIBS=""; for l in src/freedreno/ir3/libfreedreno_ir3.a src/freedreno/isa/libir3encode.a src/freedreno/isa/libir3decode.a src/freedreno/common/libfreedreno_common.a src/compiler/nir/libnir.a src/compiler/isaspec/libisaspec.a src/compiler/libcompiler.a src/util/libmesa_util.a src/c11/impl/libmesa_util_c11.a src/util/libmesa_util_simd.a src/util/blake3/libblake3.a; do LIBS="$LIBS $MB/$l"; done
xcrun clang++ $T -bundle -O2 $OBJ/*.o $O/libnative_metal_v2_ffi_pac.a $LIBS -Wl,-dead_strip -Wl,-map,$O/NativeAdrenoMetal.map -lobjc -lc++ -lz -framework Foundation -framework Metal -framework IOSurface -framework CoreFoundation -o $B/NativeAdrenoMetal
python3 $NM/marble/ios18/source/scripts/rust-pac-rewrite.py $B/NativeAdrenoMetal $O/NativeAdrenoMetal.map libnative_metal_v2_ffi_pac.a
strip -x $B/NativeAdrenoMetal
otool -L $B/NativeAdrenoMetal
cp $HOME/ci/work/UniXNU/build/adreno-metal-plugin27/NativeAdrenoMetal.bundle/Info.plist $B/Info.plist
codesign --force --sign - --pagesize 4096 --identifier org.blu-sharky.NativeAdrenoMetal $B
codesign --verify --strict $B && codesign -dvvv $B 2>&1 | grep -E "CDHash=|Page size"
echo BUNDLE DONE
