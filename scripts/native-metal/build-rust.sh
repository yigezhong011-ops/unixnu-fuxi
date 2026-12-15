#!/bin/bash
# NativeMetal native-metal-v2-ffi for arm64e-apple-ios (ported from marble build_ios18_native_metal.py build_rust_ffi)
set -e
export PATH=$HOME/.cargo/bin:$HOME/ci/env/bin:$PATH
export RUSTC_BOOTSTRAP=1 IPHONEOS_DEPLOYMENT_TARGET=27.0 CARGO_TARGET_DIR=$HOME/nm/cargo-target
SYSROOT=$(rustc +1.98.0 --print sysroot)
V=$SYSROOT/lib/rustlib/src/rust/library/vendor
ls -d $V >/dev/null
cargo +1.98.0 -Z build-std=std,panic_unwind build --release --offline \
  --config "source.crates-io.replace-with=\"rust-std-vendor\"" \
  --config "source.rust-std-vendor.directory=\"$V\"" \
  --manifest-path $HOME/nm/NativeMetal/Cargo.toml --target arm64e-apple-ios -p native-metal-v2-ffi
A=$CARGO_TARGET_DIR/arm64e-apple-ios/release/libnative_metal_v2_ffi.a
mkdir -p $HOME/nm/out
llvm-objcopy --redefine-sym=_pthread_create=_nmb_pac_pthread_create --redefine-sym=__tlv_atexit=_nmb_pac_tlv_atexit \
  --redefine-sym=_atexit=_nmb_pac_atexit --redefine-sym=___cxa_atexit=_nmb_pac_cxa_atexit \
  --redefine-sym=__dyld_register_func_for_add_image=_nmb_pac_dyld_register_func_for_add_image \
  --redefine-sym=__Unwind_Backtrace=_nmb_pac_Unwind_Backtrace --redefine-sym=_dlsym=_nmb_pac_dlsym \
  $A $HOME/nm/out/libnative_metal_v2_ffi_pac.a
ls -la $HOME/nm/out/libnative_metal_v2_ffi_pac.a
echo RUST DONE
