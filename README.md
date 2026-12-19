# Pure Pixel 17.2 R14 (K8) for Lenovo TB132FU

This branch contains the Linux 6.12 kernel shared by Android and the Arch
Linux ARM desktop on the Lenovo Tab P11 Pro Gen 2. The R14/K8 kernel is based on
[Linux 6.12.119](https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/tag/?h=v6.12.119)
at `e2e4b92c2b2a3ae78423cb343951cb5d2241b405`.

The device drivers and GPU sources retain their original copyright and license
notices. See [COPYING](COPYING) and the individual source files.

## Supported hardware

Lenovo Tab P11 Pro Gen 2 (TB132FU), including the **CN (PRC)** and **ROW** variants.

## Release information

See the [Pure Pixel XDA thread](https://xdaforums.com/t/rom-17-tb132fu-pure-pixel-17-r6-cp2a-260605-016.4798867/)
for release announcements and installation instructions. The R14/K8 source
snapshot is tagged [purepixel17-r14-k8-rev2](https://github.com/error311/tb132fu-kernel/tree/purepixel17-r14-k8-rev2).

## Changes in K8

Revision 2 fixes two video playback problems. Switching between live
VP9 streams could leave the player showing a single frame while audio
continued. Closing picture-in-picture could also stall the Android
interface when the display driver rejected a 10-bit layer.

K8 requests more memory bandwidth for demanding CPU workloads, releases
the request as demand falls and checks for a late controller response
before reporting a timeout. GPU frequency scaling now uses elapsed time to
limit the startup delay. The display handles premultiplied ARGB8888 layers.

The pogo keyboard can retry an invalid startup reply and receives screen
state changes. The touchpad driver verifies transfer completion and gives
the touchpad more time to respond on resume.

The common release string is `6.12.119-tb132fu-K8`. Use
`tb132fu/configs/purepixel.config` for this version. The historical K1
configuration remains available for older branches.

## External Wi-Fi driver

The Wi-Fi Direct fix is in the separate MediaTek Gen4m source tree.
[The two-file patch](tb132fu/patches/gen4m-p2p-scan.patch) records the
change against the previous radio sources. Apply it from the root of the
matching external module checkout, with `vendor/mediatek/kernel_modules`
below that directory. Check both input blobs before applying the change.
The original files carry MediaTek's GPLv2 or BSD license notice.

```sh
git apply --check /path/to/gen4m-p2p-scan.patch
git apply /path/to/gen4m-p2p-scan.patch
```

Build the module against the exact common kernel. The Android device tree
records the expected radio module hashes in its loader configuration.
Use the user build variant for the R14 external connectivity modules.

## Branch history

`purepixel17-tb132fu-r14-rev2` is the current source branch. R8 through R14 extend the
kernel history preserved in `tb132fu-6.12.y`.

`tb132fu-6.12-bringup` ends at the reconstructed R514 assembly. That commit
brings together the verified kernel core, device-module, and GPU source
checkpoints from the November 5 handoff. The maintained branch continues
through the November integration and upstream Linux stable merges.

The `tb132fu-6.12-archive-september-*` and `tb132fu-6.12-archive-r431-*` branches
are unsupported historical source references. They preserve selected source
changes and the forks we could verify. The history review excluded temporary
experiments, internal investigation records, and material with unclear
redistribution provenance.

## Build the kernel

Start with a clean checkout on an x86-64 Linux host. Install Git, GNU
Make, a host C toolchain, bc, flex, bison, Perl, Python 3, OpenSSL with
development headers, libelf, zlib, cpio and the usual archive utilities.

These are the AOSP prebuilts used for K8. Check each one out at its listed
revision in a separate directory below a common toolchain directory.
Choose that directory for `TOOLS` below. The host sysroot is listed for
builders who also want to reproduce the Android build host setup.

| Directory | AOSP repository | Revision |
| --- | --- | --- |
| aosp-clang | [Clang](https://android.googlesource.com/platform/prebuilts/clang/host/linux-x86/) | `2d4dcbff7cb42f360f368bacf51cfe711fd1cb0f` |
| aosp-rust | [Rust](https://android.googlesource.com/platform/prebuilts/rust/) | `5c78b1e636b2bf68d46a6980437590fddca64147` |
| clang-tools | [Clang tools](https://android.googlesource.com/platform/prebuilts/clang-tools/) | `c03d5bc912878cdcbdc38fcb003e94116b978956` |
| kernel-build-tools | [Kernel build tools](https://android.googlesource.com/kernel/prebuilts/build-tools/) | `811c6e2938d53b3c318d7635b03931601a68c765` |
| host-sysroot | [Host sysroot](https://android.googlesource.com/platform/prebuilts/gcc/linux-x86/host/x86_64-linux-glibc2.17-4.8/) | `81777ac458f7a91041c810dff65d1cdf3f41d790` |

Use Clang r536225, Rust 1.82.0, bindgen 0.69.5 and pahole 1.25. Run the
following commands from the kernel source root. Set `TOOLS` to the
absolute path of your toolchain directory first. The Mali makefiles
require an absolute source path when the output directory is inside the
checkout. `KBUILD_ABS_SRCTREE=1` handles that case.

```sh
mkdir -p out
cp tb132fu/configs/purepixel.config out/.config
export PATH="$TOOLS/aosp-clang/clang-r536225/bin:$TOOLS/aosp-rust/linux-x86/1.82.0/bin:$TOOLS/clang-tools/linux-x86/bin:$TOOLS/kernel-build-tools/linux-x86/bin:$PATH"
export LIBCLANG_PATH="$TOOLS/aosp-clang/clang-r536225/lib"
export RUST_LIB_SRC="$TOOLS/aosp-rust/linux-x86/1.82.0/lib/rustlib/src/rust/library"
export KCONFIG_EXT_PREFIX=tb132fu-device-modules/
export KCFLAGS=-D__ANDROID_COMMON_KERNEL__
export KBUILD_ABS_SRCTREE=1
export KBUILD_BUILD_USER=tb132fu-arch
export KBUILD_BUILD_HOST=arch-isolated-host
export KBUILD_BUILD_VERSION=1
export LOCALVERSION=
export KBUILD_BUILD_TIMESTAMP='Sat Dec 19 00:00:00 UTC 2026'
make ARCH=arm64 LLVM=1 LLVM_IAS=1 O="$PWD/out" olddefconfig
make ARCH=arm64 LLVM=1 LLVM_IAS=1 O="$PWD/out" Image.gz modules
```

Check `out/include/config/kernel.release` for `6.12.119-tb132fu-K8`.
The compressed kernel is `out/arch/arm64/boot/Image.gz`. A new module
certificate changes the binary hash. Keep your modules paired with the
kernel that built them. The separate connectivity drivers, Android
device tree, Lenovo device tree inputs and locally obtained firmware
are needed to assemble a complete tablet installation.

## Module signing for local builds

The supplied configuration uses the default
`CONFIG_MODULE_SIG_KEY="certs/signing_key.pem"`. With OpenSSL available, Kbuild
generates a local key and certificate in `out/certs/signing_key.pem` during the
kernel build if that file is absent. The kernel embeds the public certificate.
With `CONFIG_MODULE_SIG_ALL=y`, the `modules_install` target signs modules
with the corresponding key.

For a persistent developer key, keep your PEM-encoded private key and matching
X.509 certificate together in a file outside the checkout. After copying the
configuration into `out/.config`, set the key path before running
`olddefconfig`.

```sh
scripts/config --file out/.config --set-str MODULE_SIG_KEY \
  /absolute/path/to/local-module-signing.pem
```

Build the kernel and its modules together with that configuration. Keep the
private key out of Git. Kernel module signing is separate from Android OTA
package signing. [Linux module-signing guide](https://docs.kernel.org/6.12/admin-guide/module-signing.html)

## Related projects

- [Native Arch Linux integration](https://github.com/error311/tb132fu-arch/tree/purepixel17-r14-k8-rev2)
- [Android device tree](https://github.com/error311/android_device_lenovo_tb132fu/tree/purepixel17-r14-k8-rev2)
- [Android platform integration](https://github.com/error311/purepixel17-tb132fu-platform/tree/purepixel17-r14-k8-rev2)
- [R6/K52 kernel branch](https://github.com/error311/tb132fu-kernel/tree/tb132fu-purepixel17-r6-k52)

See [CONTRIBUTING.md](CONTRIBUTING.md) for kernel changes.
