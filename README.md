# Pure Pixel 17.2 R13 (K7) for Lenovo TB132FU

This branch contains the Linux 6.12 kernel shared by Android and the Arch
Linux preview on the Lenovo Tab P11 Pro Gen 2. The R13/K7 kernel is based on
[Linux 6.12.119](https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/tag/?h=v6.12.119)
at `e2e4b92c2b2a3ae78423cb343951cb5d2241b405`.

The device drivers and GPU sources retain their original copyright and license
notices. See [COPYING](COPYING) and the individual source files.

## Supported hardware

Lenovo Tab P11 Pro Gen 2 (TB132FU), including the **CN (PRC)** and **ROW** variants.

## Release information

See the [Pure Pixel XDA thread](https://xdaforums.com/t/rom-17-tb132fu-pure-pixel-17-r6-cp2a-260605-016.4798867/)
for release announcements and installation instructions. The R13/K7 source
snapshot is tagged [purepixel17-r13-k7](https://github.com/error311/tb132fu-kernel/tree/purepixel17-r13-k7).

## Changes in K7

K7 improves PPS charge retention, fixed USB Power Delivery selection and
USB reconnect behavior. The first charge-pump safety check can briefly
interrupt input power. Charging rates still depend on the source, cable,
dock, battery level and tablet load.

The video changes cover decoder scheduling, early stream shutdown, playback
after switching apps, and encoder resume for screen casting. Closing a
decoder now allows an admitted job to finish and checks deferred buffer
release before completing shutdown. Multiple active videos can still stutter.

The display changes add SDR color-management options and separate Vibrant
controls for SDR and HDR. The external display path also improves audio
handover when connecting or reconnecting HDMI.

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

## Branch history

`purepixel17-tb132fu-r13` is the current source branch. R8 through R13 extend the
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

Use the AOSP Clang r536225 toolchain, its LLVM tools, and compatible Rust and
bindgen tools on PATH. Install the host build dependencies and run these
commands from the source root.

```sh
mkdir -p out
cp tb132fu/configs/r7-k1.config out/.config
export KCONFIG_EXT_PREFIX=tb132fu-device-modules/
export KCFLAGS=-D__ANDROID_COMMON_KERNEL__
export LOCALVERSION=
make ARCH=arm64 LLVM=1 LLVM_IAS=1 O="$PWD/out" olddefconfig
make ARCH=arm64 LLVM=1 LLVM_IAS=1 O="$PWD/out" Image.gz modules
```

Keep kernel modules paired with the image and configuration used to build
them. Prepared Android images require the device build, the fitted Lenovo
device-tree inputs, and the appropriate locally obtained firmware. The kernel
configuration refers to a local module-signing key path.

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

- [Native Arch Linux integration](https://github.com/error311/tb132fu-arch/tree/purepixel17-r13-k7)
- [Android device tree](https://github.com/error311/android_device_lenovo_tb132fu/tree/purepixel17-r13-k7)
- [Android platform integration](https://github.com/error311/purepixel17-tb132fu-platform/tree/purepixel17-r13-k7)
- [R6/K52 kernel branch](https://github.com/error311/tb132fu-kernel/tree/tb132fu-purepixel17-r6-k52)

See [CONTRIBUTING.md](CONTRIBUTING.md) for kernel changes.
