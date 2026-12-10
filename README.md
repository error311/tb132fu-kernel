# Pure Pixel 17.2 R12 (K6) for Lenovo TB132FU

This branch contains the Linux 6.12 kernel shared by Android and the Arch
Linux preview on the Lenovo Tab P11 Pro Gen 2. The R12/K6 kernel is based on
[Linux 6.12.119](https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/tag/?h=v6.12.119)
at `e2e4b92c2b2a3ae78423cb343951cb5d2241b405`.

The device drivers and GPU sources retain their original copyright and license
notices. See [COPYING](COPYING) and the individual source files.

## Supported hardware

Lenovo Tab P11 Pro Gen 2 (TB132FU), including the **CN (PRC)** and **ROW** variants.

## Release information

See the [Pure Pixel XDA thread](https://xdaforums.com/t/rom-17-tb132fu-pure-pixel-17-r6-cp2a-260605-016.4798867/)
for release announcements and installation instructions. The R12/K6 source
snapshot is tagged [purepixel17-r12-k6](https://github.com/error311/tb132fu-kernel/tree/purepixel17-r12-k6).

## Changes in K6

K6 checks the MDP outstanding-request snapshot before powering down in standby.
For the observed register mismatch, it saves a verified settled value or defers
that suspend attempt. The kernel still verifies the complete register on resume
before reopening DMA admission.

USB-C charging supports usable direct fixed-PD offers through 11 V and retains
priority for compatible PPS. The Apple A2743 held its 9 V contract through
suspend, wake, and the earlier pack-voltage cutoff during bench testing.
The Lenovo 30 W and powered Cable Matters dock also passed the tested charging
and USB input checks. Available profiles vary with the charger, dock, and cable.

## Branch history

`purepixel17-tb132fu-r12` is the current source branch. R8 through R12 extend the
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

- [Native Arch Linux integration](https://github.com/error311/tb132fu-arch/tree/purepixel17-r12-k6)
- [Android device tree](https://github.com/error311/android_device_lenovo_tb132fu/tree/purepixel17-r12-k6)
- [Android platform integration](https://github.com/error311/purepixel17-tb132fu-platform/tree/purepixel17-r12-k6)
- [R6/K62 kernel branch](https://github.com/error311/tb132fu-kernel/tree/tb132fu-purepixel17-r6-k52)

See [CONTRIBUTING.md](CONTRIBUTING.md) for kernel changes.
