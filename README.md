# Pure Pixel 17 R7 (K1) for Lenovo TB132FU

This branch contains the Linux 6.12 kernel shared by Android and the Arch
Linux preview on the Lenovo Tab P11 Pro Gen 2. The R7 kernel is based on
[Linux 6.12.119](https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/tag/?h=v6.12.119)
at `e2e4b92c2b2a3ae78423cb343951cb5d2241b405`.

The device drivers and GPU sources retain their original copyright and license
notices. See [COPYING](COPYING) and the individual source files.

## Branch history

`tb132fu-6.12.y` is the maintained kernel source and the base for new pull
requests.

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

- [Android device tree](https://github.com/error311/android_device_lenovo_tb132fu)
- [Android platform integration](https://github.com/error311/purepixel17-tb132fu-platform)
- [R6/K52 kernel branch](https://github.com/error311/tb132fu-kernel/tree/tb132fu-purepixel17-r6-k52)

See [CONTRIBUTING.md](CONTRIBUTING.md) for kernel changes.
