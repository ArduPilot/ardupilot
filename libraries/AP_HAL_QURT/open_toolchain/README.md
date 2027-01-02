# Building for VOXL2 with public tools

Start with an ArduPilot checkout with submodules and the normal Python build
dependencies on x86-64 Ubuntu 26.04. Run these commands from the repository
root as your regular user.

```sh
Tools/environment_install/install-qurt-prereqs-ubuntu.sh
export QURT_TOOLCHAIN_ROOT="$HOME/.local/opt/qurt-llvm-23"
./waf configure --board ModalAI-VOXL2
./waf copter
libraries/AP_HAL_QURT/packaging/make_package.sh ArduCopter arducopter
```

The package appears in `libraries/AP_HAL_QURT/packaging/`. For the same
target you can also run `./waf plane` or `./waf rover`. The resulting
DSP binaries are in `build/ModalAI-VOXL2/bin/`. The Linux host executable
is `build/ModalAI-VOXL2/ardupilot`.

Keep `QURT_TOOLCHAIN_ROOT` exported to select the public tools even when the
Qualcomm SDK is present. Waf reads it again whenever it reconfigures.
If the SDK is absent, waf looks for the local installation first, then
defaults to `/usr`. If you previously exported `QURT_TOOLCHAIN_ROOT=/usr`,
update it as above and reconfigure.
Without the variable, a machine with the existing SDK under
`/opt/hexagon-sdk/4.1.0.4-lite` continues using it.

## Toolchain

Public QuRT builds require **Clang 23.1.8 or newer**. Older Hexagon
compilers can miscompile a bit clear across multiple words and stall
MAVLink streams. Waf checks both C and C++ compilers during configuration
and again at build time.

The installer downloads Clang, LLVM, LLD and libc++ from the signed
[LLVM 23 repository for Ubuntu 26.04](https://apt.llvm.org/) into
`~/.local/opt/qurt-llvm-23`. It uses a temporary APT index so the system
repositories and libc++ headers stay unchanged. Ubuntu packages supply
ccache and host dependencies. A custom toolchain root needs the same
`lib/llvm-23` layout.

The installer also places the checksum-pinned
[Bootlin AArch64 toolchain](https://toolchains.bootlin.com/downloads/releases/toolchains/aarch64/tarballs/)
under `~/.local/opt/qurt-aarch64`. Its glibc 2.27 sysroot matches VOXL2
SDK 1.8.1. The Ubuntu 26.04 AArch64 cross compiler can produce an executable
that needs glibc 2.34 and fails to start on this board.

To select another compatible host compiler, export `QURT_AARCH64_PREFIX`
before configuring and keep it exported for builds so that automatic
reconfiguration selects the same compiler. Use the absolute path prefix,
including the trailing dash.
The existing Linaro 7.5.0 installation under `/opt/aarch64-sdk` is also
supported. Reconfigure after changing compiler paths.

## Target runtime

This directory contains the target ABI declarations needed to build the
ArduPilot QuRT HAL without installing the Qualcomm Hexagon SDK. It does not
provide a QuRT implementation. The resulting shared object imports the C and
compiler runtime supplied by the target device.

The declarations are limited to interfaces used by ArduPilot. The QuRT type
layouts were cross-checked against the public, dual MIT/Apache-2.0 licensed
QuRT definitions in `rust-lang/libc`.

Waf builds a private Hexagon archive from the pinned `modules/picolibc`
submodule. It provides the C headers, numeric conversions, character and
string functions, and `asprintf` and `vasprintf`. These functions are local
to the DSP shared object. Their buffers use the same QuRT heap as the rest
of ArduPilot. Picolibc uses QuRT's per-thread `_Geterrno()`.

QuRT still supplies the memory primitives, math functions, file and thread
interfaces and clocks. The import libraries generated during the build
only add `DT_NEEDED` entries for the target's `libc.so` and `libgcc.so`.
Keep them on the build host. The device must already provide the ModalAI
runtime and SLPI link libraries.

Both toolchains use `PTHREAD_COND_INITIALIZER` for binary semaphores.
The old `pthread_cond_init` stub returned success without initializing
the condition variable. The SDK and public headers specify the same
nonzero initializer.

Install the Linux host and DSP binaries together. The DSP sends a link
heartbeat once a second even when MAVLink is quiet. After SLPI link
initialization succeeds, the host allows 60 seconds for the first DSP
message and 10 seconds between subsequent messages. On timeout the host
exits so systemd can open a new FastRPC session.

This is an experimental build path. A successful link does not guarantee
that the DSP can resolve every import. Check the two binaries with
`readelf -dW` and `readelf --version-info`, and verify MAVLink heartbeats
on a disarmed bench unit. The Linux service can stay active while DSP
initialization is retrying.
