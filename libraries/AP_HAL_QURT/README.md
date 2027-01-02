# Building ArduPilot for QuRT

The DSP build uses Clang and LLD for Hexagon v66. The Linux host program
uses Bootlin's AArch64 compiler and glibc 2.27 sysroot. Both come from
[voxl-docker-dsp-build](https://gitlab.com/voxl-public/voxl-docker-images/voxl-docker-dsp-build).
The [setup script](../../Tools/environment_install/install-qurt-prereqs-ubuntu.sh)
pins the same project revision for Docker, native builds and CI.

Start in the root of an ArduPilot checkout with submodules initialized.
Use a fresh build directory when switching toolchains.

## Docker

On an x86-64 Linux host with Docker, build the image once and open a shell
with the checkout mounted as the working directory.

```sh
Tools/environment_install/install-qurt-prereqs-ubuntu.sh --docker
docker run --rm -it -v "$PWD:/usr/local/workspace" voxl-docker-dsp-build:v0.2
```

If you already have the v0.2 image for PX4, use it directly.

## Native Ubuntu 26.04

On x86-64 Ubuntu 26.04, install the usual ArduPilot Python dependencies,
then run the following as your regular user.

```sh
Tools/environment_install/install-qurt-prereqs-ubuntu.sh
```

The native installer uses sudo for missing host packages. Waf looks in
`~/.local/opt` by default. Docker sets the following variables in the image.
For custom installations, keep any overrides exported and reconfigure
after changing paths.

| Variable | Native default |
| --- | --- |
| `LLVM_ROOT` | `~/.local/opt/qurt-llvm-23/lib/llvm-23` |
| `QURT_ROOT` | `~/.local/opt/qurt` |
| `QURT_AARCH64_PREFIX` | `~/.local/opt/qurt-aarch64/bin/aarch64-linux-` |

## Build and package

Run these commands inside the Docker shell or on the configured native host.

```sh
./waf configure --board ModalAI-VOXL2
./waf copter
libraries/AP_HAL_QURT/packaging/make_package.sh ArduCopter arducopter
```

Use `./waf plane` or `./waf rover` to build other vehicles. The Copter DSP
library is `build/ModalAI-VOXL2/bin/arducopter` and the Linux executable is
`build/ModalAI-VOXL2/ardupilot`. The package script installs the DSP library
as `ArduPilot.so` and writes the Debian package under
`libraries/AP_HAL_QURT/packaging/`.

## Compatibility checks

Waf requires Clang 23.1.8 or newer. Older Hexagon compilers can miscompile
a bit clear across word boundaries and stall MAVLink streams. Waf checks
both compilers and the QuRT ABI marker `voxl-qurt-v66-1` at configure and
build time.

The shared installation supplies the QuRT headers, libc++ configuration,
private Picolibc archive and link-only imports. ArduPilot supplies the
startup code and allocator wrappers. Keep the import libraries on the
build host. The board must supply the DSP runtime and SLPI link libraries.

On a disarmed bench unit, check the DSP loader output, the ArduPilot
version banner, MAVLink heartbeats and telemetry. The Linux process can
remain active while it retries DSP initialization.
