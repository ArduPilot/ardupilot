#!/bin/bash
# Public QuRT toolchain for x86-64 Ubuntu 26.04.
set -euo pipefail

if [[ $(uname -m) != x86_64 ]]; then
    echo "The Bootlin cross compiler used here requires an x86-64 host." >&2
    exit 1
fi

packages=(ccache curl ca-certificates bzip2 patchelf binutils
          libedit2:amd64 libffi8:amd64 libstdc++6:amd64 libtinfo6:amd64
          libxml2-16:amd64 libz3-4:amd64 libzstd1:amd64 zlib1g:amd64)
missing=()
for pkg in "${packages[@]}"; do
    if [[ $(dpkg-query -W -f='${db:Status-Status}' "$pkg" 2>/dev/null) != installed ]]; then
        missing+=("$pkg")
    fi
done
if (( ${#missing[@]} )); then
    sudo apt-get update
    sudo apt-get install -y "${missing[@]}"
fi

mkdir -p "$HOME/.local/opt"
tmp=$(mktemp -d "$HOME/.local/opt/qurt.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT

# Ubuntu 26.04's default Clang miscompiles Hexagon bit clears. Use a private
# APT index and unpack LLVM locally to avoid replacing the system libc++ headers.
llvm="$HOME/.local/opt/qurt-llvm-23"
if [[ ! -d "$llvm" ]]; then
    (
        cd "$tmp"
        mkdir lists
        curl --fail --location --retry 3 https://apt.llvm.org/llvm-snapshot.gpg.key -o llvm.asc
        key=6084F3CF814B57C1CF12EFD515CF4D18AF4F7421
        echo "deb [arch=amd64 signed-by=$tmp/llvm.asc,$key] https://apt.llvm.org/resolute/ llvm-toolchain-resolute-23 main" > llvm.list
        opts=(-o "Dir::Etc::sourcelist=$tmp/llvm.list" -o Dir::Etc::sourceparts=-
              -o "Dir::State::lists=$tmp/lists" -o "Dir::Cache=$tmp" -o Acquire::Retries=3)
        apt-get "${opts[@]}" update
        apt-get "${opts[@]}" download clang-23 libclang-common-23-dev libclang-cpp23 libllvm23 \
            llvm-23 lld-23 libc++-23-dev libc++abi-23-dev
        for deb in *.deb; do
            dpkg-deb -x "$deb" stage
        done
        # Resolve the private libLLVM and libclang-cpp without LD_LIBRARY_PATH.
        for tool in clang ld.lld llvm-ar; do
            patchelf --set-rpath "\$ORIGIN/../../x86_64-linux-gnu" "stage/usr/lib/llvm-23/bin/$tool"
        done
        stage/usr/lib/llvm-23/bin/ld.lld --version
        stage/usr/lib/llvm-23/bin/llvm-ar --version
        stage/usr/lib/llvm-23/bin/clang++ --target=hexagon-unknown-elf -dumpversion
        mv -T stage/usr "$llvm"
    )
fi
"$llvm/lib/llvm-23/bin/clang++" --target=hexagon-unknown-elf --version

# The VOXL2 host runs glibc 2.27. Modern distro cross compilers can require
# newer glibc symbols even for a trivial program.
dest="$HOME/.local/opt/qurt-aarch64"
if [[ -x "$dest/bin/aarch64-linux-g++" ]]; then
    echo "Using $dest"
    exit 0
fi

url=https://toolchains.bootlin.com/downloads/releases/toolchains/aarch64/tarballs/aarch64--glibc--stable-2018.11-1.tar.bz2
sha256=abae0522480b9f37ff6cee4249e147e7cb78e1997cc6f76dba7e0fb8ec04221d
curl --fail --location --retry 3 "$url" -o "$tmp/toolchain.tar.bz2"
echo "$sha256  $tmp/toolchain.tar.bz2" | sha256sum --check
mkdir "$tmp/toolchain"
tar -xjf "$tmp/toolchain.tar.bz2" --strip-components=1 -C "$tmp/toolchain"
"$tmp/toolchain/bin/aarch64-linux-g++" --version
if [[ -e "$dest" ]]; then
    echo "$dest exists but has no aarch64-linux-g++; remove it and run again" >&2
    exit 1
fi
mv -T "$tmp/toolchain" "$dest"
echo "Installed $dest"
