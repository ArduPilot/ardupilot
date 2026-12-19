#!/usr/bin/env bash
# Install the ArduPilot development environment on Gentoo Linux.
#
# The STM32 toolchain is the official ArduPilot one, installed in /opt as
# on the other distributions. A crossdev arm-none-eabi toolchain can also
# build firmware, but it is not what ArduPilot releases are built with.
echo "---------- $0 start ----------"
set -e
set -x

if [ $EUID == 0 ]; then
    echo "Please do not run this script as root; don't sudo it!"
    exit 1
fi

OPT="/opt"
# Ardupilot Tools
ARDUPILOT_TOOLS="Tools/autotest"
# Gentoo's ccache keeps its compiler links here
CCACHE_DIR_LINKS="/usr/lib/ccache/bin"

ASSUME_YES=false
QUIET=false
sep="##############################################"

OPTIND=1  # Reset in case getopts has been used previously in the shell.
while getopts "yq" opt; do
    case "$opt" in
        \?)
            exit 1
            ;;
        y)  ASSUME_YES=true
            ;;
        q)  QUIET=true
            ;;
    esac
done

EMERGE="sudo emerge --noreplace"
if ! $ASSUME_YES; then
    EMERGE="$EMERGE --ask"
fi
if $QUIET; then
    EMERGE="$EMERGE --quiet --quiet-build"
else
    EMERGE="$EMERGE --verbose"
fi
PIP="python3 -m pip"
if $QUIET; then
    PIP="$PIP -q"
fi

function package_is_installed() {
    portageq has_version / "$1"
}

function heading() {
    echo "$sep"
    echo "$@"
    echo "$sep"
}

function maybe_prompt_user() {
    if $ASSUME_YES; then
        return 0
    else
        read -p "$1"
        if [[ $REPLY =~ ^[Yy]$ ]]; then
            return 0
        else
            return 1
        fi
    fi
}

# a fresh stage3 or container image has no ebuild repository yet
if [ ! -d "$(portageq get_repo_path / gentoo 2>/dev/null)/profiles" ]; then
    heading "No Gentoo ebuild repository found, fetching a snapshot"
    sudo emerge-webrsync
    echo "Done!"
fi

# Lists of packages to install
BASE_PKGS="dev-vcs/git dev-util/ccache net-misc/wget dev-debug/valgrind app-misc/screen dev-util/astyle app-arch/zip dev-lang/python net-dialup/ppp"
PYTHON_PKGS="lxml pymavlink pyserial MAVProxy geocoder empy==3.3.4 ptyprocess dronecan"
PYTHON_PKGS+=" flake8 junitparser wsproto tabulate pexpect numpy pyparsing psutil"

# add some Python packages required for commonly-used MAVProxy modules and hex file generation:
if [[ $SKIP_AP_EXT_ENV -ne 1 ]]; then
    if [[ $SKIP_AP_GRAPHIC_ENV -ne 1 ]]; then
        PYTHON_PKGS+=" pygame"
    fi
    PYTHON_PKGS+=" intelhex"
fi

# add some packages required for commonly-used MAVProxy modules:
if [[ $SKIP_AP_GRAPHIC_ENV -ne 1 ]]; then
    PYTHON_PKGS+=" matplotlib scipy opencv-python pyyaml"
    # wxPython comes from portage, the venv sees it through --system-site-packages
    SITL_PKGS="dev-python/wxpython x11-terms/xterm media-fonts/freefont media-libs/libsfml"
    # build wxPython against the local wxGTK: a binary package may need wxGTK
    # features (such as wayland) that the local wxGTK was built without
    EMERGE="$EMERGE --usepkg-exclude dev-python/wxpython"
fi
if [[ $SKIP_AP_COV_ENV -ne 1 ]]; then
    # Coverage utilities
    COVERAGE_PKGS="dev-util/lcov dev-util/gcovr"
fi

# ArduPilot official Toolchain for STM32 boards
function install_arm_none_eabi_toolchain() {
    # GNU Tools for ARM Embedded Processors
    # (see https://launchpad.net/gcc-arm-embedded/)
    ARM_ROOT="gcc-arm-none-eabi-10-2020-q4-major"
    ARM_ARCH=$(uname -m)
    case $ARM_ARCH in
        x86_64)
            ARM_SHA256="21134caa478bbf5352e239fbc6e2da3038f8d2207e089efc96c3b55f1edcd618"
            ;;
        aarch64)
            ARM_SHA256="343d8c812934fe5a904c73583a91edd812b1ac20636eb52de04135bb0f5cf36a"
            ;;
        *)
            echo "No STM32 toolchain available for $ARM_ARCH, skipping"
            DO_AP_STM_ENV=0
            return
            ;;
    esac
    if [ ! -x "$OPT/$ARM_ROOT/bin/arm-none-eabi-gcc" ]; then
        heading "Installing toolchain for STM32 Boards"
        # extract into a staging dir so an interrupted install is retried on the next run
        ARM_STAGING="$OPT/$ARM_ROOT.partial"
        ARM_TARBALL="$ARM_ROOT-$ARM_ARCH-linux.tar.bz2"
        sudo rm -rf "$ARM_STAGING"
        sudo mkdir "$ARM_STAGING"
        echo "Downloading from ArduPilot server"
        # wget retries network errors itself, retry here on checksum mismatch
        for ARM_ATTEMPT in 1 2 3; do
            sudo wget --progress=dot:giga -O "$ARM_STAGING/$ARM_TARBALL" "https://firmware.ardupilot.org/Tools/STM32-tools/$ARM_TARBALL" &&
                echo "$ARM_SHA256  $ARM_STAGING/$ARM_TARBALL" | sudo sha256sum -c - &&
                break
            if [ $ARM_ATTEMPT -eq 3 ]; then
                sudo rm -rf "$ARM_STAGING"
                heading "STM32 toolchain download failed or is corrupted (checksum mismatch). Please rerun this script."
                exit 1
            fi
            echo "STM32 toolchain download failed, retrying ($ARM_ATTEMPT/3)"
        done
        echo "Installing..."
        sudo tar xjf "$ARM_STAGING/$ARM_TARBALL" -C "$ARM_STAGING"
        sudo rm -rf "$OPT/$ARM_ROOT"
        sudo mv "$ARM_STAGING/$ARM_ROOT" "$OPT/$ARM_ROOT"
        sudo rm -rf "$ARM_STAGING"
    fi
    echo "Registering STM32 Toolchain for ccache"
    sudo mkdir -p $CCACHE_DIR_LINKS
    sudo ln -s -f $CCACHE_PATH $CCACHE_DIR_LINKS/arm-none-eabi-g++
    sudo ln -s -f $CCACHE_PATH $CCACHE_DIR_LINKS/arm-none-eabi-gcc
    echo "Done!"
}

heading "Add user to dialout group to allow managing serial ports"
if getent group dialout >/dev/null; then
    sudo usermod -a -G dialout $USER
    echo "Done!"
else
    echo "No dialout group found, skipping."
fi

# dev-python/wxpython requires these USE flags on x11-libs/wxGTK
if [[ $SKIP_AP_GRAPHIC_ENV -ne 1 ]] && ! package_is_installed dev-python/wxpython; then
    WX_USE_LINE="x11-libs/wxGTK X gstreamer libnotify opengl sdl tiff"
    WX_USE_FILE="/etc/portage/package.use/ardupilot-wxpython"
    if [ -f /etc/portage/package.use ]; then
        WX_USE_FILE="/etc/portage/package.use"
    fi
    if ! grep -Fxqs "$WX_USE_LINE" "$WX_USE_FILE"; then
        if maybe_prompt_user "Add '$WX_USE_LINE' to $WX_USE_FILE for dev-python/wxpython [N/y]?" ; then
            sudo mkdir -p "$(dirname "$WX_USE_FILE")"
            echo "$WX_USE_LINE" | sudo tee -a "$WX_USE_FILE" >/dev/null
        else
            echo "Skipping wxGTK USE flags, emerge will report the USE changes dev-python/wxpython needs."
        fi
    fi
fi

# Install all packages
heading "Installing packages with emerge"
$EMERGE $BASE_PKGS $SITL_PKGS $COVERAGE_PKGS || {
    heading "emerge failed. If packages could not be found or have dependency conflicts, update your system with 'sudo emerge --sync && sudo emerge -uDN @world' and rerun this script."
    exit 1
}
echo "Done!"

# ~/.profile is not read by bash on Gentoo (the default ~/.bash_profile
# sources ~/.bashrc), keep the environment in its own file sourced from ~/.bashrc
SHELL_LOGIN=".ardupilot_env"
if [ ! -f ~/$SHELL_LOGIN ]; then
    echo "# ArduPilot env file. Need to be loaded by your Shell." > ~/$SHELL_LOGIN
fi

SCRIPT_DIR="$(dirname "$(realpath "${BASH_SOURCE[0]}")")"
ARDUPILOT_ROOT=$(realpath "$SCRIPT_DIR/../../")

# Gentoo's Python is externally managed (PEP 668), use a venv
# Check if venv already exists in ARDUPILOT_ROOT (check both venv-ardupilot and venv)
VENV_PATH=""
if [ -d "$ARDUPILOT_ROOT/venv-ardupilot" ]; then
    VENV_PATH="$ARDUPILOT_ROOT/venv-ardupilot"
    echo "Found existing venv at $VENV_PATH"
elif [ -d "$ARDUPILOT_ROOT/venv" ]; then
    VENV_PATH="$ARDUPILOT_ROOT/venv"
    echo "Found existing venv at $VENV_PATH"
elif [ -d "$ARDUPILOT_ROOT/.venv" ]; then
    VENV_PATH="$ARDUPILOT_ROOT/.venv"
    echo "Found existing venv at $VENV_PATH"
else
    VENV_PATH="$HOME/venv-ardupilot"
    echo "Creating new venv at $VENV_PATH"
    python3 -m venv --system-site-packages "$VENV_PATH"
fi

SOURCE_LINE="source $VENV_PATH/bin/activate"

# activate it:
$SOURCE_LINE

grep -Fxq "$SOURCE_LINE" ~/$SHELL_LOGIN 2>/dev/null || {
    if [[ -z "${DO_PYTHON_VENV_ENV}" ]] && maybe_prompt_user "Make ArduPilot venv default for python [N/y]?" ; then
        DO_PYTHON_VENV_ENV=1
    fi

    if [[ $DO_PYTHON_VENV_ENV -eq 1 ]]; then
        echo "$SOURCE_LINE" >> ~/$SHELL_LOGIN
    else
        echo "Please use \`$SOURCE_LINE\` to activate the ArduPilot venv"
    fi
}

# try update packaging, setuptools and wheel before installing pip package that may need compilation
$PIP install --upgrade pip packaging setuptools wheel

# install Python packages one-at-a-time so it is clear which package
# is causing problems:
for PACKAGE in $PYTHON_PKGS; do
    time $PIP install --upgrade $PACKAGE
done

if [[ $SKIP_AP_GRAPHIC_ENV -ne 1 ]]; then
    if python3 -c 'import wx' 2>/dev/null; then
        echo "wxPython $(python3 -c 'import wx; print(wx.version())') is available"
    else
        echo "WARNING: wxPython cannot be imported from $VENV_PATH, MAVProxy graphical modules will not work."
        echo "The venv must be created with --system-site-packages to use dev-python/wxpython."
    fi
fi

if [[ -z "${DO_AP_STM_ENV}" ]] && maybe_prompt_user "Install ArduPilot STM32 toolchain [N/y]?" ; then
    DO_AP_STM_ENV=1
fi

heading "Checking for modemmanager and brltty packages that could conflict with firmware uploading"
for PACKAGE in net-misc/modemmanager app-accessibility/brltty; do
    if package_is_installed "$PACKAGE"; then
        echo "WARNING: $PACKAGE is installed and may interfere with firmware uploading."
        echo "Consider removing it with 'sudo emerge --ask --depclean $PACKAGE'"
    fi
done
echo "Done!"

CCACHE_PATH=$(command -v ccache)
if [[ $DO_AP_STM_ENV -eq 1 ]]; then
  install_arm_none_eabi_toolchain
fi

heading "Adding ArduPilot Tools to environment"

if [[ $DO_AP_STM_ENV -eq 1 ]]; then
exportline="export PATH=$OPT/$ARM_ROOT/bin:\$PATH";
grep -Fxq "$exportline" ~/$SHELL_LOGIN 2>/dev/null || {
    if maybe_prompt_user "Add $OPT/$ARM_ROOT/bin to your PATH [N/y]?" ; then
        echo "$exportline" >> ~/$SHELL_LOGIN
        eval "$exportline"
    else
        echo "Skipping adding $OPT/$ARM_ROOT/bin to PATH."
    fi
}
fi

exportline2="export PATH=\"$ARDUPILOT_ROOT/$ARDUPILOT_TOOLS:\"\$PATH";
grep -Fxq "$exportline2" ~/$SHELL_LOGIN 2>/dev/null || {
    if maybe_prompt_user "Add $ARDUPILOT_ROOT/$ARDUPILOT_TOOLS to your PATH [N/y]?" ; then
        echo "$exportline2" >> ~/$SHELL_LOGIN
        eval "$exportline2"
    else
        echo "Skipping adding $ARDUPILOT_ROOT/$ARDUPILOT_TOOLS to PATH."
    fi
}

if [[ $SKIP_AP_COMPLETION_ENV -ne 1 ]]; then
exportline3="source \"$ARDUPILOT_ROOT/Tools/completion/completion.bash\"";
grep -Fxq "$exportline3" ~/.bashrc 2>/dev/null || {
    if maybe_prompt_user "Add ArduPilot Bash Completion to your bash shell [N/y]?" ; then
        echo "$exportline3" >> ~/.bashrc
        eval "$exportline3"
    else
        echo "Skipping adding ArduPilot Bash Completion."
    fi
}
fi

exportline4="export PATH=$CCACHE_DIR_LINKS:\$PATH";
grep -Fxq "$exportline4" ~/$SHELL_LOGIN 2>/dev/null || {
    if maybe_prompt_user "Append CCache to your PATH [N/y]?" ; then
        echo "$exportline4" >> ~/$SHELL_LOGIN
        eval "$exportline4"
    else
        echo "Skipping appending CCache to PATH."
    fi
}

grep -Fxq "source ~/$SHELL_LOGIN" ~/.bashrc 2>/dev/null || {
    if maybe_prompt_user "Load ~/$SHELL_LOGIN from your ~/.bashrc [N/y]?" ; then
        echo "source ~/$SHELL_LOGIN" >> ~/.bashrc
    else
        echo "Please use \`source ~/$SHELL_LOGIN\` to load the ArduPilot environment"
    fi
}
echo "Done!"

if [[ $SKIP_AP_GIT_CHECK -ne 1 ]]; then
  if [ -e "$ARDUPILOT_ROOT/.git" ] && git -C "$ARDUPILOT_ROOT" rev-parse --git-dir >/dev/null 2>&1; then
    heading "Update git submodules"
    cd "$ARDUPILOT_ROOT"
    git submodule update --init --recursive
    echo "Done!"
  fi
fi

echo "---------- $0 end ----------"
echo "Done. Please log out and log in again."
