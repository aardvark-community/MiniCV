#!/bin/bash

OS=`uname -s | tail -1`

VCPKG_TRIPLET=""
OPENCV="opencv"
ARCH=""
ARCH_FLAGS=""

a="/$0"; a=${a%/*}; a=${a#/}; a=${a:-.}; BASEDIR=$(cd "$a"; pwd)

dotnet nuget update source "GitHub" --username "aardvark-community" --password "$GITHUB_TOKEN" --store-password-in-clear-text

rm -dfr .vcpkg
mkdir .vcpkg
git clone https://github.com/Microsoft/vcpkg.git ./.vcpkg/vcpkg --depth 1

if [ "$OS" = "Darwin" ];
then
    echo "MacOS"
    if [ "$1" = "x86_64" ]; then
        VCPKG_TRIPLET="x64-osx-release"
        ARCH="x86_64"
    elif [ "$1" = "arm64" ]; then
        VCPKG_TRIPLET="arm64-osx"
        ARCH="arm64"
    else
        ARCH=`uname -m | tail -1`
        if [ "$ARCH" = "x86_64" ]; then
            VCPKG_TRIPLET="x64-osx-release"
        elif [ "$ARCH" = "arm64" ]; then
            VCPKG_TRIPLET="arm64-osx"
        else
            echo "bad arch $ARCH a"
        fi
    fi

    ARCH_FLAGS="-DCMAKE_OSX_ARCHITECTURES=$ARCH"

else
    echo "Linux"
    sudo apt-get update
    sudo apt-get install -y gperf nasm autoconf autoconf-archive automake libtool pkg-config
    # no GTK window backend and no V4L on Linux: vcpkg would build GTK 3 from source for it, and nothing here opens a window
    OPENCV="opencv4[core,calib3d,dnn,fs,highgui,intrinsics,jpeg,png,quirc,thread,tiff,webp]"
    VCPKG_TRIPLET="x64-linux-release"
fi

./.vcpkg/vcpkg/bootstrap-vcpkg.sh

export VCPKG_NUGET_REPOSITORY="https://github.com/aardvark-community/MiniCV"
./.vcpkg/vcpkg/vcpkg install "$OPENCV" --triplet $VCPKG_TRIPLET --binarysource='clear;nuget,GitHub,readwrite;nugettimeout,1000'

rm -dfr src/MiniCVNative/build
cmake -S src/MiniCVNative/ -B src/MiniCVNative/build $ARCH_FLAGS \
    -DCMAKE_TOOLCHAIN_FILE="$BASEDIR/.vcpkg/vcpkg/scripts/buildsystems/vcpkg.cmake" \
    -DVCPKG_TARGET_TRIPLET=$VCPKG_TRIPLET \
    -DCMAKE_BUILD_TYPE=Release

cmake --build src/MiniCVNative/build --config Release --target install