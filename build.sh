#!/bin/sh
# Builds ah_ffb.exe from the single source file. Needs mingw-w64 (Debian/Ubuntu: apt install gcc-mingw-w64-x86-64).
set -e
x86_64-w64-mingw32-gcc -O2 -s -mwindows -o ah_ffb.exe ah_ffb.c -static \
  -ldinput8 -ldxguid -lws2_32 -luser32 -lgdi32 -lcomctl32 -lshell32 -lole32 -ladvapi32
sha256sum ah_ffb.exe > SHA256SUMS.txt
cat SHA256SUMS.txt

# Developer build (not a release): same source plus -DAHFFB_DEV, which only adds logging.
#   sh build.sh dev "v1.66-dev2"
if [ "$1" = "dev" ]; then
  x86_64-w64-mingw32-gcc -O2 -s -mwindows -DAHFFB_DEV -DAHFFB_BUILD="\"${2:-dev}\"" -o ah_ffb_dev.exe ah_ffb.c -static \
    -ldinput8 -ldxguid -lws2_32 -luser32 -lgdi32 -lcomctl32 -lshell32 -lole32 -ladvapi32
  sha256sum ah_ffb_dev.exe
fi
