#!/usr/bin/env bash
set -euo pipefail

# Direktori proyek
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_ROOT"

echo "=== Memeriksa Dependensi Build ==="
MISSING_DEPS=()
for cmd in git cmake gcc g++ make; do
    if ! command -v "$cmd" &> /dev/null; then
        MISSING_DEPS+=("$cmd")
    fi
done

if [ ${#MISSING_DEPS[@]} -ne 0 ]; then
    echo "Error: Kebutuhan berikut belum terpasang: ${MISSING_DEPS[*]}"
    echo "Silakan jalankan perintah ini di terminal Anda:"
    echo "  sudo apt update && sudo apt install -y build-essential cmake git"
    exit 1
fi

echo "=== Menyiapkan Direktori Dependensi (.deps) ==="
mkdir -p .deps

# Clone SOEM v2.0.0 jika belum ada
if [ ! -d ".deps/SOEM-source" ]; then
    echo "Cloning SOEM v2.0.0..."
    git clone --depth 1 --branch v2.0.0 https://github.com/OpenEtherCATsociety/SOEM.git .deps/SOEM-source
else
    echo "Folder .deps/SOEM-source sudah ada, melewati git clone."
fi

# Build dan install SOEM secara lokal
echo "=== Membangun Library SOEM v2.0.0 ==="
cmake -S .deps/SOEM-source -B .deps/SOEM-build \
  -DSOEM_BUILD_SAMPLES=OFF -DBUILD_SHARED_LIBS=OFF \
  -DCMAKE_INSTALL_PREFIX="$PROJECT_ROOT/.deps/soem"

cmake --build .deps/SOEM-build -j"$(nproc)"
cmake --install .deps/SOEM-build

echo "=== Membangun Proyek EtherCat Servo ==="
cmake -S . -B build
cmake --build build -j"$(nproc)"

echo "=== Menjalankan Verifikasi / Test Offline ==="
if [ -f "build/dual_rotate_test" ]; then
    ./build/dual_rotate_test
fi

echo "=========================================="
echo "Setup SOEM dan build project BERHASIL!"
echo "Binary tersedia di folder build/:"
echo " - build/ethercat_servo"
echo " - build/diagnostic"
echo " - build/dual_rotate_test"
echo "=========================================="
