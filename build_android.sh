#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
SDK="${ANDROID_HOME:-/opt/android-sdk}"
NDK="$SDK/ndk/28.2.13676358"
BT="$SDK/build-tools/35.0.0"
PLATFORM="$SDK/platforms/android-35/android.jar"
TOOLCHAIN="$NDK/toolchains/llvm/prebuilt/linux-x86_64/bin"
GLUE_DIR="$NDK/sources/android/native_app_glue"

OUT="$ROOT/build_android"
rm -rf "$OUT"
mkdir -p "$OUT/obj" "$OUT/apk/lib/arm64-v8a" "$OUT/res_compiled"

CC="$TOOLCHAIN/aarch64-linux-android24-clang"
CXX="$TOOLCHAIN/aarch64-linux-android24-clang++"

SIZE_CFLAGS=(
    -Oz -flto
    -ffunction-sections -fdata-sections
    -fno-unwind-tables -fno-asynchronous-unwind-tables
    -fvisibility=hidden -fomit-frame-pointer
)
SIZE_CXXFLAGS=(
    "${SIZE_CFLAGS[@]}"
    -fno-exceptions -fno-rtti
    -fvisibility-inlines-hidden
    -fno-threadsafe-statics
)

# Export ONLY the Android NativeActivity entry point (slashes .dynsym/.dynstr/.gnu.hash!)
cat > "$OUT/exports.map" <<'EOF'
{
    global:
        ANativeActivity_onCreate;
    local:
        *;
};
EOF

echo "[1/5] Compiling android_native_app_glue.c (arm64-v8a, -Oz -flto)..."
"$CC" -c "${SIZE_CFLAGS[@]}" -fPIC -Wall -I"$GLUE_DIR" \
    "$GLUE_DIR/android_native_app_glue.c" \
    -o "$OUT/obj/native_app_glue.o"

echo "[2/5] Compiling & linking libopenroad.so (arm64-v8a, -Oz -flto, zero-asset, 16KB page-aligned)..."
"$CXX" -std=c++20 "${SIZE_CXXFLAGS[@]}" -fPIC -shared \
    -Wall -Wextra \
    -I"$ROOT" -I"$GLUE_DIR" \
    -D__ANDROID__ \
    "$ROOT/engine/core/binary_pack.cpp" \
    "$ROOT/engine/audio/audio_synth.cpp" \
    "$ROOT/engine/gfx/gl_loader.cpp" \
    "$ROOT/engine/gfx/renderer.cpp" \
    "$ROOT/game/openroad/world.cpp" \
    "$ROOT/game/openroad/physics.cpp" \
    "$ROOT/game/openroad/traffic.cpp" \
    "$ROOT/game/openroad/android_main.cpp" \
    "$OUT/obj/native_app_glue.o" \
    -flto -Oz \
    -static-libstdc++ \
    -Wl,--gc-sections \
    -Wl,--strip-all \
    -Wl,--icf=all \
    -Wl,--exclude-libs,ALL \
    -Wl,--version-script,"$OUT/exports.map" \
    -Wl,--pack-dyn-relocs=relr \
    -Wl,-z,max-page-size=16384 \
    -Wl,-u,ANativeActivity_onCreate \
    -Wl,--build-id=none \
    -landroid -lEGL -lGLESv3 -lOpenSLES -llog -lm \
    -o "$OUT/apk/lib/arm64-v8a/libopenroad.so"

echo "[3/5] Compiling resources & linking base APK with aapt2..."
"$BT/aapt2" compile --dir "$ROOT/android/res" -o "$OUT/res_compiled.zip"
"$BT/aapt2" link \
    -I "$PLATFORM" \
    --manifest "$ROOT/android/AndroidManifest.xml" \
    -o "$OUT/base.apk" \
    "$OUT/res_compiled.zip" \
    --auto-add-overlay

echo "[4/5] Packaging native library & zipaligning (page-aligned for Android 15/16)..."
cp "$OUT/base.apk" "$OUT/unsigned.apk"
(cd "$OUT/apk" && zip -r -0 "$OUT/unsigned.apk" lib/)
"$BT/zipalign" -f -P 16 -v 4 "$OUT/unsigned.apk" "$OUT/aligned.apk" >/dev/null

echo "[5/5] Signing APK with debug keystore..."
KS="$OUT/debug.keystore"
keytool -genkeypair -v \
    -keystore "$KS" \
    -storepass android -keypass android \
    -alias androiddebugkey \
    -dname "CN=OpenRoad3D,O=Dev,C=IN" \
    -keyalg RSA -keysize 2048 -validity 10000 \
    >/dev/null 2>&1

"$BT/apksigner" sign \
    --ks "$KS" \
    --ks-pass pass:android \
    --key-pass pass:android \
    --ks-key-alias androiddebugkey \
    --out "$OUT/OpenRoad3D.apk" \
    "$OUT/aligned.apk"

"$BT/apksigner" verify --verbose "$OUT/OpenRoad3D.apk" | head -n 10
echo ""
echo "=== DONE ==="
ls -lh "$OUT/apk/lib/arm64-v8a/libopenroad.so" "$OUT/OpenRoad3D.apk"
