#!/bin/bash
set -e
SDK=/opt/android-sdk
BT=$SDK/build-tools/34.0.0
PLAT=$SDK/platforms/android-34/android.jar
cd "$(dirname "$0")"
rm -rf build && mkdir -p build/classes build/dex

aapt2 link -o build/app-unsigned.apk -I "$PLAT" -A assets --manifest AndroidManifest.xml

javac -source 1.8 -target 1.8 -bootclasspath "$PLAT" -encoding UTF-8 \
      -d build/classes $(find src -name "*.java")

"$BT/d8" --lib "$PLAT" --min-api 24 --output build/dex $(find build/classes -name "*.class")

cd build && cp app-unsigned.apk app-with-dex.apk && python3 - <<'PY'
import zipfile
with zipfile.ZipFile('app-with-dex.apk', 'a', zipfile.ZIP_DEFLATED) as z:
    z.write('dex/classes.dex', 'classes.dex')
PY
zipalign -f 4 app-with-dex.apk app-aligned.apk
"$BT/apksigner" sign --ks ../debug.keystore --ks-pass pass:android --key-pass pass:android \
    --out XYBot.apk app-aligned.apk
echo "OK -> $(pwd)/XYBot.apk"
