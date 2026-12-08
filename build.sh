#!/usr/bin/env bash
# 编译 libgyrolook.dylib（在任意装了 Xcode 命令行工具的 macOS 上运行，不需要证书）
#
#   ./build.sh probe   → 探针版：只记录调用频率和数值量级，不改变游戏行为（第一次装这个）
#   ./build.sh live    → 正式版：真正驱动视角
#
# 产物: ./libgyrolook.dylib  (arm64, min iOS 15.0, install_name @rpath/libgyrolook.dylib)
set -euo pipefail
cd "$(dirname "$0")"

MODE="${1:-probe}"
case "$MODE" in
  probe) DEF="-DGYRO_PROBE=1" ;;
  live)  DEF="-DGYRO_PROBE=0" ;;
  *) echo "用法: $0 [probe|live]"; exit 1 ;;
esac

command -v xcrun >/dev/null || { echo "没有 xcrun：需要 macOS + Xcode 命令行工具"; exit 1; }
SDK=$(xcrun --sdk iphoneos --show-sdk-path 2>/dev/null) || {
  echo "找不到 iPhoneOS SDK，先跑: xcode-select --install"; exit 1; }

echo "[*] mode=$MODE  SDK=$SDK"
xcrun -sdk iphoneos clang \
  -arch arm64 \
  -miphoneos-version-min=15.0 \
  -fobjc-arc -O2 -fno-exceptions \
  -dynamiclib \
  -framework Foundation -framework UIKit -framework CoreMotion \
  -install_name @rpath/libgyrolook.dylib \
  $DEF \
  -o libgyrolook.dylib gyrolook.m

echo
echo "[=] 产物自检"
lipo -info libgyrolook.dylib
otool -l libgyrolook.dylib | grep -A4 LC_ID_DYLIB | head -6
echo "--- 依赖 ---"
otool -L libgyrolook.dylib
echo "--- 未解析符号（应只有系统库）---"
nm -u libgyrolook.dylib | grep -v -E 'CoreMotion|Foundation|UIKit|libSystem|libobjc|libc\+\+|dyld' || echo "  (无异常)"
echo
echo "[+] 完成: $(pwd)/libgyrolook.dylib"
echo "    把这个文件发回去，我用 ipa_tool.py inject 打进包。"
