#!/usr/bin/env bash
# 由"仓库原文件 + 硬件块片段"生成可 git apply 的补丁，并做 dry-run 校验。
#
# 不修改仓库：全部在临时目录里拼装、diff。
#
# 用法：
#   ./make_patch.sh            # 重新生成 urdf_real_ros2_control.patch
#   ./make_patch.sh --check    # 只校验现有补丁能否应用到仓库 HEAD
#
# 产物：
#   urdf_real_ros2_control.patch   a/src/... -> b/src/... 形式的统一 diff
#   urdf_real_ros2_control.block.xml  被插入的硬件块（人读用）

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="${REPO:-/home/hhf/bishe/diff-robot-navigation}"
REL="src/diff_chassis/urdf/diff_chassis.urdf.xacro"
BLOCK="$HERE/patches/urdf_real_ros2_control.block.xml"
PATCH="$HERE/patches/urdf_real_ros2_control.patch"

if [ "${1:-}" = "--check" ]; then
  echo "[check] git apply --check $PATCH"
  git -C "$REPO" apply --check --verbose "$PATCH"
  echo "[check] OK：补丁可干净应用，仓库未被修改"
  exit 0
fi

if [ ! -f "$REPO/$REL" ]; then
  echo "[错误] 找不到 $REPO/$REL" >&2
  exit 2
fi
if [ ! -f "$BLOCK" ]; then
  echo "[错误] 找不到硬件块 $BLOCK" >&2
  exit 2
fi

TMP="$(mktemp -d /tmp/diffbot_patch.XXXXXX)"
trap 'rm -rf "$TMP"' EXIT

mkdir -p "$TMP/a/$(dirname "$REL")" "$TMP/b/$(dirname "$REL")"
cp "$REPO/$REL" "$TMP/a/$REL"
cp "$REPO/$REL" "$TMP/b/$REL"

# 在最后一个 </robot> 之前插入硬件块，缩进与文件其余部分一致
python3 - "$TMP/b/$REL" "$BLOCK" <<'PY'
import sys

target, block_path = sys.argv[1], sys.argv[2]
with open(target, encoding='utf-8') as f:
    text = f.read()
with open(block_path, encoding='utf-8') as f:
    block = f.read().rstrip('\n')

marker = '</robot>'
index = text.rfind(marker)
if index < 0:
    raise SystemExit('未找到 </robot>，无法插入')
if 'DiffBotSerialSystem' in text:
    raise SystemExit('目标文件已包含实车硬件块，拒绝重复插入')
text = text[:index] + block + '\n\n' + text[index:]
with open(target, 'w', encoding='utf-8') as f:
    f.write(text)
PY

# a/ b/ 前缀让 git apply -p1 直接可用
( cd "$TMP" && diff -ruN a b > "$PATCH" ) || true
if [ ! -s "$PATCH" ]; then
  echo "[错误] 生成的补丁为空" >&2
  exit 2
fi

echo "[1/3] 生成 $PATCH"
echo "[2/3] 统计"
grep -c '^+' "$PATCH" | sed 's/^/      + 行数: /'
grep -c '^-' "$PATCH" | sed 's/^/      - 行数: /'
echo "[3/3] dry-run"
git -C "$REPO" apply --check --verbose "$PATCH"
echo "完成：补丁可应用，仓库未被修改（git status 仍应为空）"
