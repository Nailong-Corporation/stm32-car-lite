#!/bin/sh
# 把 docs/evidence 的二进制转到 Git LFS。默认 dry-run，只打印计划。
# 破坏性：会改写所有含这些路径的历史；执行前请先推送到远端备份。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd "$project_dir"

confirm=0
[ "${1:-}" = "--confirm" ] && confirm=1

include='*.elf,*.bin,*.core,*.png,*.jpg,*.HEIC,*.MOV,docs/evidence/**/*.csv'

echo "== evidence LFS migration plan =="
echo "include: $include"
echo

echo "-- 1. git-lfs 是否可用"
if ! git lfs version >/dev/null 2>&1; then
    echo "FAIL: 未安装 git-lfs。先执行 brew install git-lfs && git lfs install" >&2
    exit 2
fi
git lfs version

echo
echo "-- 2. .gitattributes 是否已启用 LFS 过滤器"
if ! grep -qE '^[^#]*\*.elf filter=lfs' .gitattributes 2>/dev/null; then
    echo "FAIL: .gitattributes 的 [lfs] 段仍是注释。先取消注释再重跑。" >&2
    exit 3
fi
echo "OK"

echo
echo "-- 3. 工作树是否干净"
if [ -n "$(git status --porcelain)" ]; then
    echo "FAIL: 有未提交改动；migrate 需要干净工作树。" >&2
    git --no-optional-locks status --short | head -10 >&2
    exit 4
fi
echo "OK"

echo
echo "-- 4. 会被转换的文件数（当前 tip）"
git --no-optional-locks ls-files | grep -Ei '\.(elf|bin|core|png|jpg|heic|mov)$|docs/evidence/.*\.csv$' | wc -l

if [ "$confirm" -ne 1 ]; then
    echo
    echo "dry-run：未执行任何 git 历史改写。确认后执行："
    echo "  sh tools/evidence_lfs_migrate.sh --confirm"
    exit 0
fi

echo
echo "-- 5. 执行 git lfs migrate import --everything（改写历史）"
git lfs migrate import --everything --include="$include"

echo
echo "本地历史已改写。下一步（需要远端写权限，且会 force-push）："
echo "  git lfs push --all origin"
echo "  git push --force-with-lease --all"
echo "  git push --force-with-lease --tags"
echo "并通知所有协作者重新 clone。"
