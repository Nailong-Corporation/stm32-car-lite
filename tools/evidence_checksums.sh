#!/bin/sh
# 生成 docs/evidence/SHA256SUMS：对保留的现场证据做内容校验。
# 用法：sh tools/evidence_checksums.sh [--check]
#   默认：重写 docs/evidence/SHA256SUMS
#   --check：只比对，不写文件；有差异时退出码 1
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
evidence="$project_dir/docs/evidence"
sums="$evidence/SHA256SUMS"
mode=${1:-write}

cd "$evidence"
# 排除校验和自身，以及 LFS 指针文件（<200 B 且首行声明 git-lfs）。
find . -type f \
    ! -name 'SHA256SUMS' \
    -exec sh -c '
        for f do
            # LFS 指针文件没有真实内容，不该纳入校验和。
            if [ "$(wc -c < "$f")" -lt 200 ] && head -n 1 "$f" | grep -q "git-lfs"; then
                continue
            fi
            printf "%s\n" "$f"
        done
    ' sh {} + \
    | sort | while IFS= read -r file; do
        if command -v shasum >/dev/null 2>&1; then
            shasum -a 256 "$file"
        else
            sha256sum "$file"
        fi
    done > "$sums.tmp"

if [ "$mode" = "--check" ]; then
    if diff -u "$sums" "$sums.tmp" >/dev/null 2>&1; then
        rm -f "$sums.tmp"
        echo "evidence checksums: OK ($(wc -l < "$sums" | tr -d ' ') files)"
    else
        echo "evidence checksums: DRIFT" >&2
        diff -u "$sums" "$sums.tmp" | head -20 >&2 || true
        rm -f "$sums.tmp"
        exit 1
    fi
else
    mv "$sums.tmp" "$sums"
    echo "evidence checksums: wrote $(wc -l < "$sums" | tr -d ' ') entries to docs/evidence/SHA256SUMS"
fi
