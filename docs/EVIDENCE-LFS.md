# 把 docs/evidence 里的二进制转到 Git LFS（默认 dry-run）

**这是破坏性操作**：会改写历史（所有含这些路径的提交都会变），
协作者必须重新 clone。默认只打印计划，不执行。

```sh
sh tools/evidence_lfs_migrate.sh            # 打印计划 + 检查前置条件
sh tools/evidence_lfs_migrate.sh --confirm  # 真正执行（改写本地历史）
```

前置条件（脚本会逐项检查）：

1. 安装了 `git-lfs`（`git lfs version` 成功）。
2. 工作树干净（`git status --porcelain` 为空），且当前分支已推到远端。
3. `.gitattributes` 里的 `# [lfs]` 段已取消注释（脚本会检查是否生效）。

执行内容（等价于手写命令）：

```sh
git lfs migrate import --everything \
  --include="*.elf,*.bin,*.core,*.png,*.jpg,*.HEIC,*.MOV,docs/evidence/**/*.csv"
git lfs push --all origin
git push --force-with-lease --all
git push --force-with-lease --tags
```

之后：

- 新 clone 会自动 smudge；没装 git-lfs 的 clone 会拿到指针文件而不是内容，
  所以必须在协作者说明里写明安装步骤（或改用发布附件）。
- `docs/evidence/SHA256SUMS` 校验的是**工作树内容**，LFS 拉取后仍可用
  `sh tools/evidence_checksums.sh --check` 验证。

## 不想改写历史时的做法（推荐给个人仓库）

把 `docs/evidence/` 里的二进制打包成 zip 挂到 GitHub Release 附件，仓库里只留
`README.md` + `SHA256SUMS` + 文本日志：

```sh
cd docs/evidence
tar --exclude='*/README.md' --exclude='SHA256SUMS' -czf /tmp/car_stm32-evidence.tgz .
# 上传到 Release 后在 docs/evidence/README.md 里记录附件名与 SHA256
shasum -a 256 /tmp/car_stm32-evidence.tgz
```

这样不需要任何人的本地环境装 LFS，代价是证据要通过附件下载。
