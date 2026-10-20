# 分支与提交约定

使用 `master` 作为集成主分支。每项功能从最新 master 创建分支，完成后合并并删除功能分支。
不要从上一项功能分支继续创建下一项功能分支，否则提交图容易出现跨越多次合并的长连线。

## 开始功能

确认 `git status` 干净，再执行：

```sh
git switch master
git switch -c feat/功能名称
```

修改后按功能暂存具体文件并提交，提交前核对 `git diff --cached`。
编译由开发者自行执行，Git 提交不代表已通过编译或上板验证。

## 完成并合并

确认工作区已提交、检查已完成，再执行：

```sh
git switch master
git merge --no-ff feat/功能名称 -m "merge: 功能说明"
git branch -d feat/功能名称
```

`--no-ff` 保留明确的功能合并节点。删除已合并分支仅移除分支标签，提交及合并记录仍在 master 历史中。
旧历史不重排、不强制覆盖。查看主线可使用 `git log --first-parent --oneline master`；
在 Git Graph 中仅显示 master 可减少分支标签，历史合并连线仍会保留。

## Windows 换行

本仓库本地已设置 `core.autocrlf=true`，避免 CubeMX 输出 CRLF 被识别为大量纯换行改动。
新克隆到 Windows 时可执行 `git config --local core.autocrlf true`。
遇到大量生成文件变化，先检查实际内容差异，避免将纯换行变化作为功能修改提交。
