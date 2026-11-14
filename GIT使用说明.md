# Git 协作使用说明

> 适用仓库：<https://github.com/eager6630/steer-omni-ff>（**私有库**）
> 默认分支：`main`　｜　本地路径示例：`C:\Users\lenovo\Documents\steer-omni-ff`
> 本文写给队内协作者，照着抄命令即可。

---

## 目录

1. [仓库与本机环境](#1-仓库与本机环境)
2. [每天的标准流程（4 步）](#2-每天的标准流程4-步)
3. [推荐做法：开分支 + Pull Request](#3-推荐做法开分支--pull-request)
4. [提交信息怎么写](#4-提交信息怎么写)
5. [冲突怎么解决](#5-冲突怎么解决)
6. [改错了怎么撤销](#6-改错了怎么撤销)
7. [常见报错](#7-常见报错)
8. [本仓库特有注意事项](#8-本仓库特有注意事项)
9. [命令速查表](#9-命令速查表)

---

## 1. 仓库与本机环境

### 1.1 克隆仓库

```powershell
git clone https://github.com/eager6630/steer-omni-ff.git
cd steer-omni-ff
```

仓库是私有的，**必须先被 owner（eager6630）加进 Collaborators**，否则 404。

### 1.2 一次性配置（新电脑才需要）

```powershell
# 身份：提交记录里会显示这个名字和邮箱
git config --global user.name  "你的名字"
git config --global user.email "你的GitHub邮箱"

# 网络：本机 GitHub 直连不通，必须走 Clash 代理（端口按自己的改）
git config --global http.proxy  http://127.0.0.1:7890
git config --global https.proxy http://127.0.0.1:7890

# 避免 pull 时弹 "divergent branches" 提示
git config --global pull.rebase false
```

确认配置：

```powershell
git config --global --list
```

### 1.3 认证

第一次 `push` 会弹窗要求登录。**密码那里填 Personal Access Token（PAT），不是 GitHub 登录密码**。

生成方式：GitHub → Settings → Developer settings → Personal access tokens → 勾选 `repo` → 生成后复制。
Windows 的 Git Credential Manager 会自动记住，之后不用再输。

> 想用手机上的 GitHub App 扫码也行，弹窗里选 "Sign in with your browser"。

---

## 2. 每天的标准流程（4 步）

```powershell
# ① 开工前先同步，避免基于旧代码改
git pull

# ② 改代码……

# ③ 看看自己改了什么
git status
git diff

# ④ 提交并上传
git add -A
git commit -m "底盘: 修复舵向零点偏移"
git push
```

就这四步。`git pull` 千万不能省，否则 push 会被拒绝。

---

## 3. 推荐做法：开分支 + Pull Request

两个人以上同时改 `main`，很容易互相覆盖。规范做法是每人一个分支：

```powershell
# 1. 从最新的 main 开分支
git switch main
git pull
git switch -c feat/拨盘电机

# 2. 改代码，多次提交都可以
git add -A
git commit -m "底盘: 拨盘电机移植到 C 板"
git commit -m "底盘: 补充拨盘电机 CAN 收发"

# 3. 推送到远端
git push -u origin feat/拨盘电机

# 4. 打开 GitHub 仓库页面，点绿色的 "Compare & pull request"
#    写清楚改了什么、怎么测的，然后 Create pull request
#    等队友 review 后点 Merge
```

合并完成后，回到本地同步：

```powershell
git switch main
git pull
git branch -d feat/拨盘电机        # 删掉本地已合并的分支
```

### 分支命名建议

| 前缀 | 用途 | 例子 |
|---|---|---|
| `feat/` | 新功能 | `feat/swerve-odom` |
| `fix/` | 修 bug | `fix/can-timeout` |
| `test/` | 试验性代码 | `test/new-pid` |
| `docs/` | 只改文档 | `docs/git-guide` |

### 什么时候可以直接推 main

- 只改文档、改注释
- 紧急修一行且队友知情
- 只有你一个人在开发

其他情况一律走分支 + PR。

---

## 4. 提交信息怎么写

格式：`模块: 做了什么`

```text
底盘: 修复舵向零点偏移
云台: 增加自瞄串口协议
文档: 补充接线说明
构建: 修复 CMake 找不到 arm-gcc 的问题
```

要求：

- 一次提交只做一件事，别把"修 bug + 加功能 + 格式化"混在一起
- 不要写 `update`、`修改`、`123`、`.` 这种没信息量的
- 大改动建议写正文：

```powershell
git commit -m "底盘: 重写舵向解算" -m "原来按 8 轮全向算，改为半舵模型；
实车验证 3 m/s 直线无偏航。
影响文件：chassis/application/chassis/steering.c"
```

---

## 5. 冲突怎么解决

冲突发生在：**你改了某处，队友也改了同一处**。

`git pull` 或 `git merge` 后提示：

```text
CONFLICT (content): Merge conflict in chassis/application/chassis/steering.c
Automatic merge failed; fix conflicts and then commit the result.
```

打开那个文件，会看到：

```c
<<<<<<< HEAD
float speed = 3.0f;        // 你的版本
=======
float speed = 4.0f;        // 队友的版本
>>>>>>> origin/main
```

处理步骤：

1. 和队友商量保留哪份（或者两者融合）
2. 删掉 `<<<<<<<`、`=======`、`>>>>>>>` 这三行标记
3. 保存，然后：

```powershell
git add chassis/application/chassis/steering.c
git commit            # 不用 -m，直接保存默认的合并信息
git push
```

**不想解冲突？** 直接放弃本次合并，回到 pull 之前：

```powershell
git merge --abort
```

### 减少冲突的习惯

- 每天开工先 `git pull`
- 一个分支别活太久，做完就合
- 别大规模重排格式（改缩进/换行会让整篇都变成冲突）

---

## 6. 改错了怎么撤销

### 还没 commit，想丢弃修改

```powershell
git restore 文件名        # 丢弃单个文件
git restore .             # 丢弃全部（不可恢复！）
```

### commit 了但还没 push

```powershell
git reset --soft HEAD~1   # 撤销提交，改动保留在暂存区
git reset HEAD~1          # 撤销提交，改动保留在工作区
```

### 已经 push 了

**不要用 `git reset` + `git push -f`**，会把队友的提交一起冲掉。用 `revert`：

```powershell
git log --oneline         # 找到要撤销的 commit id
git revert <commit-id>    # 生成一个"反向提交"，安全
git push
```

### 提交时漏了文件

```powershell
git add 漏掉的文件
git commit --amend        # 合并进上一次提交（仅限还没 push）
```

---

## 7. 常见报错

### `Failed to connect to github.com port 443`

Clash 没开，或者代理端口不对。

```powershell
# 确认端口（Clash 默认 7890，也可能是 7897）
git config --global --get http.proxy

# 不想用代理了
git config --global --unset http.proxy
git config --global --unset https.proxy
```

### `remote: Support for password authentication was removed`

密码栏填的是账号密码，要填 **PAT**。清理旧凭据后重试：

```powershell
# Windows 凭据管理器 → 删除 git:https://github.com
cmdkey /delete:LegacyGeneric:target=git:https://github.com
```

### `push rejected (fetch first)` / `non-fast-forward`

远端有你没有的提交：

```powershell
git pull
git push
```

### `Your branch is behind 'origin/main' by N commits`

```powershell
git pull
```

### `detached HEAD`

不小心 checkout 到了某个 commit：

```powershell
git switch main
```

### 提交作者显示成别人 / 显示 unknown

```powershell
git config --global user.name  "你的名字"
git config --global user.email "你的GitHub邮箱"
# 只改最后一次提交的作者
git commit --amend --reset-author
```

### 中文文件名显示成乱码

```powershell
git config --global core.quotepath false
```

---

## 8. 本仓库特有注意事项

### 8.1 目录结构

```text
steer-omni-ff/
├── chassis/     # 底盘板工程（STM32F407IGH6）
├── gimbal/      # 云台板工程（STM32F407IGH6）
├── .gitignore
├── README.md
└── todolist.md
```

`chassis` 和 `gimbal` 是**两个独立工程**，各有自己的 `Makefile`、`CMakeLists.txt`、`.vscode`、`scripts/`。改哪块进哪个目录。

### 8.2 不要提交的东西

`.gitignore` 已经排除，但提交前请扫一眼 `git status`：

| 路径 | 原因 |
|---|---|
| `chassis/build/`、`gimbal/build/` | 编译产物，几十 MB |
| `*.o *.d *.elf *.hex *.bin *.map` | 编译产物 |
| `compile_commands.json` | 含本机绝对路径，必须各机本地生成 |
| `.vscode/` | 个人调试配置，路径因电脑而异 |
| `.tools/`、`pyocd-venv/` | 本地工具链/虚拟环境 |
| `*.gif` | 文档大动图（单张 21 MB） |

### 8.3 编译方式（不需要提交，仅备忘）

在 VS Code 里 `Ctrl+Shift+B`，或者命令行：

```powershell
cd chassis
powershell.exe -NoProfile -ExecutionPolicy Bypass -File scripts/project.ps1 -Action build
powershell.exe -NoProfile -ExecutionPolicy Bypass -File scripts/project.ps1 -Action download-dap
```

`.vscode` 是每个人自己的，**不要提交**。README 里也写了"`.vscode` 文件夹换成自己的，不然编译调试的路径可能不对"。

### 8.4 换行符

Windows 上 `core.autocrlf=true`，本地是 CRLF、仓库里是 LF，这是正常的。
**不要**为了统一换行符做一次全仓库格式化提交，会让所有人的 diff 全部失效。

---

## 9. 命令速查表

### 查看状态

| 想干什么 | 命令 |
|---|---|
| 看改了哪些文件 | `git status` |
| 看具体改了什么 | `git diff` |
| 看已暂存的改动 | `git diff --staged` |
| 看提交历史 | `git log --oneline --graph --all` |
| 看某文件的历史 | `git log --oneline -- 文件路径` |
| 看谁改的某一行 | `git blame 文件路径` |
| 看远端地址 | `git remote -v` |

### 提交与同步

| 想干什么 | 命令 |
|---|---|
| 拉取远端更新 | `git pull` |
| 暂存全部改动 | `git add -A` |
| 暂存指定文件 | `git add 文件路径` |
| 提交 | `git commit -m "说明"` |
| 提交并推送 | `git commit -m "说明"` 然后 `git push` |
| 首次推送新分支 | `git push -u origin 分支名` |

### 分支

| 想干什么 | 命令 |
|---|---|
| 看所有分支 | `git branch -a` |
| 新建并切换 | `git switch -c feat/xxx` |
| 切换分支 | `git switch main` |
| 删除本地分支 | `git branch -d 分支名` |
| 删除远端分支 | `git push origin --delete 分支名` |

### 撤销

| 想干什么 | 命令 |
|---|---|
| 丢弃某文件未提交的修改 | `git restore 文件路径` |
| 丢弃全部未提交修改 | `git restore .` |
| 取消暂存 | `git restore --staged 文件路径` |
| 撤销最后一次提交（保留改动） | `git reset --soft HEAD~1` |
| 撤销已推送的提交 | `git revert <commit-id>` |
| 放弃合并 | `git merge --abort` |

### 临时保存

| 想干什么 | 命令 |
|---|---|
| 把当前改动存起来（切分支用） | `git stash` |
| 恢复存的改动 | `git stash pop` |
| 看存了哪些 | `git stash list` |

---

## 附：三句话记住 Git

1. **改之前 `git pull`，改完 `git add -A` + `git commit -m "..."` + `git push`。**
2. **功能开发开分支，做完发 PR，别直接怼 main。**
3. **已经 push 的提交不要 `reset -f`，要 `revert`。**

有疑问先 `git status`，它会告诉你现在在哪个分支、改了什么、下一步该干嘛。
