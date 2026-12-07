# 协作约定

## 分支

- `main`：保持可编译、可运行
- 新功能：`feature/<简短描述>`
- 修问题：`fix/<简短描述>`
- 文档：`docs/<简短描述>`

改动通过 Pull Request 合入 `main`，不要直接往 `main` 推。

## 提交信息

使用前缀，便于看历史：

```
feat:     新功能
fix:      修 bug
refactor: 重构（不改变行为）
docs:     文档
chore:    构建/配置/杂项
test:     测试
```

示例：

```
feat(rl): add creep policy support
fix(bringup): wait for encoder before switching to RL_MOVE
docs: update architecture status table
```

## 不要提交

```
build/
install/
log/
__pycache__/
*.pyc
.vscode/
```

已在 `.gitignore` 中配置。若发现 `git status` 里出现这些目录，说明 `.gitignore` 被改坏了。

## 修改消息接口前

`robot_interfaces` 是跨包契约。增删/修改消息前：

1. 先在 GitHub Issue 里说明
2. 合并后通知其他人重新编译（`./scripts/build.sh`）
3. 同步更新 `ARCHITECTURE.md` 的话题表

## 新增包

1. 放到对应分层目录（`controllers/`、`robot_bridges/`、`commands/`、`navigation/`、`perception/`）
2. 包名、`project()`、`package.xml <name>` 三者必须一致
3. 消息依赖用 `robot_interfaces`，共享头用 `robot_common`
4. 在 `robot_bringup` 的 launch 或 config 中登记

## 实机相关

- 仿真验证通过后再上实机
- 实机与仿真必须使用不同的 `ROS_DOMAIN_ID`（仿真 42 / 实机 0）
- 实机联调时不要启动 `sim_bridge`（`enable_sim_bridge:=false`）
- 上实机前确认 `sim_bridge` 未被启动（它会和电机板内部 PD 冲突）
- 急停：手柄 `LB + B`（DAMPING）

## 代码风格

- C++：跟随现有文件的 4 空格缩进与命名习惯
- Python：`ament_flake8` 检查
- 不要提交注释掉的大段死代码，用 git 历史保留
