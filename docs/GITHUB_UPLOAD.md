# fuelgazebo-simulation 上传 GitHub 说明

## 对应仓库

- 远端地址：`https://github.com/STARLIGHT3557/fuel_LTAOM.git`
- 默认分支：`main`

## 上传前检查

在 `fuelgazebo-simulation` 工程根目录执行：

```bash
cd /home/axg/workspace_test/fuelgazebo-simulation
git status --short
git remote -v
git log --oneline -5
```

确认：

- `origin` 指向 `https://github.com/STARLIGHT3557/fuel_LTAOM.git`；
- 当前分支为 `main`；
- `simulation/build`、`simulation/devel`、`simulation/runtime`、`__pycache__` 等运行产物已被 `.gitignore` 忽略，不需要上传；
- 不要把本机个人配置（如 `simulation/config.local.sh`）或地图数据提交到仓库。

## 上传命令

```bash
cd /home/axg/workspace_test/fuelgazebo-simulation

# 1. 查看改动
git status --short

# 2. 暂存全部改动（按需要修改提交说明）
git add -A

# 3. 提交
git commit -m "feat(sim): 完善LTAOM与FUEL串联、稠密PCD与已知区域跳过建图"

# 4. 推送至远端 main 分支
git push origin main
```

如果远端已有新提交导致推送被拒绝，先同步再推送：

```bash
git pull --rebase origin main
git push origin main
```

## 注意事项

- 推送需要本机已配置 GitHub 凭据（HTTPS Token 或 SSH key）；仓库使用 HTTPS 远端时，按终端提示输入用户名和 Personal Access Token。
- 推送时遇到网络超时（如 `Failed to connect to github.com port 443`）可稍后重试。
- 本次上传主要改动：
  - Faster-LIO → LTAOM → FUEL 串联链与对齐里程计输出；
  - LTAOM 历史回环门控、同原点对齐启动与实时修正幅度门控；
  - `merged_map.pcd` 稠密点云累积节点；
  - SDFMap 已占据体素清除门限与已知区域跳过建图；
  - 相关测试与文档更新。
