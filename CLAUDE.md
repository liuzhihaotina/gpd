# 工作区说明

先读 [README.md](README.md)，再进入对应子项目。当前主线是 `tools/general_vla/` 和学习抓取；各项目独立管理运行依赖和脚本。`docs/真机/tmp/commands/` 包含多个项目仍在使用的共享脚本。

经典 GPD 点云抓取已归档到 [tools/gpd/](tools/gpd/README.md)，不是仓库根的默认构建或运行流程。旧路径中的 GPD 专属目录现在以 `tools/gpd/` 为根。

仓库不嵌套 Git 项目；不要提交采集原始数据、模型权重、凭据或构建产物。提交信息用 `type: 中文描述`，详见 `.clinerules/`。
