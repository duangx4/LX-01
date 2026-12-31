# Webots R2025a 仿真工程

要看图像结果先读[视觉接手](../../docs/vision.md)。回放现成图片不启动 Webots。要重建场地请先按[仓库首页](../../README.md)补齐受控规则 PDF。

| 目录 | 用途 |
| --- | --- |
| [worlds](worlds/) | 成品车 lx01.wbt、麦轮、场地及简化冒烟世界。car_smoke.wbt 仅为占位模型，不验证扫码、实际麦轮或抓放。 |
| [protos](protos/) | 两版整车 PROTO、网格及 [Rev2 坐标清单](protos/meshes/lx01_rev2/mesh_manifest.json)。STEP 设计源文件不随仓分发，不能仅靠本仓从 CAD 重新导出。 |
| [arena](arena/) | 规则文件校验、场地图和物料几何。派生参数及默认布局不是现场标定。 |
| [mecanum](mecanum/) | 运动、传感器、抓放、回放与独立审计。[视觉适配](mecanum/vision.py) 调用 Pi 算法。 |
| [controllers](controllers/) | 各世界的控制器；[bridge](bridge/) 只服务简化冒烟场景，不是成品车接口。 |

Webots 运行环境与 MCP 均不随仓安装。[图像依赖](requirements-handling.txt)和[可选冒烟桥依赖](requirements.txt)分开安装。需要单独授权才能启动模拟器；仅在独占时段通过[排队脚本](../../tools/run-limited-lx01.ps1)运行单场，不并发。历史报告、原始日志和本机环境不随仓分发。
