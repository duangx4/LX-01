# 砺行 LX-01 | 智能搬运车

[工程进度与阻塞](agent.md) · [视觉同学从这里开始](docs/vision.md) · [仿真样本](tests/fixtures/vision/) · [完整规划](docs/planning/智能搬运详细开发规划.md)

前视相机读任务码，腕相机负责取料和工位定位。树莓派规划路线并维护交接账本，STM32F405 执行底盘速度与停车命令。每批 3 件，依次从转盘上料、粗加工放置、回抓、暂存；第二批按同色叠放。两批一共 24 次交接，识别成功不等于抓放完成。

## 五分钟离线回放

在仓库根目录，用 Python 3.12 创建独立环境。只读随仓文件，无需 Webots、规则 PDF、摄像头或开发板。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r simulation/webots/requirements-handling.txt
.\.venv\Scripts\python.exe -m tools.replay_vision
.\.venv\Scripts\python.exe -m unittest tests.test_team_replay
```

Linux / macOS 用 `python3.12` 建环境，后面换用 `.venv/bin/python`。第一条回放预期 `12/12`，含两次正确拒绝；单测还会从 36 份离线账本重新计算 180 秒进度。和现场精度是两回事。

| Webots 前视二维码 | Webots 腕相机物料 | 合成工位复拍 |
| --- | --- | --- |
| ![前视](tests/fixtures/vision/webots/qr_00.png) | ![原料](tests/fixtures/vision/webots/wrist_2.png) | ![工位](tests/fixtures/vision/wrist/213-7.png) |

## 工程入口

| 工作 | 从哪里读 |
| --- | --- |
| 树莓派 | [任务码](raspberry_pi/task_plan.py) → [两批调度](raspberry_pi/mission_runtime.py) → [导航](raspberry_pi/arena_navigation.py) / [抓放](raspberry_pi/roughing.py) → [账本](raspberry_pi/task_ledger_batch.py) |
| 电控 | [底盘固件与帧格式](firmware/vehicle/README.md)、[Pi 端](raspberry_pi/drive.py)、[协议约定](interfaces/README.md)。诊断固件与底盘程序不可混用。 |
| 仿真 | [Webots 工程](simulation/webots/README.md)、[两版网格](simulation/webots/protos/meshes/)、[几何测量](tests/records/2026-12-04-LX01-STEP/)、[离线台架](tests/pi_wrist_bench.py) |
| 设计依据 | [决策与更正](docs/decisions.md)、[电控知识](docs/knowledge/README.md)、[BOM](hardware/bom/)、[引脚](hardware/pinout/)。历史候选和规划不是装车清单。 |

## 完整离线验证

1. 场地相关用例需要队内获准取得的 **2027 命题 PDF**。放到 [arena_config.json](simulation/webots/arena/config/arena_config.json) 的 `rule_source.path` 指定的仓库相对位置。大小须为 647037 字节，SHA-256 按同一字段校验。不要提交 PDF 或绕开验证。
2. 在 VS 2022 开发者 PowerShell 中用上述环境执行 `.\.venv\Scripts\python.exe -m tools.verify_tests`。主机 C 测试需要编译器；历史 seed 42 关节重建另需未分发的完整轨迹，缺档会跳过。不要把跳过计作通过。
3. Windows 安装 STM32CubeIDE，把 `STM32CUBEIDE_DIR` 指向含 `plugins` 的安装目录，执行 `.\tools\build.ps1 -Project lx01 -Clean`。仅编译。`firmware/f405_smoke` 只保留整车依赖，非完整冒烟工程：[HAL](firmware/f405_smoke/Drivers/STM32F4xx_HAL_Driver/LICENSE.txt)、[CMSIS](firmware/f405_smoke/Drivers/CMSIS/LICENSE.txt)、[Device](firmware/f405_smoke/Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt)。

## 队内协作

仅限授权队员。以 `main` 为基线建个人分支，提交时附样例、复现命令、失败项及证据范围。先看[协作约定](AGENTS.md)。不得公开仓库、网格、图像和测量数据。原工程历史、原理图与 PCB、STEP、厂商与赛事原件、第三方参考工程、全量日志、个人配置和编译产物均不在此仓。
