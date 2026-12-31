# LX01 树莓派程序

队内源码先看[视觉接手](../docs/vision.md)和[项目状态](../agent.md)。本页保留历史部署包的核对流程，普通图像回放不需要这些包。

整合分支为 `0.3.0rc2.dev0`，包含 pace4 的规划器变更，仅供离线回归。下文的 `0.3.0rc1` 安装说明只适用于 12 月 18 日归档包，核验时使用该包安装的程序，不要从整合源码目录导入。

`0.3.0rc1` 是四轮联调候选版。配套正式底盘 `lx01_chassis`，不能和旧版 0.2.1 或 ASCII 台架程序混用。包内自检不识别板上版本，也不证明电机停转。

## 离线安装与核对

保留两个原始 ZIP 和 `SHA256.json` 在同一目录。用独立验收记录中的清单 SHA-256 核对该文件，再依据清单核对 ZIP，之后才解压和安装。以下假设在 Raspberry Pi OS 上，`LX01-RaspberryPi.zip` 解压到原目录下的 `pi/`，当前目录是 `pi/`，`PIN` 为从验收记录取得的 64 位十六进制值。基础程序无需网络、串口库或视觉库。

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --no-index --no-deps ./lx01_pi-0.3.0rc1-py3-none-any.whl
lx01-pi --version
lx01-pi verify-bundle .. --manifest-sha256 "${PIN:?missing manifest digest}"
lx01-pi self-test
lx01-pi plan '123+312+321+231'
```

- `verify-bundle` 检查两份 ZIP、内部映像和 wheel 哈希、F405 向量、wheel 元数据、打包源码与当前运行的 Pi 模块。未提供独立摘要时只检查文件间一致性，不能认证来源。新建独立环境避免同版本旧 wheel 被保留。
- 已有人工导出的原始 Flash 文件时，可在上面的核对命令末尾加 `--readback-bin flash-from-08000000.bin`。须从 `0x08000000` 起始，至少覆盖整个 BIN，最大 1 MiB。仅比较映像长度，额外字节见 `unchecked_tail_bytes`。不连接探针、不读取芯片；操作者须另证文件来源、板号与读取地址。不能拿包内 BIN 当板上读回证据。
- `self-test` 走正式 Pi 发帧和回传检查，但端口和时钟都在内存中。七个 1 秒目标各有 20 条速度帧；无回传、两圈后断流、第三圈坏 CRC 分别在 0、2、1 条速度后中止，核对序号、速度、时刻和停车。它不运行板上固件。

从源码另装时，在 `raspberry_pi/` 目录执行以下命令。Python 3.10 及以上；安装可选依赖需预先准备对应平台的 pyserial、NumPy 与 OpenCV 包，或使用可用的软件源。

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install '.[vision,uart]'
lx01-pi plan '123+312+321+231'
```

`plan` 输出每批取料颜色、粗加工环号和最终暂存环号。上例第二批按 3、2、1 取料，暂存环为 2、1、3，从而按颜色堆到对应的下层物料上。

## 历史账本离线审计

批量审计器只读历史文件，不连接设备、不启动 Webots，也不产生控制帧。默认入口审计 `result.json`/JSONL；针对 Webots `handling_result.json` 或回放报告时使用窄扫描，避免读取无关大文件：

```sh
python -m raspberry_pi.task_ledger_batch LOG_ROOT \
  --include-handling-json --handling-only --summary
python -m raspberry_pi.task_ledger_batch LOG_ROOT \
  --include-replay-json --replay-only --summary
```

`--summary` 按状态和任务码汇总确认事件、期望事件及 `unconfirmed_events`。`--handling-only` 必须与 `--include-handling-json` 配对，`--replay-only` 必须与 `--include-replay-json` 配对；两种窄模式不能同时使用。`complete` 只表示明确库存确认事件满足 24/24，不代表硬件验收或校赛得分。

## 摄像头与停车雷达

```sh
lx01-pi qr --image task_qr.png
lx01-pi qr --image task_qr.png --display-png task-panel.png
lx01-pi detect --image wrist.png --code 2
lx01-pi qr --camera 0
python -m raspberry_pi.ld19p lidar-capture.bin
```

`qr` 和 `detect` 都可选用 OpenCV 相机编号或单张图片。`detect` 输出像素中心和包围盒。投影到实车夹爪坐标需要相机标定。`ld19p` 可解码串口原始抓包；`station_lidar_match` 对已停车、雷达已展开的单帧点列拟合已测圆弧。实车传感器安装外参和有效量程仍需测量。

`qr --display-png` 从读到的有效任务码生成 640 × 256 图像。整车模拟在扫码连续两帧一致后点亮车载屏。屏幕始终保留四组任务数字。PICK 统计从原料区和粗加工环正确抓起的件次，PLACE 统计在粗加工和暂存区稳定放下的件次。
车载程序可以调用 `raspberry_pi.task_display.render_task(text, picks, places)` 获取相同的 BGR 像素，屏幕型号、驱动、实际字体高度和安装可见性待实车验证。

## 静止回传与离线复查

已取得 `check-link` 记录时，不接硬件即可复查：

```sh
lx01-pi check-link --replay stationary.csv
```

现场须先完成架空、固定绝缘、供电、独立断动力和操作授权检查。只在配套 F405 已运行、接线和串口用途已确认后，用下列命令采集。该命令独占端口、只接收，不写 STOP 或速度，不能主动阻止运动；不和 `drive`、`wheels` 同开。异常要靠现场独立措施处置，不等采样结束。

```sh
lx01-pi check-link --uart /dev/serial0 --duration-ms 10000 --record stationary.csv
```

- 观察 200 到 3600000 ms，默认 10000 ms。只新建 CSV，保留 UTC 起点、相对微秒、序号、原始分片和空轮询。结束边界如落在半帧可多等一个 10 ms 槽。断开、异常退出或截断的无结束标记记录不能验收。`wheels --capture` 的原始二进制不含这些时间信息。
- `rx_ok` 表示在该采样时序下通过与 `drive` 共用的接收检查。首次失效见 `first_fault`，采集继续，恢复后不抹去异常。`ready_us` 为两圈就绪时刻，`max_poll_us` 为最长检查间隔。`complete_reports` 只按帧内四轮有效性和采样年龄计数，不代表每圈都及时到达。
- 节点依次为左前 1、右前 3、左后 2、右后 4。`span_counts` 是全程最大计数减最小计数，不是首尾差。可在采集时加 `--max-span-counts N`，任何一轮超过事先约定的非负整数 `N` 都记录 `span_fault` 并判失败。回放沿用原限值，不得改写；未设限的记录可在复查时显式加限。未设限时 `ok` 只评通信。位置读数不能替代独立停转、使能和急停检查。
- `stm_intervals_ms` 与 `rx_intervals_ms` 分别给出报告时间和本机收齐时间的最小值、P95、最大值。`rx_minus_stm_span_us` 是首尾两端经过时间之差，受调度、排队和时钟偏差影响，不能推出单程延迟。长期正向偏差也可能触发超龄，未做自动放宽。返回码 0 为通过所选检查，1 为观测失败，2 为参数、文件或设备错误。

## 底盘串口

```sh
lx01-pi drive --capture bench.bin --vx-mm-s 30 --vy-mm-s 0 --wz-mrad-s 0 --duration-ms 120
```

`--capture` 仅在本机新建普通文件，生成单向指令样本，不检查轮位。`--uart` 使用双向保护，不能靠抓包结果替代。接线和固件说明在配套 STM32 包的 `firmware/vehicle/README.md`。

- 实车 `drive --uart` 独占 115200 8N1 端口，不与 `wheels` 同开。保留 200 ms 发送静默，发序号 0 的 STOP，清空输入积压，在接下来 200 ms 内等两圈连续、完整、新鲜的四轮报告。通过后再发 STOP 和首条速度。准备时间不计入动作时长。没有回传不发速度。
- 清空输入时可能正好位于帧中。仅允许首个 10 ms 内开始、累计不足 38 字节且随后有至少 10 ms 静默的一段残片，`check-link` 报告 `reset_fragment_bytes`。完整坏帧不能按残片跳过。轮位帧前缀为 `A5 01 10`，载荷必须为 22 字节，已能判错的帧头不等补齐。
- 速度目标每 50 ms 刷新，到截止点只请求 STOP，不补发。非阻塞读取的目标检查间隔为 5 ms，写超时 20 ms。四轮中任一样本的报告年龄加本地经过时间超过 100 ms 即失效。分片从首段到达前的轮询计时；已超龄时先停，不用积压报告续期。
- 运动中缺轮、坏帧、序号不连续、计时或编码器跳变、回传积压、超龄及收发失败均中止本次动作，尝试写 STOP，命令返回非零。按每圈四个 10 ms 查询槽检查 STM 时间间隔；Pi 端收到相邻两圈的间隔比 STM 间隔短超过 10 ms 也拒绝。两端 32 位序号和 STM 毫秒允许正常回卷。上述阈值须在真实调度与布线条件下复核。
- Python 接口 `with DriveLink(stream) as link` 每次会话只允许一次 `drive_for`，恢复通信不自动续转。只有普通文件或 `BytesIO` 可显式指定 `capture=True`。`motion_frames_written` 和 `stop_written` 只代表本地写入，不证明 F405 或驱动器执行，也不替代硬件急停。

## 分工

用 `lx01-pi wheels --uart /dev/serial0 --duration-ms 1000` 读一秒位置，或用 `lx01-pi wheels --capture feedback.bin` 回放 F405 输出。每行给出 F405 毫秒、左前/右前/左后/右后四轮的位置计数和采样年龄。缺失轮显示 `null`。仅在相邻两圈连续且四轮有效时输出车体前向位移、侧向位移（m）及转角（rad）。中断后需要新的两圈数据。该入口只读串口，动态测量还需检验带载轮径、轴向和打滑误差。

- `task_plan.py` 和 `mission.py` 负责任务码和每批搬运顺序。Webots 的整场状态机调用同一个任务入口。正式 Pi 适配层可用 `perform_task_with_ledger()` 获取动作确认行和 24 事件账本回放结果；确认只在对应动作返回后产生。各站驱动负责确认到位、夹持和落位。
- `mission_runtime.py` 提供 `PiMissionRobot` 适配层：导航驱动实现 `go_to(station)`，机构驱动实现取料、粗加工、回收、暂存和批确认；未冻结的 UART/PWM 细节留在这些驱动对象内部。
- `run_logged_task()` 可把一次任务写成审计器直接读取的 JSONL；成功记录包含 24 个确认事件，异常记录包含终止未知态。
- `PlannedStationNavigator` 把现有 `Planner` 的路径拆成闭环执行段，驱动层只需实现 `drive_segment(target, duration_s)`；路径失败会在进入机构动作前返回错误。
- `vision.py` 负责二维码和物料识别，`raw_window.py` 用图像观测转盘停驻时间。
- `kinematics.py`、`planner.py`、`axis_odometry.py`、`station_lidar_match.py` 提供体坐标运动学、路线搜索和停车定位。规划器由调用端传入赛场地图。
- `drive.py`、`bridge_wire.py` 对接 F405 底盘串口。树莓派发送车体速度，F405 完成限幅、麦轮混合、四轮 CAN 发送和失联停车。

当前实车程序开放任务解析、单帧视觉、雷达抓包解码、定时底盘指令和四轮位置遥测。端到端六件自动赛程仍需验证新固件与 Pi 的双向实线通信，接入 IMU、机械臂动作与抓放反馈，并使用实测相机及雷达标定参数。Webots 的地图、理想挂接、仿真裁判与设备模型位于 `simulation/webots/`。
