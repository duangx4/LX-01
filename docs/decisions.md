# 项目决策

## 2026-12-05 · 换站路线与返航观察位

仿真调参优先保留在同一组扰动中覆盖原档成功场次的档位，再看整场配对用时及最小间隙。当前采用 `station-rough-fit` 作下一轮起点。底盘以里程计和 IMU 行驶，在含返航的九处停车校正，保留原工位和 25 mm 放料中心判据。实跑与逐场判定（本地归档）

## 2026-12-05 · 整场仿真提速

以六件全部按任务码完成、九停各三帧、回库静止、独立回放通过及三项最小净空为正作为比较条件。赛道计时继续采用参数化麦轮与理想抓取夹具，成品 STEP 的机械传动与实物计时单独验证。所有 Webots 试跑经共享六名额入口排队。实跑与恢复点（本地归档）

## 成品车放料与两端部署

成品车以指定托面在开爪前连续接触物料底部作为放料条件。升降到底仍无支撑时继续夹持，当场记未完成。正式地面与高台验证各自归档。Pi 和 F405 的源程序分别从 `raspberry_pi/` 和 `firmware/vehicle/` 部署。模拟器调用共用的 Pi 任务算法。决策依据与实测（本地归档）

## 2026-12-08 · 成品整车两批赛程

固定赛场中，粗加工停扫点向车道内移 30 mm，暂存区两批均在北端环位停扫，收雷达后再到指定环位作业。正式验收逐项回放 24 次物理交接、4 段三槽同载、三组双层支撑、8 次停车点云、车载屏读数和整车活动件外廓。带轮滑的停车校正另存于候选分支。整车回放与恢复点（本地归档）

## 2026-12-19 · 校赛前软件与协作边界

校赛前按现有三板、单臂单夹爪、三位料盘、双相机、单雷达和现有 STEP 装配体开发。以比赛得分优化和实车共用逻辑的数字孪生为目标，允许开发本地调试上位机，优先仿真和回放，接触实车须另获授权。此决定不授权改板、改结构、烧录、驱动或对外发布。

## 2026-12-19 · 离线开发与电脑资源

2027 年 3 月校赛前，按[离线开发路线](planning/智能搬运详细开发规划.md)推进。离开台架期间连只读设备也不接，先用日志和虚拟设备验证。优先比较限时有效得分、完成率和一环精度，再看整场时间；不放宽抓放、净空或停转条件换成绩。开发进程合计以 CPU 25%、GPU 15%、额外内存 4 GB 为上限，重任务使用低优先级单线程；Webots 须获授权，排队且单实例。

## 2026-12-19 · 任务级联锁计时与抽象边界

任务联锁继续保持独立离线模块，不并入当前四轮底盘映像，也不新增未经标定的 PWM、CAN 或 UART 参数。联锁只协调底盘停止、双轴就绪、夹爪确认、料盘分度和可选释放确认，并在反馈过期、急停、顺序撤回或阶段超时时锁止。阶段计时改用显式初始化标志，避免系统启动时间为 0 时把合法时间戳误判为未初始化。主机回放若缺少原生 C 编译器只能记录为跳过，不能把 ARM 编译当成主机行为验收。

## 2026-12-19 · 任务请求切换与空输入边界

任务进行中收到不同槽位或不同释放要求时，不允许静默重置阶段和超时；直接进入 `TASK_LOCKED/TASK_CONFIG`，由上层显式复位后重新发起任务。`vehicle_task_guard_tick` 收到空输入也锁止为配置故障，避免把调用方缺失数据当作安全状态。相同请求仍保持幂等，不延长当前阶段计时。该边界只影响抽象任务协调，不增加任何硬件协议或输出参数。

## 2026-12-19 · 两批任务账本与未知态

在任务联锁之上增加独立账本，记录两批三件物料的取料、粗加工放置、回收和暂存确认。账本接受单调事件序号并严格检查颜色、槽位、批次和前置状态；重复、乱序、错色、错槽或跨批事件会锁止。无法确认的物料必须显式进入 `UNKNOWN` 并阻断自动推进，不能为了完成计数写成成功。账本只输出状态/故障，不承载底层驱动参数。

树莓派侧只做任务计划到账本事件时间线的适配和离线回放审计，不复制 F405 的安全锁止决策。Python 回放可以判定完整、不完整、未知和事件矛盾，但不能授权真实动作或替代硬件反馈。

日志适配只接受明确的库存确认事件推进账本：`batch_loaded`、`roughing_confirmed`、`batch_recovered`、`staging_confirmed`。路线、视觉和运动事件不算物料成功；失败记录转成未知终止。缺字段或错批只保留不完整证据，不猜测成功。

## 2026-12-19 · 历史场次批量账本审计

新增只读 `raspberry_pi/task_ledger_batch.py`。批处理器递归读取指定目录中的 `result.json` 与 JSONL，优先使用高层库存确认行；旧场次仅使用明确的 `display_frames`（`raw_pick`、`rough_place`、`rough_pick`、`staging_place`）展开 24 个账本事件。任务码缺失、字段缺失、坏 JSON 或账本顺序矛盾判为 `invalid`；显式失败/中止判为 `unknown`；只确认前缀判为 `incomplete`；只有严格回放 24 事件才判为 `complete`。输出包含源路径、任务码、确认事件数和原因，不改写原始日志，也不产生硬件控制参数。

`runs.json` 只作为人工复核汇总入口。即使 `staged=6`、`passed`、`feasible`、`task_checks` 全部成功，只要没有明确的库存确认事件流就判为 `invalid:summary_only_no_inventory_events`，不能升格为 `complete` 或 `incomplete`。同时存在 `task_code` 与 `task_read` 时必须一致；显式 `failed`/`aborted`/`fault` 优先进入 `unknown`。该适配保留 `job`、数组索引、`staged` 和原始摘要字段，不修改源文件。

## 2026-12-20 · 回放报告接入任务账本

历史 `report.events` 按物料交错记录取料、粗加工放置、回收和暂存，不能直接按原顺序回放。批量审计器新增可选 `--include-replay-json`，只读取含 `report.events` 的 JSON，并从 `report.task` 取任务码；按任务账本的四阶段顺序重排后再严格校验颜色、来源/工位、物理槽位和 `missing=[]`、`verified_s`。`replay_status` 或 `error` 只用于识别显式失败，不把 `verified` 或其他摘要字段单独当成完成。

真实 `logs/lx01-replay` 扫描得到 1 个 24/24 完整样本和 10 个 12/24 截断样本。第二批首件与粗加工 3 号位的确认只来自对应物料行；第二批 `b2_rough_place_3` 的日志阶段名不等于物理 3 号位，槽位仍按任务计划核对。失败回放缺少任务码时继续保守判无效，不猜测账本结果。

## 2026-12-20 · handling_result 账本适配

旧 Webots `handling_result.json` 具备明确的逐件确认事件，因此增加可选 `--include-handling-json`。任务码只从 `task_confirmed.observation.text` 读取；`batch_loaded`、`roughing_confirmed`、`batch_recovered`、`staging_confirmed` 进入同一 24 事件账本，过程事件不单独推进。`ok`、`passed`、`complete`、`placements` 和几何评分不作库存完成证据。桌面历史入口的 15 个样本中 14 个为 `complete (24/24)`，1 个因缺任务码保留 `invalid`。适配器只读，不改历史源文件，不涉及硬件或 Webots 运行。

## 2026-12-20 · 历史账本聚合输出

批量审计器新增可选 `--summary`，仅对逐源审计结果按状态和任务码计数，不改变任何源的保守判定。宽目录扫描仍可能包含默认的 `result.json`/JSONL；需要聚合特定日志时应传入具体文件或窄目录，避免无关大文件占用时间。

## 2026-12-20 · handling_result 窄扫描

为避免历史目录审计的无关 I/O，增加 `--handling-only`。该选项只在与 `--include-handling-json` 联用时生效，目录递归仅发现 `handling_result.json`，默认 `result.json`/JSONL 扫描行为不变。真实 15 个样本的聚合结果与逐文件扫描一致，仍为 14 个完整、1 个无效。

## 2026-12-20 · 回放聚合严格槽位复核

当前代码对 `logs/lx01-replay` 的 11 个源给出 1 个完整、5 个不完整（12/24）和 5 个无效（缺 `target_number`）；`seed42` 子目录为 1 个完整、5 个不完整。根目录缺目标槽的历史源必须保持 `invalid`，不能沿用旧口径把它们记作不完整，也不能从阶段名推断物理槽位。

## 2026-12-20 · 限时回放首个缺口

限时裁判摘要新增 `first_missing`，仅根据截止时间内的物理证据列出首个未完成交接及缺失字段，便于按瓶颈补证据。该字段不改变 `handoffs` 判定，不读取终局摘要补齐缺口。

## 2026-12-20 · report.events 窄扫描

与 handling 审计保持一致，新增 `--replay-only`。该选项只在与 `--include-replay-json` 联用时生效，目录递归仅发现含 `report.events` 的 JSON，避免审计回放时读取无关 `result.json`/JSONL；默认发现行为不变。

## 2026-12-20 · 账本未确认缺口统计

聚合输出新增 `unconfirmed_events`，按总量和任务码计算期望事件减去已确认事件的差值。该指标仅用于样本优先级和缺口定位，不改变源状态，不将未确认事件解释成硬件故障或官方扣分。

## 2026-12-20 · 账本窄扫描参数边界

`--handling-only` 必须与 `--include-handling-json` 配对，`--replay-only` 必须与 `--include-replay-json` 配对，两种窄扫描不能同时使用。错误组合在解析阶段拒绝，避免用户以为扫描已执行但实际没有目标源。

## 2026-12-20 · 账本原因聚合

`--summary` 新增 `by_reason`，单独统计完成、确认前缀不足和缺字段等原因。原因聚合只服务于人工复核排序，不改变保守状态，也不把不同失败类型合并成成功或同一类不完整。

## 2026-12-20 - Replay first missing diagnostic

The batch audit now exposes optional `first_missing` metadata for a strict
confirmed prefix. It is derived from the frozen ledger timeline and is only
for sample triage. Missing `target_number` remains invalid; `planar.ring` is
not accepted as a destination-slot substitute.

`--summary` also aggregates these diagnostics under `by_first_missing`, so
repeated bottlenecks can be ranked without changing any source verdict.

Replay schema failures also expose `invalid_event` location metadata for a
missing or mismatched `target_number`. The expected slot is plan context only;
it never substitutes for the missing observation.

## 2026-12-20 · 按任务码聚合首缺口

`--summary` 的 `by_task` 增加 `by_first_missing`，在不改变逐源
`complete`/`incomplete`/`unknown`/`invalid` 判定的前提下，按任务码统计重复的
首个未确认事件。该字段只用于样本排序和补证据，不把缺口解释成硬件故障或
比赛得分，也不从旁路摘要推断库存完成。

## 2026-12-20 · 回放物料身份严格校验

回放报告的每个已识别交接行必须满足 `material_id == colour + 6*(batch-1)`。
缺失、布尔值、非整数和不匹配都锁止为 `replay_material_id_mismatch`，并记录
行号、批次、物料序号、期望值与观测值。该检查只收紧离线证据审计，不改变控制
协议或正确样本的完成判定。

## 2026-12-20 · 回放确认时间严格校验

回放行的 `verified_s` 只有在为有限的整数或浮点数时才可作为确认时间。
字符串、对象、布尔值、正负无穷和 `NaN` 都锁止为
`invalid_replay_verified_time`，避免非时间值冒充物理证据。该检查不改变缺失
确认的 `incomplete` 前缀判定，也不涉及控制路径。

## 2026-12-20 · 批次字段拒绝布尔整数

回放和 handling 账本入口显式拒绝布尔类型的 `batch` 字段。Python 中布尔值是
整数子类，若不单独排除会把 `True` 当作批次 1；现在分别返回
`invalid_replay_batch` 或 `invalid_confirmation_batch`，不影响正确整数批次。

## 2026-12-20 · 核心账本数值字段严格类型

核心 `replay_ledger` 对 `sequence` 以及正常事件的 `batch`、`item`、`color`、
`slot` 要求严格整数，拒绝布尔和浮点等可被 Python 相等规则混淆的值。高层
handling 转换同时拒绝布尔 `batch`、`codes`、`code` 和 `ring`，防止伪造行以
`True == 1` 绕过完整时间线。

## 2026-12-20 · 核心账本结构与顺序边界

账本 API 统一把任务结构、事件列表和 handling 行列表当作受信输入边界：
缺字段、非法颜色/槽位、重复颜色、跨批颜色集合不一致、非排列槽位、非序列
容器和非映射行均以稳定 `LedgerReplayError` 拒绝。handling 转换只按冻结时间线
追加事件，提前确认、重复确认或阶段错序不再静默推进。该收紧只影响损坏或伪造
输入，合法 `competition_task` 回放结果保持不变。

## 2026-12-20 · 回放来源槽位一致性

回放报告中粗加工和暂存交接的 `slot` 若出现，必须是该物料当前车载槽位；
缺省仍按历史兼容口径处理，错误值、布尔值和非整数均锁止为
`replay_source_slot_mismatch`。目标槽位继续只由 `target_number` 提供，不用来源
槽位替代目的槽位。该检查防止带有矛盾来源位置的回放被判为完整。

## 2026-12-20 · Pi 闭环导航与机构确认适配

运行时新增 `DriveLinkMissionNavigator`：规划器仍负责合法路径和段时长，
每段通过注入的 `DriveLink` 闭环执行，速度从现有 `waypoint_command` 的 SI
单位转换为链路整数单位；工位到站由注入的确认回调判定，失败明确为
`arrival_unconfirmed:<station>`。新增 `CallbackMissionMechanism`，抓取、粗加工、
回收、暂存和批确认只接受注入回调/反馈，不写死 PWM、CAN 或 UART 参数；回调
返回 `False` 或抛错均阻断任务并保留失败证据。

`run_logged_task()` 现在接入第二批补料回调并记录 `batch_refill_confirmed`；
补料异常记录实际失败批次，账本仍只由明确库存确认事件推进。新增离线两批回放
专项，JSONL 经 `audit_file()` 判定 `complete / 24`，不连接硬件、不烧录、不启动
Webots。

同一运行时新增 `WheelPoseTracker`，直接消费现有 `wheel_feedback.body_increment`
并用 `kinematics.integrate` 累积 SE(2) 位姿。反馈序号不连续、过期或不一致时停止
位姿更新并返回明确错误；不引入新的串口帧或设备协议。

## 2026-12-20 · 更正 Pi 导航与两批回放的验收范围

本条更正上节“每段通过注入的 `DriveLink` 闭环执行”的表述。以 `2038817` 为准，
`DriveLinkMissionNavigator` 每段只计算一次速度，`drive_for()` 在段内重复发送同一速度。
`WheelGuard` 检查回传是否可用，但没有把轮位变化用于段内纠偏。`WheelPoseTracker`
只有独立测试调用。到站回调可否决动作，不能证明已有工位定位或真实停稳确认。

`test_pi_logged_e2e.py` 使用记录调用的替身，24/24 只证明给定成功返回时编排与账本一致。
`CallbackMissionMechanism` 允许 `None` 作为成功返回，不能据此认定收到夹爪或料盘反馈。
原专项结果保留，后续按[导航接手任务书](planning/智能搬运详细开发规划.md#pi-导航接手任务书)
分别验收运动纠偏、停车、物料状态和任务账本。此次仅更正文档，未修改控制代码。
