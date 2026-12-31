# 视觉接手 | 从一条任务码跑到工位复拍

先看[整车进度](../agent.md)。按[首页](../README.md)安装图像依赖，在项目根目录运行：

```sh
python -m tools.replay_vision
python -m unittest tests.test_team_replay tests.test_webots_shadow
```

这里的 `python` 指装好依赖的虚拟环境。全程不接相机、不控电机、不启动 Webots，不需要规则 PDF。正常回放最后显示 `12/12`：2 次读码、6 次顶面定位、2 组双帧定位、2 组拒绝。脚本读图片和记录的姿态、时刻重新调用 Pi 代码，不播放预写结果。

## 跟一件物料走

[前视图](../tests/fixtures/vision/webots/qr_00.png)读出 `213+312+312+231`。四组依次为第一批颜色、第一批粗加工环号、第二批颜色、第二批粗加工环号。1 红、2 黄、3 蓝。第一批先取黄色，放粗加工 3 号环，回抓后暂存到 3 号环；第二批黄色虽然去粗加工 1 号环，最终要叠在暂存 3 号环的黄色底件上。映射见 [competition_task](../raspberry_pi/task_plan.py)。下图是同任务码的两种独立数据源，不是一条连续实拍轨迹。

| Webots 原料区：黄件 | 合成粗加工 3 号：第一帧 | 同一腕相机移动后：第二帧 |
| --- | --- | --- |
| ![黄件](../tests/fixtures/vision/webots/wrist_2.png) | ![第一帧](../tests/fixtures/vision/wrist/213-6.png) | ![复拍](../tests/fixtures/vision/wrist/213-7.png) |

| 入口 | 输入、输出与拒绝条件 |
| --- | --- |
| [vision.py](../raspberry_pi/vision.py) | `decode_task` 从 BGR 图返回任务和角点，失败返回 `None`。`detect_blocks` 按颜色和可选顶面预计半径输出候选框、中心像素和面积。不是每个色块都能用来抓取。 |
| [raw_pickup.py](../raspberry_pi/raw_pickup.py) | `RawPickup` 要求唯一、可达且在取料窗口内的目标。图龄 <160 ms，连续稳定至少 640 ms，瞄准后重新取图，闭爪前复核。运动中、失帧、换视野都不能继承旧静止证据。 |
| [station_vision.py](../raspberry_pi/station_vision.py) | 空环 `ParkedMarks`、整行 `RowMarks`、有限视野 `WristMarks`。观察后用 `take_site` 一次性取出车体系环心 `ground`、颜色 `colour` 与顶面 `cap`。空环没有顶面。 |
| [roughing.py](../raspberry_pi/roughing.py) / [staging.py](../raspberry_pi/staging.py) | 回抓重新观测物料，不拿环心代替顶面；暂存二层需同色单底件。视觉定位、接触确认、账本推进是独立检查。 |
| [Webots 适配](../simulation/webots/mecanum/vision.py) | 将相机 BGRA 转为 BGR，复用 Pi 检测。不要复制一份算法到仿真目录，或把场景真值当识别输入。 |

## 腕相机约定

- 原始帧为 `uint8 BGR 640×480`，像素 `(u,v)` 向右、向下。车体坐标为前、左，单位 m；场地 x 向东、y 向北，航向 rad。`WristPose` 记录光心前、左、高、偏航及运动代号 `epoch`。`Mark.centre_px` 属于校正后的局部图，不是原图坐标。
- 停稳且有定位锚点后，同一腕相机换姿两次曝光，台架基线 16 mm，允许 12 至 24 mm。每帧默认图龄 ≤80 ms，两视图检查总时间自首帧起 ≤600 ms。颜色一致，环心和有物料时的顶面两次偏差各 ≤0.5 mm。车体、姿态或定位变化后旧结果不能再用。
- 图 1 台架将粗加工西到东设为 3、2、1；[默认布局](../simulation/webots/arena/layout.py)仍按 1、2、3 建点，仅在[台架实例](../tests/pi_mark_bench.py)反排。真实字形、镜像、行序、实际视野和手眼外参都要现场核对。双帧一致也不能排除共同标定偏差。

## 可用数据

- [Webots 图像与索引](../tests/fixtures/vision/webots/)：12 月 9 日历史渲染，索引中的半径是检测输入，中心是原算法输出，复跑须唯一命中且偏差 <2 px。不是独立标注或实拍准确率。
- [合成腕相机](../tests/fixtures/vision/wrist/)：两条任务码、光心、车体估计和时间戳。异常沿用匹配正常场次的首帧；[遮挡](../tests/fixtures/vision/wrist/occluded.png)是全灰注入，预期 `ring_geometry`；[过期](../tests/fixtures/vision/wrist/expired_frame.png)要连同 84 ms 延迟回放，预期 `expired_frame`。延迟来自[故障注入逻辑](../tests/test_pi_wrist_vision.py)，不是相机实测。
- [空环与整行](../tests/fixtures/vision/marks/)：用于目视对照，含遮挡、歧义、整行与缺边，不计入 12 项。[阴影回归](../tests/test_webots_shadow.py)另含 12 张历史帧与侧壁误识反例。
- [36 场计时](../tests/fixtures/vision/timing/)：`single` 逐环、`paired` 共停，同场景配对。索引记录实验参数和用时，JSONL 仅保留事件。用[账本测试](../tests/test_team_replay.py)复算，不等于重跑整场动力学。

补齐受控 PDF 后再运行 `python -m unittest tests.test_pi_wrist_vision tests.test_pi_station_vision tests.test_pi_raw_pickup tests.test_pi_roughing tests.test_pi_staging`，对应[腕相机台架](../tests/pi_wrist_bench.py)与[抓放台架](../tests/pi_roughing_bench.py)。

## 第一份交付

先复现两次拒绝，记录哪一层拦住了错误。经现场授权后，优先采同一工位的空环、单件、邻件遮挡和逆光双帧，覆盖红黄蓝并人工核对环号。每组保留原图、曝光及处理时间、腕姿与车体定位、独立量测中心、成功或拒绝原因。分别报告误放行、误拒绝、中心偏差和 Pi 图龄分布，不用合成样本调出的阈值直接下车。原片先留受控目录，审查后再选入回归集。
