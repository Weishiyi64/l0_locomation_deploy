# L0 软停止最终交付与集成说明

**版本** `stop-speed10-20261204-selective-repair` · **源码整理日期** 2026 年 12 月 7 日 · **平台** L0 V5 / RK3588 / ROS 2 Humble

## 1. 交付内容

本分支为源码交付。源代码、模型与运行配置从仓库根目录部署，原动作播放包另行安装。1204 已编译提测包随交付资料单独分发。

源码包仅提供 **Speed10 RKNN FP16** 补间入口。启动参数 `stop_decoder=speed15` 沿用交付配置中的命名，`speed15` 对应当前 Speed10。v2000 的入口、专用推理和模型已从本次源码交付移除。

## 2. STOP 功能与流程

```mermaid
flowchart LR
    A["原动作 WBC 播放"] --> B["LT＋方向键左"]
    B --> C["原 WBC 继续控制<br/>Speed10 异步规划"]
    C --> D["生成通用参考<br/>专项范围内判别并选用修正"]
    D --> E["C++ 校验并接入参考"]
    E --> F["Sonic 跟踪<br/>需要时按实测放行抬脚"]
    F --> G["AMP 1124 零速度接管"]
    C -->|规划失败或超时| H["原 WBC 完成当前动作"]
    E -->|参考或跟踪器无效| H
    H --> G
```

1. **触发。** 播放中按 **LT＋方向键左**，手柄上升沿通过 `control/wbc/stop` 提交当前动作请求 ID。WBC 控制器确认请求归属，以当前参考为停点，采集前、中、后三帧及同拍 IMU、编码器观测。异步规划期间由原 WBC 控制，符合条件的前倾、移重或换脚阶段会冻结未来参考预览。
2. **规划。** C++ 通过本地 socket 向 Python worker 发出 `plan`。Speed10 用实测姿态和绝对关节角重建起点，以支撑足位置和航向计算 AMP 终点，允许骨盆水平移动。基础或增强网络预测下肢参考，主机补齐上身收势。根据足位和运动状态，可启用制动、移重、快速收脚、落脚或起身时序。原有专项范围内由判别器选择是否调用修正。
3. **播放。** C++ 校验帧数、有限值、四元数与门控参数，约束下肢关节范围，并在帧数预算内插帧处理较大的关节变化。参考以 **50 Hz** 播放，每拍 **20 ms**。命中下跪起身标志用 **Sonic800 73983**，深蹲和其他回正用 **Sonic800 035000**。接入时复用实测状态、已发动作及已播放的参考历史，并校验控制配置兼容性。
4. **抬脚放行。** 有准备边界时先执行制动或移重。抵达边界后暂停推进并限制 Sonic 前瞻，按新采样的速度、支撑、接触和姿态放行。普通门控 **0.14 m/s、连续 3 个有效拍**，符合条件的制动参考和瑜伽用 **0.30 m/s、1 拍**。通常最多等待 **0.32 秒**，长 Box 移重或符合平稳条件时可延长至 **0.48 秒**。门控回复超过 **40 ms** 视为过期。无准备边界的参考直接播放。
5. **交接。** 参考结束、抬脚等待超时、门控观测异常、机身超出约 **70°** 的 STOP 播放包络或自按停起满 **8 秒**，都请求 **AMP 1124** 的新鲜零速度结果。交接前持有有效命令，获得与本次交接匹配的输出后按约 **0.35 秒**的回 AMP 流程切换。硬件急停和电机保护独立工作。

**时限与回退。** 规划应答预算 **180 ms**，控制器接入窗口 **220 ms**，单次 `gate` 应答预算 **30 ms**。参考接入前遇到模型不可用、规划失败或超时、参考无效、所选 tracker 不可用或配置不匹配时，原 WBC 继续完成该动作，再按正常流程回 AMP。两套动作播放包共用 STOP 控制、模型和门控。切换播放包可能改变按停时的实际状态，从而改变具体选路。

## 3. 板端接口与网络输入输出

| 工作进程接口 | 输入 | 输出 |
| --- | --- | --- |
| `plan` | `[3,28]` 原动作参考，IMU 四元数 4、机体系角速度 3、绝对关节角 21、关节速度 21，以及静止标志、Box 制动许可、动作 ID、参考帧号。 | `rows[N,28]`、下肢有效帧数、抬脚边界、支撑侧、门控阈值及拍数、参考分支、加速系数和下跪 tracker 标志。 |
| `gate` | 当前参考和准备边界参考、最新 IMU 与编码器、支撑侧、速度阈值和适用门控选项。 | `ready`，由 C++ 累计连续有效拍。 |

全身 28 维参考按 **骨盆 XYZ（m）＋根姿态 WXYZ＋21 个 WBC 顺序绝对关节角（rad）** 排列。若从相对默认角的控制历史取关节位置，送 worker 前加回默认角。增强网络的 15 维条件由骨盆线速度 3、角速度 3、双足载荷 2、双足接触 2、速度置信度 1、载荷有效标志 1、接触置信度 1 和左右支撑标志 2 组成。板端由 IMU、编码器和足底运动学估计速度及接触，未用标定足底力时将载荷及有效标志置零。

| 模型 | 输入 | 输出及用途 |
| --- | --- | --- |
| `baseline/endpoints.rknn` | 起点、AMP 终点各 `[1,21]`。21 维含骨盆 XYZ、旋转矩阵前两行及 12 个腿关节角。 | 端点特征和时长 logits。 |
| `baseline/motion.rknn` | 插值姿态和 5 维相位组成 `queries[1,228,26]`，另有端点特征、时长掩码。 | 每帧 21 维姿态残差。主机合成下肢参考并保留两端点。 |
| `enhanced/endpoints.rknn` | `first[1,21]`、`last[1,21]`、`state[1,15]`。 | `memory[1,2,96]`、`logits[1,219]`、`phases[1,3]`、`context[1,96]`。三个阶段量用于定位准备边界、落脚开始和落脚。 |
| `enhanced/motion.rknn` | `queries[1,228,26]`、`memory[1,2,96]`、`key_bias[1,228]`、`context[1,96]`。 | `delta[1,228,21]`。主机取有效帧、恢复坐标、约束支撑脚高度并合成全身参考。基础与增强模型的预测帧数均为 10–228。 |
| `wide-timing.rknn` | 起点站宽、剩余收脚距离、参考收脚 10–90% 用时，合计 `[1,3]`。 | `[1,2]` 为时序值和置信度。符合条件的直接单步从 **10 cm** 开始评估，通常 **1.2–3 倍**。达到 **15 cm** 且置信度满足条件可用模型系数，其余适用候选按时长估算。 |
| `airborne-timing.rknn` | 支撑方向的横向速度、剩余横向回收距离、摆脚净空，合计 `[1,3]`。 | `[1,1]` 为已悬空摆腿的速度系数。 |
| `recovery-timing.rknn` | `[1,2]` 类型标志，区分高抬脚落地和稳定双支撑深蹲。 | `[1,2]` 为速度系数与准备帧数。 |
| 独立 Sonic STOP actor | `policy[399]` 含 7 组角速度、重力投影、关节位置与速度，加最近 3 组动作。`command_short[240]` 含偏移 `[-8,-4,-2,0,1,2,3,4]` 的 8 组参考，每组 3 维位置、6 维姿态、21 维关节角，按字段分组打包。 | `action[21]`，结合对应关节顺序、增益和动作缩放执行。 |
| AMP 1124 | 5 帧 × 72 维观测，含角速度、重力投影、速度命令、关节位置、速度和上一拍动作。STOP 交接使用零速度命令。 | 21 维动作，经 AMP 控制配置接管。 |

Speed10 和专项判别器在 RK3588 NPU 上使用 RKNN FP16。Python worker 显式加载交付的 **RKNN Runtime 2.3.2**，负责状态重建、目标和时序计算。

## 4. 专项判别器

| 项目 | 实现 |
| --- | --- |
| 输入 `[1,663]` | 159 维状态与短参考，加 21×24 维通用轨迹采样。159 维含三帧局部参考（90）、重力投影、陀螺仪和关节位置/速度（48）、动力学状态（15）、双足净空（2）、参考时长、准备边界时刻与左右支撑标志（4）。每个轨迹点含局部根位置、6 维姿态、12 个腿关节角、双足净空和水平足距。 |
| 输出 | `special_logit` 决定是否调用已有专项，`benefit_logit` 记录辅助收益估计。专项概率 **≥0.05** 时调用原专项入口，具体生成仍须满足专项的姿态与阶段条件。 |
| 范围 | 仅在下表 12 个动作 ID 的规划请求中启用。动作 ID 与帧号由外层用于范围、帧规则和起身段定位。神经网络接收的是状态和通用参考。 |
| 模式 | `L0_STOP_SELECTIVE_REPAIR=active` 为默认。 `shadow` 计算并记录选路但执行原交付规则，`off` 直接执行原交付规则。初始化、推理或数值异常时也使用原交付规则。 |

| 动作 ID | 对应专项 |
| --- | --- |
| `L0_Approve_19_x2`、`L0_Thanks_20`、`L0_Excuse_7`、`L0_bow_3` | 从当前姿态续接原动作起身段，约束左支撑脚，命中时用 73983。Approve 19 x2 平滑右脚落地并在支撑转换前前移质心，Thanks 20 深跪前倾先稳足，Excuse 7 加短准备段，bow 3 调整下肢起身时序。 |
| `L0_sad_1`、`L0_fear_7_A`、`L0_crouch`、`L0_crouch_standup` | 低位先前移并约束着地足，再抬升。适用且未加速的抬升段默认 1.5 倍，Sad 1 为 1.45 倍，Fear 7 A 为 1.8 倍。深蹲用 035000。通用深蹲规则也覆盖其他符合状态条件的动作。 |
| `L0_box_1_A` | 329 帧附近符合后退动量和前向收脚条件时用连续回正，511 帧附近符合观测、支撑和目标条件时先制动稳住左脚再收右脚。54–58、218 帧附近有对应预览保护。制动、大倾角连续回正也可随通用参考生效。 |
| `L0_yoga_X` | 低速宽侧站（如第 465 帧附近）直接播放，带准备边界的路径使用瑜伽放行参数。 |
| `L0_caipanwu_A` | 第 138 帧按实测状态续接摆动，第 140–145 帧可加快低位落脚。第 97–105、135–136、140–145、188–190、554–556 帧的预览冻结由 C++ 处理。 |
| `L0_billiejean_D` | 第 127–129、230–233 帧及符合高踢条件的起点可冻结未来参考，符合条件的已离地摆脚可用快速落脚。 |

判别器选中专项时，由同一个规划入口生成修正轨迹。预览冻结在异步规划前由 C++ 判断，抬脚放行及异常退出在播放阶段执行。按实测状态触发的通用前倾保护也可用于专项范围外的动作。

## 5. 源码与资产索引

路径相对于解压后的 `stop_workspace/`。表中 `C` 为 `src/l0_ros2_deploy_v2/legged_controllers`，`D` 为同级 `legged_deploy`，`P` 为 `D/policy/l0_v5`，`S` 为 `P/stop_speed15_fp16`。

| 文件或目录 | 说明 |
| --- | --- |
| `C/src/JoystickInput.cpp`、`C/src/LeggedControllerRosIo.cpp` | 解码 LT＋左，提交当前动作软停止。 |
| `src/l0_ros2_deploy_v2/robot_interfaces/srv/ControlWbcMotion.srv`、同包的 `msg/PolicyObservation.msg` | STOP 命令和板端观测消息。 |
| `D/src/rl_controller_wbc.cpp`、`D/include/rl_controller_wbc.h` | WBC 请求处理、Sonic 输入组装、执行与 STOP 状态。 |
| `D/src/rl_controller_wbc_soft_stop.cpp`、`D/include/stop_delivery_specials.h` | 参考接入、抬脚门控、异常退出、tracker 选择与专项预览条件。 |
| `D/src/stop_speed15.cpp`、`D/include/stop_speed15.h`、`D/scripts/stop_speed15_worker.py` | 异步工作进程接口、模型预热、`plan`/`gate` 与全身参考合成。 |
| `D/src/stop_reference_fp16.cpp`、`D/include/stop_reference_fp16.h` | Speed10 共用的参考数据结构、校验、限位与插帧。 |
| `S/baseline/`、`S/enhanced/` | 两组 `endpoints.rknn`、`motion.rknn`、归一化数据、增强 `abi.json` 和三个调速模型。 |
| `S/enhanced/scripts/upright_stop/` | 生产 worker 加载的 Python。 `stop_board_inputs.py` 管输入和目标，`stop_dynamic_host.py` 管状态估计和门控，`stop_sole_geometry.py` 管足底几何，`dynamic_stop_rknn.py` 管模型调用与路线。 |
| 同一 Python 目录下的 `fast_stop_timing.py`、`kneeling_source.py`、`motion_recovery.py`、`rise_balance.py` | 调速、原动作起身续接、支撑固定及起身移重。 `D/scripts/speed10/` 留存基础脚本源码。 |
| `S/selective_repair/selector.rknn`、同目录 `threshold.json`；生产 Python 目录下的 `stop_repair_features.py`、`stop_repair_policy.py` | 判别器权重、阈值、特征和调用逻辑。 |
| `S/enhanced/original-rises.npz`、同目录 `braking-profile-sonic035000.npz` 与 `data/upright_interpolation_v1/amp1124_stand.json` | 下跪参考、Box 制动移重标定和 AMP 站姿。 |
| `P/stop_tracker_sonic800_035000/`、`P/stop_tracker_sonic800_73983/` | 默认及下跪 STOP 跟踪器、控制配置。 |
| `P/l0_v5_amp_1124/`、`C/src/LeggedControllerWbc.cpp` | AMP 模型与配置、回 AMP 请求与输出交接。 |
| `D/third_party/rknn_runtime/`、`deploy_config/python/` | 随包 RKNN Runtime、板端 Python 运行依赖。 |
| `start.sh`、`console.sh`、`C/launch/sim2real.launch.py`、`C/launch/deployment_config.py` | 启动、控制台、参数解析和播放资产校验。 |
| `deploy_config/wbc-production.example.env`、`STOP-SPEED15-ASSETS.json`、`check_stop_release.py`、`convert_pending_stop_assets.py`（同目录） | 配置样例、模型清单、离线资产检查和按需重转入口。 |

## 6. 集成与验证

1. 在目标 RK3588 工作区解压源码，保留板端运行依赖和策略目录。使用 ROS 2 Humble、Python 3.10 或以上、NumPy、SciPy 和配套 RKNNLite，可用 `L0_STOP_SPEED15_PYTHON` 指定解释器。
2. 安装所需的原动作播放包。以 `deploy_config/wbc-production.example.env` 为模板创建 `deploy_config/wbc-production.env`，通过 `wbc_bundle` 选择播放包，AMP 配置用 `l0_v5_amp_1124`。命令行的优先级高于生效的 .env，其次是启动默认值。
3. 在目标工作区执行资产检查、编译及启动预览。源码版的编译产物引用构建时的策略和 worker 路径，因此换源码工作区后要在新路径编译。随包模型已有 RKNN 产物。

```bash
python3 deploy_config/check_stop_release.py
bash src/l0_ros2_deploy_v2/scripts/quick_build.sh
bash start.sh --dry-run
# 或显式选择对应的已安装动作包
bash start.sh --dry-run wbc_lora_bundle:=wbc_base_sonic800_73983_20261124
bash start.sh --dry-run wbc_lora_bundle:=wbc_base_soft_smresumeppo_20261120
```

4. 实机启动先在 `zy_workspace/l0_deploy_v2_ws` 的 HPM 工作区执行 `source install/setup.bash` 和 `ros2 launch hpm_system hpm_system.launch.py`。确认反馈就绪后，在 STOP 工作区启动 `bash start.sh` 与 `bash console.sh`。已编译提测包可直接用随包 `start_hpm.sh`、`start.sh --bundle sonic73983` 或 `start.sh --bundle softppo`、`console.sh`。

| 日志 | 核对项 |
| --- | --- |
| `LT+D-pad left queued soft STOP`、`Soft STOP request=... reference=...` | 当前动作收到按停，`reference=` 为实际停帧。 |
| `Soft STOP accepted ... path=... speed=... gate=... tracker=Sonic800 ...` | 参考成功接入，查看实际分支、加速、边界和跟踪器。 |
| `Soft STOP swing gate released` | 抬脚边界已按实测放行。 |
| `requesting a fresh zero-command AMP result`、`Soft STOP transferred to AMP` | 分别表示已请求新鲜零速度 AMP 输出、已完成控制源交接。 |
| `continuing original WBC motion until completion` | 参考接入失败，恢复原动作播放至完成。 |

1204 专项合并版有 **545 组本地闭环对照**。当时板端 STOP 工作区与提测包各完成 **97 组离线对照**，最慢分别为 **165.35 ms** 与 **159.19 ms**。12 月 7 日移除 v2000 后的源码交付完成文件差异与必需资产的静态核对，部署该源码需重新编译。
