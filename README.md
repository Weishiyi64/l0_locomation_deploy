# L0 V5 软停止工作区

这份源码整理自 2026 年 12 月 3 日真机使用的 STOP 工作区。默认回正模型为 **Speed10 RKNN FP16**，STOP 参考统一由 **Sonic800 035000** 跟踪，随后交给 **AMP 1124**。Sonic800 73983 和 Soft SMresumePPO 分别负责所选策略包的原动作播放。

上游版本为 `l0_v5-stop-workspace-20261127` 的 `67869ea6c9bb2270eaff349d9f744e7b72d47efa`。

## 手柄与控制流程

1. 动作播放中按 **LT＋方向键左**，向当前动作提交软停止。规划期间由原动作的 WBC 保持控制。对部分正在快速前倾、踢腿和横向移重的起点，暂时固定未来参考帧，保留此前的动作和观测历史。
2. Speed10 用动作当前帧及前后各一帧、IMU 姿态和角速度、21 个关节的位置和速度构造回正条件。足底运动学估计支撑、接触和骨盆速度。板端输入省略未经标定的足底载荷。
3. 一般从 AMP 1124 标准站姿构造终点。单步回收的终点按支撑脚方向和位置对齐，因此允许骨盆水平平移。模型先经 `endpoints.rknn` 编码两端点、输出时序和运动条件，再经 `motion.rknn` 生成下肢回正参考。上身由工作进程按起点状态减速并回到站姿。
4. 参考接入时切至独立的 **Sonic800 035000**。切换复用历史，检查关节顺序、增益、默认关节角和动作缩放兼容性。控制接口为 50 Hz，035000 actor 接收 399 维观测、240 维参考条件，输出 21 维关节动作。
5. 规划有效且需要准备阶段时，先走制动或移重段，到抬脚边界后依据实测状态放行。普通增强门控为水平速度 **0.14 m/s**、连续 **3 个有效控制拍**。匹配的 Box 511 专项和需要门控的瑜伽路径用 **0.30 m/s**、**1 拍**。通常等待 **0.32 秒**，符合长移重或机身平稳条件时最多 **0.48 秒**。门控位于回正播放阶段。
6. STOP 参考播放到末帧、抬脚等待超时、门控观测异常、进入 STOP 后超过 8 秒或姿态超出软停止包络，都会请求 **AMP 1124** 的新鲜零速度命令，并走原有约 **0.35 秒**交接。Decoder 初始化失败、规划失败或超时发生在参考接入前时，由原 WBC 正常播完当前动作再交 AMP。Speed10 的工作进程应答预算为 **180 ms**，控制器规划窗口为 **220 ms**。独立硬件急停和电机保护仍按底层保护工作。

切换播放包会改变按停前的实际姿态、速度和载荷分布。同一动作同一帧因此可能命中不同回正分支。终点计算、选路、抬脚门控、STOP 跟踪 actor 和 AMP 交接均由共享 STOP 层执行。

## 单独调整过的动作与通用规则

| 动作或起点 | 实际启用条件与处理 |
| --- | --- |
| Box 1 第 218 帧附近 | 直立并发生特定范围的横向移重时，冻结旧动作的未来参考预览，避免原动作在规划期间继续拉走支撑脚。 |
| Box 1 第 329 帧附近 | 有向后动量且待收脚需要明显向前移动时，走连续回正，避免在制动尚未完成时暂停。 |
| Box 1 第 511 帧附近 | 观测到的支撑侧、起始姿态和 AMP 目标与标定匹配时，启用 035000 制动移重参考，再收脚。其他起点按共享规则选路。 |
| 瑜伽第 465 帧附近 | 静缓的宽侧站姿可保留原参考直接播放，跳过抬脚等待。需要门控的瑜伽参考用放宽的速度和拍数。 |
| Billie Jean 第 596–597 帧附近 | 单腿高抬且进入快速落脚时冻结旧参考预览，已离地的摆脚可用快速落地时序。 |
| Angry New 1 第 71–72 帧附近 | 快速向前俯身并下降时冻结旧动作参考的未来帧。规则按实测状态判断，也可作用于其他动作。 |
| Approve、Thanks、Excuse 等下跪或下蹲 | 深屈膝下降和快速起身使用连续参考，避免在起落途中等待。满足深跪和低速支撑条件时修正起身段骨盆前倾，保持支撑足位置及 AMP 终点。 |
| 大步距单步和已离地回收 | 直接回收时序从 **10 cm** 的适用位移开始评估。常规加速约 **1.2–3 倍**，保留起落和减速。已悬空快速落脚及蹲起恢复使用各自的时序条件。 |

帧号便于定位当时的复验起点。动作专项由动作 ID 加实测姿态判断，其他多数分支按姿态、速度和几何条件判断。

## 模型与资产

策略根目录为 `src/l0_ros2_deploy_v2/legged_deploy/policy/l0_v5/`。GitHub 提供源码和[板端资产校验表](deploy_config/STOP-SPEED15-ASSETS.json)。本地交付压缩包带模型权重、动作参考、转换元数据和板端运行依赖。

| 目录 | 功能 |
| --- | --- |
| `wbc_base_sonic800_73983_20261124/` | Sonic800 73983 原动作 WBC，14 个娱乐和困难全身动作。 |
| `wbc_base_soft_smresumeppo_20261120/` | Soft SMresumePPO 原动作 WBC，226 个情绪和飞书交付动作。 |
| `stop_tracker_sonic800_035000/` | 独立 STOP 跟踪 actor，包含 RKNN、源 ONNX、关节和控制配置以及校验。所有 STOP 能力均保留在 Speed10 及这套 tracker 中。 |
| `stop_speed15_fp16/` | 保留原目录名的默认 Speed10。含基础和增强 FP16 decoder、归一化、快速收脚时序、制动移重标定、站姿标定和离线样例。 |
| `stop_decoder_fp16/` | 可显式选择的 v2000 FP16 旧模型和站姿标定。参考仍由独立的 035000 跟踪。 |
| `l0_v5_amp_1124/` | 回正完成后的 AMP 1124 actor、关节与手柄配置。 |

[STOP 控制与交接](src/l0_ros2_deploy_v2/legged_deploy/src/rl_controller_wbc_soft_stop.cpp) · [RKNN 工作进程](src/l0_ros2_deploy_v2/legged_deploy/scripts/stop_speed15_worker.py) · [Speed10 Python 源码](src/l0_ros2_deploy_v2/legged_deploy/scripts/speed10/) · [启动配置](deploy_config/wbc-production.example.env)

Speed10 Python 源码目录是板端资产内对应脚本的逐字节镜像。生产 worker 从策略目录加载脚本、足底几何及模型。更新 Python 逻辑时一并更新资产目录和校验清单。[校验脚本](deploy_config/check_stop_release.py)

## RK3588 准备和离线检查

建议将本地交付包解压到新的目录，例如 `/userdata/forlinx/stop_workspace`。保留设备对应的 HPM 配置，检查 ODIN aarch64 SDK 及相对符号链接。工作区需要 ROS 2 Humble，Speed10 worker 需要 Python 3.10 及以上、NumPy、SciPy 和板端 RKNNLite。worker 会将 RKNNLite 的实际 runtime 显式定位到工作区内的 RKNN 2.3.2。需要指定 Python 时设置 `L0_STOP_SPEED15_PYTHON`。

以下命令校验资产、执行编译和检查两套包的实际启动配置。它们不会启动电机或实机回放。

```bash
python3 deploy_config/check_stop_release.py
bash src/l0_ros2_deploy_v2/scripts/quick_build.sh
bash start.sh --dry-run wbc_lora_bundle:=wbc_base_sonic800_73983_20261124
bash start.sh --dry-run wbc_lora_bundle:=wbc_base_soft_smresumeppo_20261120
bash start.sh --dry-run stop_decoder:=v2000
```

长期选择策略包时，把 `deploy_config/wbc-production.example.env` 复制为 **`deploy_config/wbc-production.env`**，修改新文件里的 `wbc_bundle`。参数优先级为 **命令行 → 生效的 .env → 启动默认值**。默认配置为 Speed10（启动参数名保留为 `speed15`）、Sonic800 73983 与 AMP 1124。确认配置后实机入口为 `bash start.sh`。交付资产的 RKNN 已生成。[按需重转入口](deploy_config/convert_pending_stop_assets.py)
