# L0 STOP Decoder 10 cm 以上回收加速版 · RK3588 FP16 板端联调

本包使用冻结的 10,000 步原版和增量训练 900 步的太极增强适配器。每组各有 `endpoints.rknn` 和 `motion.rknn`。Box 511 用同一增强模型推理，在观测、足位和 AMP 目标均匹配时混合主动制动与移重的前段，摆腿后段由 Decoder 生成。AMP 目标按支撑脚落点和航向计算，允许骨盆水平移动。已悬空且需快速横向收脚时，新增的 `enhanced/airborne-timing.rknn` 使用同拍观测计算回收段速度系数。主 Decoder 与 AMP 终点保持原样，上身沿用原时序。路径 `airborne_fast` 已经在摆腿中，使用正常参考播放器。至少 10 cm 的非交叉直接回收启用 1.2–3.0 倍时序。至少 15 cm 且能匹配已校准样本时，使用 `wide-timing.rknn` 的速度。其余起点按参考中 10–90% 收脚时长选速度。时序压缩保留骨盆和腿的起止点、准备边界与上身时钟。瑜伽 465 使用 3.0 倍，保持原播放器。部署工作区按已加载的 WBC actor 选择 035000 适配。执行 `L0_box_1_A` 并且实测状态吻合时，走 `sonic035000_braking`。用现有播放门控与 AMP 交接。

## 板端离线核对

1. 在 RK3588 上解压并保留目录结构。使用板卡已经安装并与 NPU 驱动配套的 RKNNLite，Python 环境还需要 NumPy 和 SciPy。
2. 在解压目录执行下面的推理测试。不需要启动 ROS 或动作控制。脚本运行太极 60、Box 329、Box 511、瑜伽 465、瑜伽 473、下跪 98、Excited 7 和两个 Say No 2 这九个保存的观测包，核对自动选路、阶段索引、输出和重复运行结果，并报告本机 p50、p95、p99 与最大延时。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 check_dynamic_stop_board.py --repeats 100
```

## 接入现有 WBC 与 AMP

- **入口和观测**  
  在控制线程之外初始化 `RK3588DynamicStop(baseline, enhanced)`。调用 `predict(command, imu_wxyz, gyroscope, joints, dq, enable_candidate=True)`。所有数据应来自同一 50 Hz 停止拍。 `command` 是 28 维当前 WBC 参考，按骨盆位置 XYZ（m）、四元数 WXYZ、21 个 WBC 顺序的绝对关节角（rad）排列。其余输入取 `PolicyObservation` 的 IMU WXYZ、机体系陀螺仪（rad/s）、绝对关节角（rad）和关节速度（rad/s）。如果从 `captureFrame` 的关节历史取值，先加回该动作的默认关节角。不得直接把减过默认角的历史作为绝对角。包内 AMP 文件列出了 WBC 关节顺序。模型使用由 IMU 和编码器估计的速度、接触和置信度；经过标定和同拍同步的足底力可独立交给播放门控。复验使用估计路径。
- **参考帧与门控**  
  `predict` 返回单独的 `start[28]` 和随后每拍的 `lower[N,21]`。后者是骨盆 XYZ、旋转矩阵的前两行和 12 个绝对腿关节角。沿用现有上身制动与回正合成，把它还原为 50 Hz 全身参考。用 `PlannedStop.playback(full_reference, executed_history)` 建立门控播放器，历史按最早到最新排序，包含已播放的参考，至少 8 拍。给 Sonic 提供偏移 `[-8,-4,-2,0,1,2,3,4]`。没有阶段索引时继续走原播放器。增强路径到达准备边界后，前瞻限制在边界。每拍根据新观测调用 `board_observation(..., support=planned.support)`，用 `planned.swing_ready(obs, full_reference[boundary])` 检查条件，并在该拍控制生效后更新播放时钟。正常增强是 0.14 m/s 和连续三拍，制动移重路径是 0.30 m/s 和一拍，两条都保留接触和支撑条件。最大独立准备等待为 0.32 s。
- **计划时限和 AMP 接管**  
  用 `fresh_stop_packet` 检查停止请求与新计划的时间戳，并同时遵守控制器的参考接入时限。当前控制器是 20 ms 控制拍，仿真 STOP 接口还有次拍接入检查。保留原 WBC 参考，遇到计划过期、无效或未及时返回时用现有恢复路径。正常结束、门控等待超时和监测到失稳都要交给现有 AMP 接管流程。使用最后有效 WBC 命令 seed AMP 历史，等待同一 `handoff_id` 的有效命令，再执行现有 WBC→AMP 插值。交接期间继续发布有效命令，记录接管原因与 AMP 后续状态。
- **现有 C++ 接口**  
  `rl_controller_wbc.cpp` 已能读到带时间戳的 IMU 和编码器，并维护 Sonic 状态历史，`makeCommandInput` 已使用上述 8 个参考偏移。现有 Decoder STOP 调用在 `USE_WBC_OPENVINO` 的仿真分支。真机 RKNN 路径需要把 STOP 工作线程返回的 `start/lower/stages/support/path` 接入 WBC 参考选择与上述接管流程。这个包默认 `enable_candidate=False`，安装后可先以原版方式运行。当前文件已通过 x86_64 模拟器接口核对，板上 NPU 延时和真实控制路径需完成离线自检与实机验收。

035000 单独离线核对命令为 `python3 check_dynamic_stop_board.py --sonic035000 --repeats 10`。
