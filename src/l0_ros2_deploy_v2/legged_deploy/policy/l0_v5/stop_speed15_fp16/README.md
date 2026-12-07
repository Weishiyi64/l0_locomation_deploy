# L0 STOP · RK3588 FP16 联调包

版本 `stop-speed10-20261202-box035000`。包括实测门控、Box 511 制动移重、已悬空收脚加速，以及 10 cm 以上回收加速。请完整解压，两个 `endpoints.rknn` 和两个 `motion.rknn` 分别属于原版和增强版。

| 文件 | 用途 |
|---|---|
| `baseline/endpoints.rknn`、`baseline/motion.rknn` | 10,000 步原版 STOP。预测回正时长并生成下身参考 |
| `enhanced/endpoints.rknn`、`enhanced/motion.rknn` | 状态条件增强 STOP。预测回正时长、阶段和下身参考 |
| `enhanced/airborne-timing.rknn` | 摆脚已悬空时，根据瞬时运动和足位计算收脚速度 |
| `enhanced/wide-timing.rknn` | 15 cm 以上的已匹配动作提供加速倍数。主机对至少 10 cm 的直接收脚提供 1.2–3.0 倍时序 |
| `enhanced/braking-profile.npz` | Box 511 同类初态的制动移重参考，与增强 Decoder 输出混合 |
| `enhanced/scripts/upright_stop/dynamic_stop_rknn.py` | 板端推理入口、分支选择和阶段索引 |
| `enhanced/scripts/upright_stop/stop_dynamic_host.py` | 观测计算、抬脚门控、参考时钟和时间戳检查 |
| `enhanced/abi.json`、`release-manifest.json` | 输入输出契约、分支配置和模型索引 |
| `check_dynamic_stop_board.py`、`sensor-fixtures.npz` | 12 个停止观测的离线自检，可选择 035000 |

## 播放与切换

| 路径 | 播放方式 |
|---|---|
| 原版旁路 | 按原参考播放 |
| 普通增强 | 抬脚前检查实测支撑，水平速度低于 0.14 m/s 且连续三拍满足条件 |
| 制动移重 | 先播放制动移重段，水平速度低于 0.30 m/s 且一拍满足条件 |
| 已悬空加速 | 直接播放调整后的参考 |
| 直接收脚加速 | 压缩收脚段，依据原路径决定是否门控 |

有门控的参考最多等待 0.32 s。正常结束、超时或失稳均由现有 WBC 控制器交接给 AMP。具体接入步骤见 [DEPLOY.md](DEPLOY.md)。

## 离线自检

在 RK3588 使用与驱动配套的 RKNNLite、NumPy 和 SciPy，在解压后的目录运行：

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 check_dynamic_stop_board.py --repeats 100
```

脚本只执行推理和核对，输出选路、阶段、加速倍数和推理延时。库默认 `enable_candidate=False`。联调时，用同拍 IMU 和编码器输入并显式打开增强，按说明把输出接入 C++ 控制器的既有 WBC 与 AMP 交接路径。

PC FP16 模拟器和 Sonic 全量评估结果见 [REPLAY-SUMMARY.md](REPLAY-SUMMARY.md)。实板 NPU 延时及控制器接入验收仍待完成。

当部署工作区加载 Sonic800 035000，且正在执行 `L0_box_1_A` 时，STOP 可以按实测起点和 AMP 目标选择 `enhanced/braking-profile-sonic035000.npz`。运行 `check_dynamic_stop_board.py --sonic035000` 可核对 `sonic035000_braking` 路径。
