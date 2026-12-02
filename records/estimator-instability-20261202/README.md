# FAST-LIVO2 涵洞状态估计失稳专项

2026-12-02，北京时间。冻结前端 `076411d4aae7a640e225b3b59b3da32dc0255d14`，冻结仿真 `44dfc613a4f67071ac4f4e6ed24bdc1c48f525fe`。候选参数只在研发实验中显式开启。配置 [gazebo-standard.yaml](../../configs/study/estimator-instability-20261202/gazebo-standard.yaml) 来自标准档仿真，SHA256 为 `6e50becf1f7f84d37cc67de25e11d4001e63207c538b83a7bae02a3156d3b37d`。

历史正确工况中，146.8 s 的真值支洞轴向速度仍为 +0.086 m/s，P1 已估成 −0.017 m/s。145.5–146.8 s 的视觉更新累计引入 −1.491° 的轴向等效倾角。146.5–146.8 s IMU 传播的轴速变化 −0.0923 m/s，其中 −0.0744 m/s 可由姿态对比力的错误投影解释。后续离开连续定位约束并有错位关键帧写入。

新短程运行 `20261202-220756-554197` 重采同版本标准档和种子 108，连续覆盖初始化与完整支洞。ROS Bag 在本地，使用原始 Livox CustomMsg、IMU 和相机。独立真值仅用于评分。

| 组别 | 倒出轴 RMSE（m） | 倒出轴位移（m） | 倒出匹配覆盖 | 参考支洞双墙分箱 |
| --- | ---: | ---: | ---: | ---: |
| A 完整融合 | 1.201 | −22.355 | 100% | 25/25 |
| B 屏蔽 VIO EKF | 0.055 | −25.286 | 100% | 0/25 |
| C 纯 LIO | 0.067 | −25.223 | 100% | 0/25 |
| P2 视觉门槛 16 | 0.331 | −24.642 | 100% | 25/25 |
| 真值 | — | −25.219 | — | — |

B/C 支洞错放约 9 m。使用与在线一致的已知 IMU 初始化起点 1.520 s 时，A/P2 的倒出轴 RMSE 分别为 19.496/0.031 m。保留仿真点的原始采集时刻使最大赋时改动从 48.29 ms 归零，单项倒出轴 RMSE 为 1.331 m。

真实 corridor05 原始 98 秒小窗有 952 个同戳 LIO 与 952 个同戳 VIO。冻结 P1 在 x86-64 与 ARM64 之间的全窗 VIO 位置差 P95 为 9.10 mm。P2 运动期更新从 241 降至 221，运动 VIO 相对 ARM64 位置差 P95 从 14.48 增至 18.88 mm。固定门槛的放行范围限于诊断候选。

复核发现门控拒绝可能在同层已经接纳步骤后发生。修订版按层回退状态、信息矩阵及有效步，短程倒出轴 RMSE 降至 0.057 m，已知启动 IMU 差异下为 0.023 m。真实运动期有效视觉为 230/241，位置差 P95 16.05 mm。首版 P2 完成联机完整支洞，倒出轴向 RMSE 0.0468 m。代表段主洞完成掉头后，574.4 s 轴误差 4.118 m 触发早停。完整代表段地图 NO-GO。该次联机的候选身份保存在公开精简记录中。

## 复现入口

以 S2 x86-64 ABI 和已经验证的 Humble / Livox / Vikit / Sophus 环境编译。依赖环境生效后，进入已编译的工作目录。

```bash
export FAST_LIVO2_OFFLINE_START_STAMP=1.500
export FAST_LIVO2_OFFLINE_UNPACED=1
bash tools/replay_estimator_study.sh A "$baseline_elf" "$config" "$bag" "$out_A"
bash tools/replay_estimator_study.sh B "$baseline_elf" "$config" "$bag" "$out_B"
bash tools/replay_estimator_study.sh C "$baseline_elf" "$config" "$bag" "$out_C"
bash tools/replay_estimator_study.sh candidate "$candidate_elf" "$config" "$bag" "$out_P2"
bash tools/replay_estimator_study.sh native-offsets "$candidate_elf" "$config" "$bag" "$out_timing"
```

`candidate` 默认用 16，有记录的实验可用 `FAST_LIVO2_STUDY_MIN_PATCHES` 改变。复现已知初始化差异时在 A 与 P2 同时设置 `FAST_LIVO2_OFFLINE_IMU_START_STAMP=1.520`。诊断输出含每次 IMU 传播的时间步、先验/后验状态和协方差对角线，以及原有光度/点面信息。采集启动和独立运动评分见仿真研发分支。

- [同输入消融](short-ablation.json)
- [时序和初始化干预](targeted-variants.json)
- [短程地图结构](short-maps.json)
- [按层回退修订](checkpoint-replay.json)
- [代表段联机结果和传播分解](representative-attempt.json)
