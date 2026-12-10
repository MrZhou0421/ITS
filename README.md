# ITS · Indoor Drone Delivery

**基于飞行轨迹的室内多站无人机节能配送调度**  
*Energy-Aware Scheduling for Indoor Multi-Stop Drone Delivery Using Planned Flight Trajectories*

在多层室内环境中，投递点之间的直线距离无法反映绕障和跨楼层所需的飞行，同一航段的能耗也会随飞行时携带的包裹重量而变化。本研究先优化点到点飞行轨迹，再将轨迹转换为与剩余载荷相关的航段能耗，供调度器选择包裹分组和投递顺序，以降低完成全部投递和返航所需的总飞行能耗。

## 方法

1. **点到点轨迹优化。** 在 EGO-Planner 的 B 样条路径优化中加入转弯惩罚，再以动态规划在速度和加速度约束下分配沿程速度，比较各可行速度方案的整段估计能耗。
2. **航段能耗预计算。** 基于 Alyassi 等人的模型形式，用飞行日志标定载荷和运动状态相关的功率。对每条规划轨迹，离线计算从起点到终点的能耗函数。调度时，只需按当前剩余载荷查询该航段的估计能耗。
3. **多站配送调度。** 根据各航段的能耗代价选择包裹分组和访问顺序。每次投递后更新剩余载荷，并将空载返航能耗计入单架次能量预算。

## 论文实验

- **离线航段能耗估计。** 在五层室内地图的 18 条航线上，离线估计值与软件在环仿真（SITL）参考值的 Spearman 秩相关系数为 **0.99**，直接比较的平均绝对百分比误差（MAPE）为 **13.6%**。
- **整单配送能耗。** 在单架次预算为 55 kJ 的 428 个共同可行回放算例中，按规划轨迹的航段能耗调度，经统一叶素动量理论（BEMT）模型评估，平均整单能耗从直线距离基线的 **177.32 kJ** 降至 **132.66 kJ**，降幅为 **25.18%**。在这组算例中，用沿规划轨迹计算的飞行时间与载荷相关功率构成的简化代价，也得到了相同的整单平均能耗（精确到 0.01 kJ）。
- **点到点实飞。** 论文按空载和 310 g 载荷分别比较所提轨迹规划器与 EGO-Planner 的室内往返飞行电池能耗。

## 仓库内容

| 路径 | 内容 |
| --- | --- |
| [`planner/`](planner/) | 基于 ROS/Catkin 的点到点轨迹规划代码 |
| [`planner/bspline_opt/src/bspline_optimizer.cpp`](planner/bspline_opt/src/bspline_optimizer.cpp) | B 样条路径优化及转弯惩罚 |
| [`planner/plan_manage/src/dp_time_allocator.cpp`](planner/plan_manage/src/dp_time_allocator.cpp) | 动态规划速度分配 |
| [标定飞行日志](#标定飞行日志) | 35 份 PX4 ULog（`.ulg`）日志，覆盖悬停、水平飞行和升降 |
| [`supplementary/`](supplementary/) | 硬件规格、样本筛选、功耗模型标定、公开实验数据及脚本 |
| [`MANIFEST.tsv`](MANIFEST.tsv) | 文件清单及 SHA-256 校验值 |

论文第 4 节和 4.1 节的实验与标定细节见[实验资料说明](supplementary/README.md)。

## 标定飞行日志

| 飞行类型 | 日志数 | 下载 |
| --- | ---: | --- |
| 悬停 | 6 | [压缩包](calibration-hover.zip) |
| 水平飞行 | 23 | [第 1 包](calibration-horizontal-1.zip) · [第 2 包](calibration-horizontal-2.zip) · [第 3 包](calibration-horizontal-3.zip) |
| 升降 | 6 | [压缩包](calibration-vertical.zip) |

压缩包保留原始目录和 `.ulg` 文件，可用 [pyulog](https://github.com/PX4/pyulog) 读取。水平飞行和升降日志用于功耗建模，悬停日志提供补充的飞行记录。

## 仿真与实飞演示

| 仿真演示 | 实飞演示 |
| :---: | :---: |
| [![仿真演示](simulation.gif)](simulation.mov) | [![实飞预览](flight-preview.gif)](flight-demonstration.mp4) |
| [下载仿真视频](simulation.mov) | [下载完整实飞 MP4](https://github.com/MrZhou0421/ITS/raw/refs/heads/main/flight-demonstration.mp4) |

## 引用与许可

引用本研究时，请使用页首所列论文题名。使用轨迹规划代码时，请同时引用上游 [EGO-Planner 论文](https://doi.org/10.1109/LRA.2020.3047728)及其[开源项目](https://github.com/ZJU-FAST-Lab/ego-planner-swarm)。

代码采用 [MIT 许可证](LICENSE)，公开的 `.ulg` 日志采用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。
