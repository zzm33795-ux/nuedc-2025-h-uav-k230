# 2025 全国大学生电子设计竞赛 H 题 —— 野生动物巡查系统（5寸 K230 无人机 1:1 仿真 / CAD / 视觉飞控全套工程）

本项目围绕 **2025 年电赛 H 题《野生动物巡查系统》** 构建了一套从 **BOM 选型 → 1:1 真实物理/外观 Gazebo 仿真 → 参数化 B-Rep 工业 CAD 与拓竹 A1 3D 打印件 → 无 GPS 光流/ToF 自主巡航 + YOLO26n 实时识别与边界线纠偏** 的完整工程。

<p align="center">
  <img src="docs/renders/uav_faithful_iso.png" width="48%" alt="5-inch K230 UAV 3/4 View" />
  <img src="docs/renders/uav_faithful_k230_closeup.png" width="48%" alt="Lushan-Pi K230 / GC2093 / MTF-02P Underside Closeup" />
</p>

## 仓库目录结构

```text
.
├── cad/uav_5inch_k230/            # 1:1 参数化 FreeCAD (.FCStd) / AP214 (.step) / 拓竹 A1 可打印 STL&STEP
│   └── printable_bambu_a1/        # 桨保、起落架夹座、TPU 脚垫、K230+GC2093+MTF-02P+激光集成托架
├── sim/                           # Gazebo Jetty (Ogre2 PBR) 1:1 整机与 2025 H 题场地仿真
│   ├── models/uav_5inch_k230/     # 0.950 kg QAV250 + 庐山派 K230 + GC2093 + MTF-02P + MicoAir743 模型
│   ├── models/nuedc_2025_h_map/   # 9×7 赛题地图（4.5m×3.5m，含 1.8cm 黑边线、坐标标注、动物贴纸）
│   ├── worlds/                    # 竞赛仿真世界（室内微风、上海磁偏角、真实镜头畸变与噪声）
│   └── scripts/                   # 地图贴图、机身网格与 PBR 纹理生成脚本
├── nuedc_2025_h_ctrl/             # PX4 SITL Offboard 飞控、航线规划与 YOLO26n 视觉感知
│   ├── grid_model.py              # 9×7 栅格坐标系与禁飞区碰撞检测
│   ├── planner.py                 # 动态禁飞区全覆盖最短航线 + 45° 斜降规划器
│   ├── vision_k230.py             # GC2093 去畸变 + YOLO26n 识别 + 1.8cm 黑边线检测 + A9B1 红圈锁点 + 激光点检测
│   ├── yolo_infer_worker.py       # GPU 常驻 YOLO26n 推理子进程
│   ├── train_yolo26n.py           # 合成下视数据集生成 + YOLO26n 训练 + ONNX 导出
│   ├── offboard_px4.py            # MAVLink Offboard 全流程任务执行器（含起飞锁航向、边界线消漂、A9B1 锁降）
│   ├── launch_sim.sh              # 一键拉起 Gazebo Jetty + PX4 SITL + ros_gz_bridge + 视觉节点
│   ├── test_planner.py            # 92 种合法禁飞区穷举 + 控制器安全边界回归测试
│   └── models/                    # 已训练 YOLO26n 权重（yolo26n_wildlife.pt / yolo26n_wildlife.onnx）
├── docs/                          # 复刻方案、BOM 清单与 Ogre2 渲染图
│   ├── 2025-H-replication-plan.md # 2025 H 题完整软硬件复刻方案
│   ├── 5inch-k230-f407-bom.md     # 5 寸 K230 + STM32F407 地面站系统架构与选型
│   ├── taobao-verified-bom.md     # 淘宝实查含价采购清单
│   └── renders/                   # Gazebo Jetty Ogre2 实渲图
└── nuedc-uav-problems/            # 2017–2026 全国电赛无人机类历年赛题原件
```

## 硬件配置（1:1 对应 BOM）

| 模块 | 型号 / 规格 |
| --- | --- |
| 机架 | QAV250 250mm 经典 H 型碳纤维机架（3mm 下板 / 1.5mm 上板 / 35mm 铝柱） |
| 飞控电调 | MicoAir H743v2 AIO（36×36mm，PX4 固件） |
| 动力系统 | 2207 1950KV 无刷电机 ×4 + 5040 5 寸桨 + 4S 2200mAh LiPo（整机 0.950 kg，悬停油门 ~49.7%） |
| 无 GPS 定位 | 微空 MTF-02P 光流 + ToF 测距模块（21.6×16mm 裸板） |
| 机载视觉 | 立创·庐山派 K230-CanMV（70×45mm 黑板，40Pin 排针 + 散热鳍片）+ GC2093 下视相机（FPC 排线） |
| 激光 / 通信 | 5V 650nm 可调焦红点激光（相对机身中心 `-20mm, 0`）+ E22 LoRa + FS-iA6B 接收机 |
| 3D 打印结构件 | 拓竹 Bambu Lab A1（256×256mm 热床）可直接打印的全包桨保、斜撑起落架夹座、TPU 脚垫、传感器托架 |

详见 [docs/taobao-verified-bom.md](docs/taobao-verified-bom.md) 与 [cad/uav_5inch_k230/README.md](cad/uav_5inch_k230/README.md)。

## 仿真与测试实测表现（无 GPS 光流 + ToF + YOLO26n）

- **单元测试**：`nuedc_2025_h_ctrl/test_planner.py` 11/11 通过（穷举 92 种 3 格禁飞区 + 视觉纠偏/禁飞区保护测试）
- **YOLO26n 识别模型**：验证集 `P=0.997, R=1.000, mAP50=1.000, mAP50-95=0.945`，RTX 5060 推理 `~2.2 ms/帧`，已导出 `opset 17` ONNX 供 K230 `nncase` 编译 `.kmodel`
- **60 格全自主巡查实测**（`nuedc_2025_h_ctrl/last_flight_report.json`）：
  - 全程用时 **251.04 s**（≤ 300 s）
  - 巡航高度最大偏差 **4.4 cm**（≤ 10 cm），**0 次禁飞区越界**
  - 45° 斜降实测俯角 **46.19°**（45° ± 5°）
  - 起飞东边界线航向锁角消除磁偏角至 `±0.1°~0.2°`，最终 `A9B1` 真值落点偏差 **11.8 cm**（落入 21 cm 半径红圈内）
  - 树影/坐标字母 **0 误报**

## 快速上手

```bash
# 1. 运行航线与控制单元测试
python3 nuedc_2025_h_ctrl/test_planner.py

# 2. 启动 Gazebo Jetty + PX4 SITL + ROS 2 视觉节点（详见 nuedc_2025_h_ctrl/launch_sim.sh）
./nuedc_2025_h_ctrl/launch_sim.sh

# 3. 执行 60 格全自主无 GPS 视觉巡查任务
python3 nuedc_2025_h_ctrl/offboard_px4.py \
  --scenario sim/config/default_scenario.json \
  --vision-file /tmp/k230_vision.json \
  --use-vision-detect \
  --report-out nuedc_2025_h_ctrl/last_flight_report.json
```

CAD 装配体可直接在 **FreeCAD 26.3+** 中打开 [cad/uav_5inch_k230/uav_5inch_k230_assembly.FCStd](cad/uav_5inch_k230/uav_5inch_k230_assembly.FCStd)，或将 [cad/uav_5inch_k230/uav_5inch_k230_assembly.step](cad/uav_5inch_k230/uav_5inch_k230_assembly.step) 导入 SolidWorks / Onshape 查看与编辑。
