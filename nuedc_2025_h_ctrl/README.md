# 2025 电赛 H 题 9×7 航线规划与 PX4 Offboard 控制模块

本目录包含 2025 年全国大学生电子设计竞赛 H 题《野生动物巡查系统》的完整软件控制与 PX4 SITL + Gazebo Jetty 启动脚本：

* `grid_model.py`：9×7 栅格坐标系（`A1B1..A9B7`）、Gazebo ENU 与 PX4 Local NED 坐标变换（原点对齐起飞区 `A9B1` 中心）、3 格连续矩形禁飞区校验及线段碰撞检测。
* `planner.py`：动态禁飞区全覆盖最短航线规划器（多策略 Warnsdorff + 蛇形遍历 + BFS 桥接），自动选择无禁飞区冲突的 $45^\circ$ 降落准备点并生成 $45^\circ$ 直线斜降轨迹（校验巡航高度在 `1.10..1.30m` 且 `landing_steps >= 2`）。
* `offboard_px4.py`：基于 `pymavlink`（`udpin:127.0.0.1:14540`）的 PX4 SITL Offboard 任务执行器：
  * 固定目标飞控 `sys/comp` 过滤与遥测新鲜度检查、1Hz GCS 心跳保活、落地静止估计器稳态锚定；
  * 先切 OFFBOARD 确认后再 ARM，单次平滑起飞到 `1.20m`；
  * 实时监控 60 格巡航高度偏差（$\le \pm 10\text{cm}$）、禁飞区侵入、300s 时限，绝不静默跳过超时航点；
  * 按场景坐标执行动物激光悬停瞄准并回正格心（当前阶段为场景真值 Hook，后续对接下视相机 YOLO 实检与实体激光/LED 驱动）；
  * 执行 $45^\circ$ 直线斜降，通过新鲜 `EXTENDED_SYS_STATE=ON_GROUND` 与正常上锁心跳确认接地，并实测俯角与 `A9B1` 落点偏差。
* `launch_sim.sh`：一键拉起 Gazebo Jetty（加载 `sim/worlds/nuedc_2025_h.sdf` 1:1 场地）+ PX4 SITL（`gz_x500_mono_cam_down` 生成在 `A9B1` 中心）。
* `test_planner.py`：穷举全部 92 种合法 3 格禁飞区 + Mock PX4 控制器安全边界回归测试。

## 快速运行

```bash
# 1. 运行全部单元测试（92 种禁飞区穷举 + 控制器异常/接地安全测试）
/home/zzm/.venvs/px4-sim/bin/python nuedc_2025_h_ctrl/test_planner.py

# 2. 启动 Gazebo Jetty GUI + PX4 SITL（终端 1）
./nuedc_2025_h_ctrl/launch_sim.sh

# 3. 执行完整 60 格巡查 + 动物激光瞄准 + 45° 斜降任务（终端 2）
/home/zzm/.venvs/px4-sim/bin/python nuedc_2025_h_ctrl/offboard_px4.py \
  --scenario sim/config/default_scenario.json \
  --cruise-speed 1.0 --landing-speed 0.4 --laser-dwell 0.6 \
  --report-out nuedc_2025_h_ctrl/last_flight_report.json

# 4. 切换自定义禁飞区时，先同步重生成贴图与场景 JSON 再起飞
python3 sim/scripts/generate_map_texture.py --nfz A2B5 A3B5 A4B5
```
