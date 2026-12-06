# 2025 电赛 H 题复刻精简采购清单（已有 K230 + STM32F407）

> 路线：**250mm 5 寸全防护四旋翼 + PX4 无 GPS 光流/ToF + K230 视觉与状态机 + STM32F407 7 寸 LoRa 地面站**
> 已有硬件：✅ CanMV K230（机载视觉与主控）、✅ STM32F407 开发板（地面站主控）

---

## 一、 机载无人机本体补齐清单

| # | 部件 | 推荐型号与规格 | 数量 | 参考价 (¥) | 官方产品页 / 淘宝直达检索 |
| :-: | :--- | :--- | :-: | :---: | :--- |
| 1 | **飞控+电调一体板**（推荐） | **微空 MicoAir743v2-AIO-35A / 45A**（H743 飞控+四合一电调合一，原生跑 PX4/APM，省空间省线） | 1 | **520 – 570** | [微空官方商城](https://store.micoair.com/product/micoair743-aio-35a/) · [淘宝搜索](https://s.taobao.com/search?q=MicoAir743+AIO+%E9%A3%9E%E6%8E%A7) |
| 1b | *（备选分体省钱版）* | *MicoAir743-Lite 单飞控（约 ¥330）+ 40A BLHeli_S 四合一电调（约 ¥130）* | *1套* | *460 – 500* | [743-Lite官方页](https://store.micoair.com/product/micoair743-lite/) · [淘宝搜电调](https://s.taobao.com/search?q=40A+%E5%9B%9B%E5%90%88%E4%B8%80%E7%94%B5%E8%B0%83+BLHeli_S) |
| 2 | **光流 + ToF 二合一** | **微空 MTF-02P**（6m ToF 定高 + 光流，直插微空飞控） | 1 | **90 – 110** | [MTF-02P官方页](https://store.micoair.com/product/mtf-02p/) · [官方文档](https://micoair.com/optical_range_sensor_mtf-02p/) · [淘宝搜索](https://s.taobao.com/search?q=%E5%BE%AE%E7%A9%BA+MTF-02P+%E5%85%89%E6%B5%81) |
| 3 | **5 寸双层机架 + 全防护圈** | **QAV250 / 250 轴距碳纤双层机架** + **5 寸全包桨叶保护圈/脚架** | 1 套 | **90 – 160** | [淘宝搜250机架](https://s.taobao.com/search?q=QAV250+%E7%A2%B3%E7%BA%A4%E7%BB%B4%E6%9C%BA%E6%9E%B6+5%E5%AF%B8) · [淘宝搜5寸全防护圈](https://s.taobao.com/search?q=5%E5%AF%B8+%E6%A1%A8%E5%8F%B6%E4%BF%9D%E6%8A%A4%E7%BD%A9+%E5%85%A8%E5%8C%85) |
| 4 | **续航无刷电机** | **2205 / 2207（1800KV–1950KV，4S 低 KV 续航款）** *(避开 2500KV+ 暴力花飞款)* | 4 (+1备) | **150 – 240** | [淘宝搜2207 1950KV](https://s.taobao.com/search?q=%E7%A9%BF%E8%B6%8A%E6%9C%BA+2207+1950KV+%E7%94%B5%E6%9C%BA) |
| 5 | **5 寸效率桨** | **5040 / 5045 两叶桨**（备 5 对防炸桨） | 5 对 | **35 – 55** | [淘宝搜5040两叶桨](https://s.taobao.com/search?q=5040+%E4%B8%A4%E5%8F%B6%E6%A1%A8+5%E5%AF%B8) |
| 6 | **机载任务小件** | 5V/3A 独立 BEC（专供 K230）+ 5V 点状红光激光头×2 + MOS 开关 + 高亮 LED + 减震球 | 1 批 | **55 – 85** | [淘宝搜5V激光头](https://s.taobao.com/search?q=5V+%E7%BA%A2%E5%85%89+%E7%82%B9%E7%8A%B6%E6%BF%80%E5%85%89%E5%A4%B4+%E5%8F%AF%E8%B0%83%E7%84%A6) · [淘宝搜5V 3A BEC](https://s.taobao.com/search?q=%E8%88%AA%E6%A8%A1+UBEC+5V+3A) |

* **机载本体小计**：**¥940 – ¥1,220**（分体 743-Lite 最低约 ¥880）

---

## 二、 遥控、电池与充电器（若实验室能借则为 ¥0）

| # | 部件 | 推荐型号 | 数量 | 参考价 (¥) | 官方产品页 / 淘宝直达检索 |
| :-: | :--- | :--- | :-: | :---: | :--- |
| 7a | **遥控器（经济首选）** | **富斯 FlySky FS-i6X + iA6B 接收机** | 1 套 | **190 – 250** | [富斯官网](https://www.flysky-cn.com/fsi6x) · [淘宝搜索](https://s.taobao.com/search?q=%E5%AF%8C%E6%96%AF+i6X+%E9%81%A5%E6%8E%A7%E5%99%A8+iA6B) |
| 7b | **遥控器（进阶 ELRS）** | **RadioMaster Pocket (ELRS) + ELRS 2.4G 接收机** | 1 套 | **380 – 460** | [RadioMaster官网](https://radiomasterrc.com/products/pocket-radio-controller-m2) · [淘宝搜索](https://s.taobao.com/search?q=RadioMaster+Pocket+ELRS) |
| 8 | **动力锂电池** | **4S 2200mAh 35C–50C（XT60 插头）** | 2 块 | **130 – 220** | [淘宝搜索](https://s.taobao.com/search?q=4S+2200mAh+35C+%E8%88%AA%E6%A8%A1%E7%94%B5%E6%B1%A0+XT60) |
| 9 | **平衡充电器** | **B6AC 80W 平衡充**（自带电源） | 1 台 | **70 – 130** | [淘宝搜索](https://s.taobao.com/search?q=B6AC+80W+%E5%B9%B3%E8%A1%A1%E5%85%85%E7%94%B5%E5%99%A8) |

* **通用航模外设小计**：**¥390 – ¥600**（选富斯 i6X 最低 ¥390）

---

## 三、 嵌入式地面站补齐清单（已有 STM32F407 开发板！）

| # | 部件 | 推荐型号 | 数量 | 参考价 (¥) | 官方资料 / 淘宝直达检索 |
| :-: | :--- | :--- | :-: | :---: | :--- |
| 10 | **7 吋串口屏（合规 $\ge 6$ 吋）** | **淘晶驰 TJC8048X270（7 寸 X2，800×480）** *(2025 省一开源同款)* | 1 块 | **90 – 120** | [淘晶驰官方Wiki](http://wiki.tjc1688.com/) · [淘宝搜索](https://s.taobao.com/search?q=%E6%B7%98%E6%99%B6%E9%A9%B0+TJC8048X270+7%E5%AF%B8) |
| 11 | **433MHz LoRa 串口数传** | **亿佰特 E22-400T22S（SX1268，带天线）** 或 **正点原子 ATK-LORA-01** | 2 只（一对） | **75 – 100** | [亿佰特官网](https://www.ebyte.com/) · [正点原子官网](https://www.alientek.com/) · [淘宝搜E22](https://s.taobao.com/search?q=%E4%BA%BF%E4%BD%B0%E7%89%B9+E22-400T22S) · [淘宝搜ATK-LORA](https://s.taobao.com/search?q=%E6%AD%A3%E7%82%B9%E5%8E%9F%E5%AD%90+ATK-LORA-01) |
| 12 | **矩阵按键 + 线材** | 4×4 机械矩阵按键模块 + 杜邦线 | 1 套 | **15 – 25** | [淘宝搜索](https://s.taobao.com/search?q=4x4+%E7%9F%A9%E9%98%B5%E6%8C%89%E9%94%AE%E6%A8%A1%E5%9D%97) |

* **地面站补齐小计**：仅需 **¥180 – ¥245**！

---

## 四、 场地与安全防护

| # | 部件 | 规格 | 参考价 (¥) | 说明 / 检索 |
| :-: | :--- | :--- | :---: | :--- |
| 13 | **防护眼镜 + 防割手套** | 透明护目镜 + 5 级防割手套 | **40 – 60** | 室内调机必戴（赛题硬要求） |
| 14a | **初期省钱测试场地** | 彩色胶带地面贴格 + A4 打印动物 | **20 – 30** | 调通 4 格/9 格前完全够用 |
| 14b | **后期 1:1 定制地图** | 500×400cm 哑光喷绘布（含黑边线/红圈）+ 灰禁飞区布 | **180 – 260** | [淘宝搜索2025 H题地图](https://s.taobao.com/search?q=2025+%E7%94%B5%E8%B5%9B+H%E9%A2%98+%E9%87%8E%E7%94%9F%E5%8A%A8%E7%89%A9+%E5%9C%B0%E5%9B%BE+%E5%96%B7%E7%BB%98%E5%B8%83) |

---

## 五、 重新测算总预算汇总

| 采购档位 | 合计实付（已有 K230 + F407） |
| :--- | :---: |
| **极限省钱版**（实验室借遥控/电池/充电器 + 胶带贴地） | **¥1,180 – ¥1,520** |
| **全全新高性价比版**（富斯 i6X + 4S×2 + B6AC + 7寸X2屏 + E22 LoRa + 胶带贴地） | **¥1,570 – ¥1,980** |
| **一步到位舒适版**（RadioMaster Pocket ELRS + MicoAir743 AIO + 定制 5×4m 哑光地图） | **¥1,950 – ¥2,450** |
