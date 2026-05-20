# 视觉识别方案文档

## 概述

本文档描述无人机视觉识别系统的完整方案，包括颜色检测、视觉定位、视觉伺服三部分。适用于工创赛等需要视觉导引的无人机任务。

## 系统架构

```
USB相机 (/usb_cam/image_raw)
    ├── color_detect_node.py     → /detected_color (std_msgs/Int32)
    └── vision_positioning.py    → /target_position (PointStamped)
                                 → /offset_position (PointStamped)
                                      ↓
                              mission_control (control_new.cpp)
                                      ↓
                              EGO-Planner (/goal_with_id)
```

### 节点职责

| 节点 | 功能 | 频率 |
|------|------|------|
| `color_detect_node.py` | 颜色识别（红/绿/蓝） | 1Hz |
| `vision_positioning.py` | 标靶中心定位 + 偏移点计算 | 10Hz |
| `mission_control` | 状态机 + 视觉伺服决策 | 5Hz |

---

## 一、颜色检测

### 原理

HSV色彩空间比RGB对光照变化更鲁棒。将相机图像从BGR转HSV，用阈值分割提取目标颜色区域。

### HSV阈值

```python
# 红色（两段，因为H通道0°和180°邻接）
lower_r1, upper_r1 = (0, 80, 50), (10, 255, 255)
lower_r2, upper_r2 = (160, 80, 50), (180, 255, 255)

# 绿色
lower_g, upper_g = (35, 80, 50), (85, 255, 255)

# 蓝色
lower_b, upper_b = (100, 80, 50), (130, 255, 255)
```

### 处理流程

1. BGR → HSV转换
2. `cv2.inRange()` 提取颜色掩码
3. 形态学开运算去噪（`MORPH_OPEN`，5×5椭圆核）
4. 统计掩码白色像素数，超过阈值则判定为该颜色
5. 多颜色冲突时取面积最大者

### 注意事项

- S和V的下限（80, 50）需根据实际光照调整
- 太亮/太暗都会影响检测，建议先在场地环境标定
- 红色需要两段阈值拼接（H通道0°/360°邻接）

---

## 二、视觉定位

### 原理

检测视野中的圆形色块标靶（KT板上的圆形贴纸），通过轮廓拟合计算标靶中心像素坐标，再结合相机内参和飞行高度解算出机体坐标系下的三维位置。

### 检测流程

1. BGR → HSV，颜色分割
2. 形态学开+闭运算（去噪 + 填补空洞）
3. `cv2.findContours()` 提取轮廓
4. 面积过滤（排除噪声轮廓）
5. `cv2.minEnclosingCircle()` 拟合最小外接圆
6. 取最大轮廓的圆心作为标靶中心

### 像素→机体坐标转换

```
X_body = (pixel_u - cx) * Z / fx
Y_body = (pixel_v - cy) * Z / fy
Z = 飞行高度（来自 /ekf/ekf_odom）
```

其中 `fx, fy, cx, cy` 为相机内参，需要标定。

### 稳定性设计

- **中值滤波**：维护5次检测结果的缓冲区，取中值输出
- **面积过滤**：忽略面积小于阈值的轮廓（默认300像素）
- **形态学处理**：开运算去噪点，闭运算填补小空洞

### 偏移点计算

赛前已知投放框/抓球点相对于标靶的偏移量（如50cm），在标靶中心基础上叠加：

```python
# 抓球模式：标靶中心 + 偏移
offset_x = target_x + catch_offset_x  # 例如 +0.5m
offset_y = target_y + catch_offset_y

# 投放模式：标靶中心 + 偏移
offset_x = target_x + drop_offset_x
offset_y = target_y + drop_offset_y

# 降落模式：直接用标靶中心，无偏移
```

---

## 三、视觉伺服（与EGO-Planner集成）

### 设计原则

EGO-Planner的特性：
- 航点模式下，机头始终朝向前进方向
- 小范围移动会导致频繁转向
- 接受 `/goal_with_id` 话题的3D目标点

因此采用**两段式控制**：
- **远距离（>1m）**：航点规划模式，用EGO-Planner飞到目标附近
- **近距离（<1m）**：视觉伺服模式，周期性发送视觉检测到的目标点

### 状态机流程

```
起飞 → 导航到A点 → 颜色识别 → 视觉接近抓球点 → 抓球
    → 导航到B点 → 视觉接近投放点 → 投放 → 视觉导引降落
```

### 视觉接近流程

1. 切换视觉模式（发布 `/vision_mode`）
2. 等待视觉目标到达（`/target_position` 或 `/offset_position`）
3. 将目标点发送给EGO-Planner
4. 每10帧更新一次目标（避免频繁转向）
5. 计算当前位置与目标的距离
6. 距离 < `vision_tolerance` 或超时 → 进入下一状态

### 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `vision_tolerance` | 0.1m | 视觉到达判定距离 |
| `catch_height` | 1.1m | 抓球悬停高度 |
| `drop_height` | 0.8m | 投放悬停高度 |
| `land_height` | 0.5m | 降落起始高度 |
| 超时 | 20s | 视觉接近超时保护 |
| 目标更新间隔 | 每10帧 | 避免EGO-Planner频繁转向 |

### 视觉模式枚举

```python
MODE_A_CATCH = 0  # A区抓球：检测标靶 + 偏移
MODE_B_DROP  = 1  # B区投放：检测标靶 + 偏移
MODE_B_LAND  = 2  # B区降落：检测标靶（无偏移）
```

---

## 四、相机标定

### 为什么需要标定

像素坐标 → 机体坐标的转换依赖相机内参矩阵：
```
| fx  0  cx |
| 0   fy cy |
| 0   0   1 |
```

未标定时用估算值（fx=fy=500, cx=320, cy=240），误差较大。

### 标定方法

```bash
# 打印棋盘格标定板（8×6，方格24mm）
rosrun camera_calibration cameracalibrator.py --size 8x6 --square 0.024 image:=/usb_cam/image_raw
```

移动标定板覆盖画面各区域，采集足够样本后点击Calibrate，保存结果。

### 标定后配置

将得到的 `fx, fy, cx, cy` 填入 `vision_positioning.py`：

```python
self.fx = 600.0  # 实际标定值
self.fy = 600.0
self.cx = 320.0
self.cy = 240.0
```

---

## 五、HSV阈值标定

### 标定步骤

1. 在场地实际光照下，用相机拍摄目标色块
2. 用脚本提取HSV范围：

```python
import cv2
import numpy as np

img = cv2.imread('target_sample.jpg')
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

# 用鼠标点击色块区域，查看HSV值
# 或者用滑动条调参
cv2.namedWindow('HSV')
cv2.createTrackbar('H_low', 'HSV', 0, 180, lambda x: None)
cv2.createTrackbar('H_high', 'HSV', 180, 180, lambda x: None)
cv2.createTrackbar('S_low', 'HSV', 80, 255, lambda x: None)
cv2.createTrackbar('S_high', 'HSV', 255, 255, lambda x: None)
cv2.createTrackbar('V_low', 'HSV', 50, 255, lambda x: None)
cv2.createTrackbar('V_high', 'HSV', 255, 255, lambda x: None)
```

3. 确保在不同角度、距离下都能稳定检测
4. 将阈值填入 `vision_positioning.py` 和 `color_detect_node.py`

---

## 六、调试方法

### 查看检测结果

```bash
# 颜色检测结果
rostopic echo /detected_color

# 视觉定位结果（标靶中心）
rostopic echo /target_position

# 偏移点（抓球点/投放点）
rostopic echo /offset_position

# 调试图像（带标注）
rosrun image_view image_view image:=/vision_debug
```

### 常见问题

| 问题 | 可能原因 | 解决方法 |
|------|----------|----------|
| 检测不到颜色 | HSV阈值不对 | 重新标定HSV |
| 检测闪烁 | 噪声大 | 增大面积阈值、增强形态学处理 |
| 定位偏移 | 相机内参不准 | 标定相机 |
| 飞机频繁转向 | 目标更新太频繁 | 增大更新间隔（每10帧→每20帧） |
| 超时未到达 | 目标点在视野外 | 先用航点飞到目标附近再切视觉 |

---

## 七、文件清单

| 文件 | 功能 |
|------|------|
| `src/opencv_detect/scripts/color_detect_node.py` | 颜色检测节点 |
| `src/opencv_detect/scripts/vision_positioning.py` | 视觉定位节点 |
| `src/opencv_detect/launch/color_detect.launch` | 视觉启动文件 |
| `src/mission_control/src/control_new.cpp` | 任务状态机 + 视觉伺服 |
| `src/mission_control/config/mission_params_new.yaml` | 参数配置 |

---

## 八、移植到其他工作空间

### 最小依赖

1. **ROS包依赖**：`rospy`, `std_msgs`, `sensor_msgs`, `cv_bridge`, `geometry_msgs`
2. **Python依赖**：`opencv-python`, `numpy`
3. **话题接口**：
   - 输入：`/usb_cam/image_raw`（相机图像）、`/ekf/ekf_odom`（高度）
   - 输出：`/detected_color`、`/target_position`、`/offset_position`
   - 控制：`/vision_mode`（模式切换）

### 集成步骤

1. 将 `color_detect_node.py` 和 `vision_positioning.py` 复制到目标工作空间
2. 修改 `vision_positioning.py` 中的相机内参和HSV阈值
3. 在任务控制节点中订阅 `/target_position` 和 `/offset_position`
4. 实现视觉接近逻辑（参考 `control_new.cpp` 中的 `visionApproach()`）
5. 配置偏移量（赛前已知或在线检测）

### 关键接口

```python
# 发布视觉模式切换
vision_mode_pub.publish(Int32(data=0))  # A区抓球
vision_mode_pub.publish(Int32(data=1))  # B区投放
vision_mode_pub.publish(Int32(data=2))  # B区降落

# 订阅视觉定位结果
def target_callback(msg):
    target_x = msg.point.x  # 机体坐标X
    target_y = msg.point.y  # 机体坐标Y
    target_z = msg.point.z  # 飞行高度
```
