# 代码修改记录

## 修改日期
2026-05-01

## 修改文件
1. `src/mission_control/src/control_new.cpp`
2. `src/opencv_detect/scripts/color_detect_node.py`

---

## 1. control_new.cpp 修改内容

### 1.1 `navigate()` — 恢复超时保护

**问题**：原代码删除了 15 秒超时逻辑，若航点不可达会死循环。

**修改**：
```cpp
// 到达判定（加超时保护：15秒）
bool arrived = (distance() < tolerance);
bool timeout = (ros::Time::now() - start_time > ros::Duration(15.0));

if (arrived || timeout) {
    if (timeout && !arrived) {
        ROS_WARN("[NAVIGATING] Timeout at point %d, forcing advance", arrived_point);
    }
    // ...
}
```

### 1.2 `identifyColor()` — 悬停采样 + 投票机制

**问题**：原代码立即读取 `latest_color`，飞行中的颜色数据干扰识别；且无容错机制。

**修改**：
- 悬停等待 2 秒
- 每 0.2 秒（rate=5Hz）采样一次，对颜色投票
- 2 秒后取众数作为最终结果

```cpp
void identifyColor() {
    // 悬停采样 2 秒，每帧投票
    if (ros::Time::now() - start_time < ros::Duration(2.0)) {
        if (latest_color >= 1 && latest_color <= 3) {
            color_votes[latest_color]++;
        }
        return; // 等待采样
    }
    // 统计投票结果...
}
```

### 1.3 `toColorEndpoint()` — 添加超时保护

**问题**：原代码无超时保护，可能死循环。

**修改**：
```cpp
bool arrived = (distance() < tolerance);
bool timeout = (ros::Time::now() - start_time > ros::Duration(15.0));

if (arrived || timeout) {
    if (timeout && !arrived) {
        ROS_WARN("[TO_COLOR_ENDPOINT] Timeout, forcing advance");
    }
    // ...
}
```

### 1.4 `verifyColor()` — 悬停等待稳定

**问题**：原代码立即采样，飞机刚到达时相机画面不稳。

**修改**：
```cpp
void verifyColor() {
    // 悬停等待 1 秒让相机稳定
    if (ros::Time::now() - start_time < ros::Duration(1.0)) {
        return;
    }
    // 再采样验证...
}
```

### 1.5 添加成员变量

```cpp
int color_votes[4];  // 颜色投票计数 [0~3]
```

---

## 2. color_detect_node.py 修改内容

### 2.1 恢复形态学滤波

**问题**：原提交删除了形态学开运算，HSV 分割后噪声点增多。

**修改**：
```python
# 形态学开运算去噪
kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
mask_r = cv2.morphologyEx(mask_r, cv2.MORPH_OPEN, kernel)
mask_g = cv2.morphologyEx(mask_g, cv2.MORPH_OPEN, kernel)
mask_b = cv2.morphologyEx(mask_b, cv2.MORPH_OPEN, kernel)
```

---

## 修改总结

| 问题                   | 修复方式                 |
| ---------------------- | ------------------------ |
| navigate 无超时        | 恢复 15 秒超时保护       |
| identifyColor 无等待   | 悬停 2 秒 + 投票取众数   |
| toColorEndpoint 无超时 | 添加 15 秒超时保护       |
| verifyColor 无等待     | 悬停 1 秒后再采样        |
| Python 缺形态学滤波    | 恢复 morphologyEx 开运算 |

---

## 3. 夹爪控制与任务流程升级 (2026-05-09)

### 3.1 新增 `claw_control` 包
独立封装夹爪控制逻辑，解耦硬件与状态机：
- 将原有独立脚本重构为 ROS Service Node (`claw_service_node.py`)
- 提供 `/claw/grab` 和 `/claw/release` 两个服务端接口
- 在 `claw_params.yaml` 中配置 `0.0°` (松开) 和 `50.0°` (夹紧)，以及防浪涌的 `move_interval`

### 3.2 状态机改造 (`control_new.cpp`)
- **新增抓球/投球状态**：引入 `GRAB_BALL`, `TO_DROP_POINT`, `DESCEND_TO_DROP`, `DROP_BALL` 4个新状态，形成完整任务闭环。
- **解耦高度控制**：为每个航点增加了独立的高度参数 (`pointX_z`)，废弃全局统一的 `fly_height`。
- **异常容错Fallback**：在 `IDENTIFY_COLOR` 状态中，如果 2 秒内未识别到任何有效颜色，将自动悬停满 5 秒，并使用配置的 `default_color` 作为兜底，保证任务不断链。

### 3.3 配置更新 (`mission_params_new.yaml`)
- 增加 `default_color` 参数（默认 1=Red）。
- 增加各个颜色的投球点坐标及投球时的下降高度 `drop_height` (0.6m)。
- 将原有的 `color_end` 参数更名为 `land` 以区分降落点和投球点。

### 3.4 Launch 级联 (`missioncontrol.launch`)
- 在主 launch 文件中自动 `include` 了 `claw.launch`。

### 3.5 代码审查后的精细化改进
- **增强颜色识别**：将 `identifyColor()` 的投票采样时间从 2 秒延长至 4 秒，充分利用悬停时间提高准确率。
- **提高投球精度**：将 `descendToDrop()` 的高度判断容差从 `0.15m` 缩小至 `0.10m`。
- **降落高度安全**：在 `mission_params_new.yaml` 新增 `land_r/g/b_z`，使飞向降落点时有独立、安全的巡航高度。
- **抓球容错机制**：在 `grabBall()` 增加了最大 3 次的服务重试逻辑，防止因瞬间通信故障导致的流程卡死。

### 3.6 任务流与高度判定进一步优化
- **解耦识别与抓球**：在 `mission_params_new.yaml` 新增 `grab_point_index` 参数。飞机现在会在 `a_point_index` 仅做悬停识别，之后飞往独立的 `grab_point_index` 航点执行抓球，大大提高了路线规划的灵活性。
- **三维到达判定**：修改了 `distance()` 函数，将到达判定从纯 XY 平面（2D）升级为包含 Z 轴的 3D 距离计算（`sqrt(dx² + dy² + dz²)`），确保无人机在精准到达指定高度前不会过早触发下一步状态。

---

## 4. 抓球流程优化 —— 增加下降与上升阶段 (2026-05-19)

### 4.1 问题描述

**现象**：无人机从上一个航点飞到夹球点的过程中，夹爪在巡航高度（1.2m）就提前闭合，导致抓不到球。

**根因**：`grabBall()` 函数在无人机到达 grab_point 时立即触发夹爪闭合，**缺少下降到球体高度的阶段**。对比投球流程有 `descendToDrop()` 先下降再投球，抓球流程却直接在巡航高度执行抓取。

### 4.2 修改内容

#### 1. `mission_params_new.yaml` — 新增抓球高度参数

```yaml
# 抓球时下降的目标高度 (从巡航高度下降到此高度再抓球)
grab_height: 0.8
```

#### 2. `control_new.cpp` — 重写 `grabBall()` 函数

将原来的"立即抓球"逻辑改为 **6 阶段流程**：

| 阶段 | grab_retries | 动作 | 超时保护 |
|------|--------------|------|----------|
| 1 | 0→1 | 发送下降指令到 `grab_height` | 无（立即执行） |
| 2 | 1→2 | 等待下降到位（容差 10cm） | 8 秒 |
| 3 | 2→3 | 闭合夹爪 | 无（服务调用） |
| 4 | 3→4 | 等待夹爪动作完成 | 3 秒 |
| 5 | 4→完成 | 上升到巡航高度 | 5 秒 |

**修改前后流程对比**：
```
修改前：到达 grab_point (1.2m) → 立即抓 → 继续飞
修改后：到达 grab_point (1.2m) → 下降到 0.8m → 等到位 → 抓 → 等完成 → 上升到 1.2m → 继续飞
```

### 4.3 新增成员变量读取

```cpp
float grab_height;  // 抓球时下降的目标高度
nh.param<float>("/mission_control/grab_height", grab_height, 0.8);
```

### 4.4 参数调优建议

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `grab_height` | 0.8m | 根据球的实际高度调整，建议比球稍高 5-10cm |
| 高度容差 | 0.10m | 到达目标高度的判定范围 |
| 下降超时 | 8s | 下降阶段最大等待时间 |
| 上升超时 | 5s | 上升阶段最大等待时间 |

---

## 5. 视觉导引降落方案 (2026-05-20)

### 5.1 目标
实现终点处色块识别定位降落，确保四个电机投影点落在对应颜色KT板内，获得满分15分。当前采用开环降落（飞到预设坐标→停桨），无法精确对准色块中心。

### 5.2 新增文件

#### `src/opencv_detect/scripts/vision_positioning.py`
视觉定位节点，功能：
- 订阅 `/usb_cam/image_raw` 和 `/ekf/ekf_odom`
- 检测圆形色块（HSV分割 + 轮廓检测 + 最小外接圆）
- 计算色块中心相对于图像中心的像素偏移
- 转换为机体坐标系偏移（考虑相机安装偏移 x+8cm, y=0）
- 中值滤波平滑输出（5帧缓冲）
- 发布 `/target_position` (PointStamped, 10Hz)
- 发布 `/vision_debug` (Image, 带标注的调试图像)

### 5.3 状态机修改 (`control_new.cpp`)

#### 新增状态
```
VISION_ALIGN   - 视觉对准：悬停修正水平位置
VISION_DESCEND - 视觉下降：边修正边下降
```

#### 新增订阅
```cpp
vision_target_sub = nh.subscribe("/target_position", 10, &MissionControl::vision_target_callback, this);
```

#### 新增成员变量
```cpp
float vision_offset_x;        // 视觉检测的X偏移(m)
float vision_offset_y;        // 视觉检测的Y偏移(m)
bool vision_detected;         // 是否检测到目标
int vision_stable_count;      // 稳定计数
float vision_align_tolerance; // 对准容差(m)
float vision_descend_height;  // 视觉下降最低高度(m)
int vision_stable_frames;     // 需要的稳定帧数
float vision_target_interval; // 目标更新间隔(s)
```

#### 视觉降落流程
```
TO_COLOR_ENDPOINT (航点飞到降落区上方, 高度1.2m)
    ↓ 到达
VISION_ALIGN (悬停对准)
    - 等待2秒让相机稳定
    - 读取视觉偏移，修正X/Y目标
    - 偏移<0.1m且稳定20帧(2s) → 进入下降
    ↓
VISION_DESCEND (边修正边下降)
    - 持续读取视觉偏移修正X/Y
    - 每次下降10cm
    - 到达0.3m后进入PRELAND
    ↓
PRELAND → LANDING (停桨降落)
```

#### `visionAlign()` 函数逻辑
```cpp
void visionAlign() {
    // 超时保护 20秒
    // 悬停等待2秒让相机稳定
    // 检查视觉是否检测到目标
    // 定期更新目标点 (避免EGO-Planner频繁转向)
    //   - 偏移>容差：修正目标位置，重置稳定计数
    //   - 偏移<容差：累计稳定帧数
    // 稳定>=20帧：进入VISION_DESCEND
}
```

#### `visionDescend()` 函数逻辑
```cpp
void visionDescend() {
    // 超时保护 30秒
    // 到达最低高度(0.3m)：进入PRELAND
    // 定期更新目标 (修正+下降)
    //   - X/Y：根据视觉偏移修正
    //   - Z：每次下降10cm
}
```

### 5.4 配置更新 (`mission_params_new.yaml`)

```yaml
# 视觉降落参数
vision_align_tolerance: 0.10    # 水平对准容差(m)
vision_descend_height: 0.30     # 视觉下降最低高度(m)
vision_stable_frames: 20        # 稳定帧数(10Hz=2s)
vision_target_update_interval: 0.5  # 目标更新间隔(s)
```

### 5.5 Launch更新 (`color_detect.launch`)

```xml
<!-- Vision Positioning Node -->
<node name="vision_positioning_node" pkg="opencv_detect" type="vision_positioning.py" output="screen">
    <param name="image_topic" value="$(arg image_topic)" />
</node>
```

### 5.6 ROS话题接口

| 话题 | 方向 | 类型 | 说明 |
|------|------|------|------|
| `/usb_cam/image_raw` | 订阅 | Image | 相机图像 |
| `/ekf/ekf_odom` | 订阅 | Odometry | 飞行高度 |
| `/detected_color` | 订阅 | Int32 | 目标颜色(1=R,2=G,3=B) |
| `/target_position` | 发布 | PointStamped | 色块中心偏移(机体坐标系) |
| `/vision_debug` | 发布 | Image | 调试图像(带标注) |

### 5.7 相机参数
- 安装位置：机体中心 x+8cm, y=0
- 内参（估算值，需标定）：fx=fy=500, cx=320, cy=240
- 图像分辨率：640x480

### 5.8 调试命令
```bash
# 查看视觉定位结果
rostopic echo /target_position

# 查看调试图像
rosrun image_view image_view image:=/vision_debug

# 查看颜色检测结果
rostopic echo /detected_color
```

### 5.9 后续标定事项
1. **相机内参标定**：使用棋盘格标定板，得到准确的 fx, fy, cx, cy
2. **HSV阈值标定**：根据场地实际光照调整色块检测阈值
3. **参数调优**：根据实际飞行效果调整 vision_align_tolerance, vision_stable_frames 等

### 5.10 适配夹球方案（后续实现）
当前方案可直接适配夹球定位，只需：
- 在 `vision_positioning.py` 中通过 `/vision_mode` 话题切换模式
- MODE_LAND=0：直接用色块中心
- MODE_CATCH=1：色块中心 + 50cm偏移（抓球点相对于标靶的固定偏移）
