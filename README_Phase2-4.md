# LiDAR障碍物避障系统 - Phase 2-4 实现

## 概述

本系统实现了基于LiDAR的障碍物检测和避障功能,包括:
- 点云采集和坐标变换 (Phase 1)
- 几何体提取和障碍物识别 (Phase 4)
- 世界模型状态管理 (Phase 2-3)

## 系统架构

```
rslidar_sdk (UDP) → lidar_input_node → geometry_extraction_node → planning_scene_op
                         ↓                        ↓                        ↓
                   vehicle_pointcloud         obstacles              scene_update
```

## 文件说明

### 核心节点

1. **lidar_input_node.py** (Phase 1)
   - 接收rslidar_sdk的Protobuf-UDP点云数据
   - 坐标变换: LiDAR坐标系 → 车体坐标系
   - 输出: vehicle_pointcloud

2. **geometry_extraction_node.py** (Phase 4)
   - 累积3秒点云数据
   - 几何体提取算法:
     - 体素下采样 (voxel_size=0.02m)
     - 统计滤波去除离群点
     - RANSAC平面提取 (地面、墙面)
     - DBSCAN聚类分割
     - OBB长方体拟合
     - 限制最多50个障碍物
     - 添加安全膨胀margin (0.08m)
   - 输出: obstacles (JSON格式)

3. **planning_scene_op.py** (Phase 2-3扩展)
   - 状态机管理: IDLE → BUILDING → READY → CLEARED
   - 存储LiDAR障碍物
   - 响应mapping_start/stop事件
   - 广播scene_update

### 配置文件

- **calibration.yaml**: LiDAR外参标定
- **config_no_ros.yaml**: rslidar_sdk配置(Protobuf-UDP模式)
- **dataflow_lidar.yml**: Dora数据流配置

### 测试工具

- **test_udp_reception.py**: 测试UDP接收
- **test_mapping.py**: 测试完整mapping流程
- **visualize_pointcloud.py**: 可视化点云

## 使用流程

### 1. 环境准备

```bash
# 安装依赖
pip install -r requirements.txt

# 确保rslidar_sdk已编译并配置为Protobuf-UDP模式
# 参考: README_Phase1.md
```

### 2. 标定LiDAR外参

编辑 `calibration.yaml`:
```yaml
translation:
  x: 0.0  # LiDAR相对车体的x偏移 (米)
  y: 0.0  # y偏移
  z: 0.5  # z偏移

rotation:
  roll: 0.0   # 绕x轴旋转 (弧度)
  pitch: 0.0  # 绕y轴旋转
  yaw: 0.0    # 绕z轴旋转
```

### 3. 启动系统

```bash
# Terminal 1: 启动rslidar_sdk
cd ../Helios/build
./rslidar_sdk_node

# Terminal 2: 启动Dora dataflow
cd ../dora-rslidar
dora up
dora start dataflow_lidar.yml

# Terminal 3: 运行测试脚本
python test_mapping.py
```

### 4. 测试流程

测试脚本会自动执行以下步骤:
1. 发送 `mapping_start` 信号
2. 等待3秒累积点云
3. 自动触发几何体提取
4. 障碍物加载到planning_scene
5. 发送 `mapping_stop` 清除障碍物

## 状态机说明

### MappingState枚举

- **IDLE**: 初始状态,无障碍物
- **BUILDING**: 正在累积点云和提取几何体
- **READY**: 障碍物已加载,可以进行运动规划
- **CLEARED**: 障碍物已清除,回到IDLE

### 状态转换

```
IDLE --[mapping_start]--> BUILDING --[load_obstacles]--> READY --[mapping_stop]--> IDLE
```

## 算法参数

可在 `geometry_extraction_node.py` 中调整:

```python
GeometryExtractionNode(
    accumulation_time=3.0,        # 累积时间 (秒)
    voxel_size=0.02,              # 体素大小 (米)
    plane_distance_threshold=0.03, # 平面拟合阈值 (米)
    cluster_eps=0.05,             # 聚类距离 (米)
    cluster_min_points=50,        # 最小聚类点数
    max_obstacles=50,             # 最大障碍物数量
    safety_margin=0.08            # 安全膨胀 (米)
)
```

## 性能指标

- 点云累积: 3秒
- 几何体提取: 1-2秒
- 总处理时间: < 5秒
- 最大障碍物数量: 50个

## 调试技巧

### 1. 检查UDP数据接收

```bash
python test_udp_reception.py
```

### 2. 可视化点云

```bash
python visualize_pointcloud.py
```

### 3. 查看Dora日志

```bash
dora logs
```

### 4. 监听UDP端口

```bash
# Windows
netstat -an | findstr 60021

# 或使用Wireshark监听UDP 60021端口
```

## 已知问题

1. **UDP丢包**: 累积多帧可以补偿,不影响最终结果
2. **外参标定精度**: 需要手动测量,建议增大safety_margin补偿
3. **处理时间超时**: 如果超过10秒,会降低精度重新处理

## 下一步工作

- [ ] Phase 5: 集成测试
- [ ] Phase 6: 参数调优
- [ ] 实现自动外参标定
- [ ] 添加可视化界面
- [ ] 性能优化

## 参考文档

- [技术可行性分析-LiDAR避障系统.md](../技术可行性分析-LiDAR避障系统.md)
- [README_Phase1.md](README_Phase1.md)
- [PHASE1_SUMMARY.md](PHASE1_SUMMARY.md)
