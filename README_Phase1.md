# Phase 1: Environment Setup

## 1. Install Python Dependencies

```bash
pip install -r requirements.txt
```

Dependencies:
- `open3d>=0.18.0` - Point cloud processing and geometry extraction
- `numpy>=1.24.0` - Numerical computing
- `scipy>=1.11.0` - Coordinate transformations
- `pyarrow>=14.0.0` - Dora data serialization
- `protobuf>=4.25.0` - LiDAR data deserialization

## 2. Compile rslidar_sdk (Non-ROS Mode)

```bash
cd ../Helios
mkdir -p build && cd build
cmake .. -DCOMPILE_METHOD=ORIGINAL
make
```

**Note**: Use `ORIGINAL` compile method to avoid ROS dependencies.

## 3. Configure rslidar_sdk for Protobuf-UDP Output

Copy the modified config file:
```bash
cp ../dora-rslidar/config_no_ros.yaml ../Helios/config/config.yaml
```

Or manually edit `../Helios/config/config.yaml`:
- Set `send_point_cloud_ros: false`
- Set `send_point_cloud_proto: true`
- Set `lidar_type: RSHELIOS`
- Configure `proto` section with UDP port 60021

## 4. Generate Protobuf Python Bindings

Already generated: `point_cloud_pb2.py`

To regenerate:
```bash
protoc -I../Helios/src/msg/proto_msg --python_out=. ../Helios/src/msg/proto_msg/point_cloud.proto
```

## 5. LiDAR Extrinsic Calibration

Manually measure and record LiDAR pose relative to vehicle base:

Create `calibration.yaml`:
```yaml
# LiDAR to Vehicle transformation
translation:  # [x, y, z] in meters
  x: 0.0
  y: 0.0
  z: 0.0

rotation:  # [roll, pitch, yaw] in radians
  roll: 0.0
  pitch: 0.0
  yaw: 0.0
```

**Calibration method**:
1. Measure LiDAR position relative to vehicle center
2. Measure LiDAR orientation (roll, pitch, yaw)
3. Test in known environment (e.g., wall should be perpendicular)
4. Iteratively adjust parameters

## 6. Test rslidar_sdk Output

Start rslidar_sdk:
```bash
cd ../Helios/build
./rslidar_sdk_node
```

Verify UDP output (Windows):
```bash
netstat -an | findstr 60021
```

Or use Wireshark to capture UDP packets on port 60021.

## Phase 1 Completion Checklist

- [ ] Dependencies installed
- [ ] rslidar_sdk compiled successfully
- [ ] config.yaml configured for Protobuf-UDP
- [ ] Protobuf Python bindings generated
- [ ] Calibration parameters measured (rough values OK)
- [ ] rslidar_sdk outputs UDP data on port 60021
