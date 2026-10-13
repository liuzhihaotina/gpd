# 实验 2：raw 与过滤后点云对照

> 目的：确认红木块深度是在相机原始输出阶段丢失，还是被桥接节点过滤删除。
> 不修改正式配置，不修改手眼矩阵，不执行机械臂动作。

## 1. 检查实验 1 文件

实验 1 使用 `enable_filtering:=false`，所以 raw/普通 PCD 不能代表真正的过滤前后差异。先确认文件完整：

```zsh
cd /home/ubuntu/gpd
DIAG=/home/ubuntu/gpd/diagnostic_pcd

find "$DIAG" -maxdepth 1 -type f \
  \( -name '*.pcd' -o -name '*.png' \) \
  -printf '%TY-%Tm-%Td %TH:%TM:%TS %s %p\n' | sort
```

```zsh
RAW=$(
  find "$DIAG" -maxdepth 1 -type f -name '*_raw.pcd' \
    -printf '%T@\t%p\n' 2>/dev/null | sort -nr | sed -n '1p' | cut -f2-
)
NORMAL="${RAW%_raw.pcd}.pcd"
PNG="${RAW%_raw.pcd}.png"

echo "RAW=$RAW"
echo "NORMAL=$NORMAL"
echo "PNG=$PNG"
ls -lh "$RAW" "$NORMAL" "$PNG"
```

比较：

```zsh
sha256sum "$RAW" "$NORMAL"
cmp -s "$RAW" "$NORMAL"
echo "cmp_rc=$?"
```

`cmp_rc=0` 表示两个文件完全相同；实验 1 关闭过滤时，这是预期结果。

## 2. 统计 PCD

```zsh
python3 - "$RAW" "$NORMAL" <<'PY'
import sys
import numpy as np

def read_pcd(path):
    with open(path, "rb") as f:
        points = None
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError(f"invalid PCD: {path}")
            text = line.decode("ascii", "replace").strip()
            if text.startswith("POINTS "):
                points = int(text.split()[1])
            if text == "DATA binary":
                break
        raw = f.read()
    stride = len(raw) // points
    xyz = (np.frombuffer(raw[:points * stride], dtype=np.uint8)
             .reshape(points, stride)[:, :12].copy()
             .view("<f4").reshape(points, 3).astype(np.float64))
    return xyz[np.isfinite(xyz).all(axis=1)], points, len(raw), stride

for path in sys.argv[1:]:
    xyz, declared, payload, stride = read_pcd(path)
    print(f"\n=== {path} ===")
    print(f"declared_points: {declared}")
    print(f"valid_points:    {len(xyz)}")
    print(f"payload_bytes:   {payload}")
    print(f"stride:          {stride}")
    print(f"min_xyz:         {xyz.min(axis=0)}")
    print(f"max_xyz:         {xyz.max(axis=0)}")
    print(f"mean_xyz:        {xyz.mean(axis=0)}")
    print(f"std_xyz:         {xyz.std(axis=0)}")
    print("z_percentiles:", np.percentile(xyz[:, 2], [0,1,5,25,50,75,95,99,100]))
PY
```

## 3. 真正采集 raw/filtered 对照帧

使用新目录，避免覆盖正式 PCD：

```zsh
cd /home/ubuntu/gpd
FILTERED_DIAG=/home/ubuntu/gpd/diagnostic_pcd/filtered-$(date +%Y%m%d-%H%M%S)
mkdir -p "$FILTERED_DIAG"

ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py \
  topic_name:=/depth_cam/depth_registered/points \
  image_topic:=/depth_cam/rgb/image_raw \
  output_dir:="$FILTERED_DIAG" \
  save_every_frame:=false \
  save_image:=true \
  save_raw:=true \
  enable_filtering:=true \
  enable_crop:=true \
  enable_voxel:=true \
  voxel_leaf:=0.003 \
  enable_sor:=true \
  sor_mean_k:=30 \
  sor_stddev:=1.0
```

预期：

```text
xxx_raw.pcd       # 原始点云
xxx.pcd           # CropBox + VoxelGrid + SOR 后点云
xxx.png
```

日志重点：

```text
Saved N points (raw M) + photo.
```

统计：

```zsh
RAW=$(
  find "$FILTERED_DIAG" -maxdepth 1 -type f -name '*_raw.pcd' \
    -printf '%T@\t%p\n' 2>/dev/null | sort -nr | sed -n '1p' | cut -f2-
)
FILTERED="${RAW%_raw.pcd}.pcd"
PNG="${RAW%_raw.pcd}.png"
echo "RAW=$RAW"
echo "FILTERED=$FILTERED"
echo "PNG=$PNG"
ls -lh "$RAW" "$FILTERED" "$PNG"
```

用上面的 Python 统计命令比较 `$RAW` 和 `$FILTERED`。

## 4. 结果判断

### A：raw 中没有红木块点

问题不在桥接过滤。优先怀疑：

```text
相机原始深度缺失
红色/表面材质红外反射问题
深度与 RGB 注册不一致
相机视角或遮挡
```

调 workspace、`--num`、GPD 方向不能创造缺失深度点。

### B：raw 有红木块点，filtered 没有

问题在桥接过滤。继续测试：

```zsh
enable_filtering:=true \
  enable_voxel:=false \
  enable_sor:=false
```

以及：

```zsh
enable_filtering:=true \
  enable_voxel:=true \
  voxel_leaf:=0.001 \
  enable_sor:=false
```

每次使用独立输出目录，比较红木块区域点数。

### C：raw 和 filtered 都有红木块点，但分割仍选黑色物体

问题转移到：

```text
RGB/PCD 投影关系
segment_object.py 候选评分
桌面平面拟合
```

比较候选簇中心、尺寸、点数和投影位置。

## 5. 检查 frame、时间戳和注册关系

```zsh
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
export ROS_DOMAIN_ID=100

ros2 topic echo /depth_cam/depth_registered/points --once --field header
ros2 topic echo /depth_cam/rgb/image_raw --once --field header
ros2 topic echo /depth_cam/depth/image_raw --once --field header
ros2 run tf2_ros tf2_echo depth_camera_link rgb_camera_link
```

记录：

```text
PCD frame_id
RGB frame_id
Depth frame_id
RGB/depth timestamp
```

不能仅凭 `align_mode=True` 认定 PointCloud2 已经与 RGB 像素严格对齐。

## 6. 材质/位置对照

不改软件，只改变一个变量：

1. 红木块原位采一帧。
2. 红木块表面增加白色/高反射标记，再采一帧。
3. 红木块移动到左上黑色物体原位置，再采一帧。
4. 比较红木块区域深度点数。

判断：

```text
换材质后深度恢复 → 红色/表面材质导致深度缺失
换位置后深度恢复 → 视角、遮挡或局部注册问题
所有位置都无深度 → 相机配置/注册/深度流问题
```

## 7. 诊断期间禁止

```text
修改 hand2cam_tf_matrix
修改 camera_info.yaml
使用黑色物体 grasps.csv 执行 IK
扩大 workspace 后直接抓取
绕过 Step 5/Step 6 安全检查
```

只有满足以下条件才继续 GPD/IK：

```text
红木块 RGB 区域存在稳定深度点
PCD 与 RGB 投影位置一致
segment_object.py 选中红木块
GPD grasp 位于红木块 workspace
Step 5 的 base xyz/pitch 合理
IK 返回 5 个 pulse
```
