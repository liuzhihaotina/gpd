# Candidate 2 离线动作报告

## 状态

仅离线报告。没有 ROS 调用，没有舵机命令。

## 标定中心参考

```text
center=[0.263343,0.045677,0.026297]
pitch=40°
measured object height=28mm
```

## 推荐离线 pregrasp

```text
position=[0.263343,0.045677,0.106297]
pitch=40°
raw IK pulse(ID6~2)=[541,398,702,261,502]
```

## 推荐离线 grasp reference

```text
position=[0.263343,0.045677,0.026297]
pitch=40°
raw IK pulse(ID6~2)=[541,379,870,449,502]
```

## ID2 overlay

```text
raw IK ID2=502
candidate 2 binormal matching ID2≈440
旧成功真机姿态 ID2=513
```

ID2 overlay 不能直接覆盖 raw IK。若应用 ID2=440，必须重新读取 FK 验证位置；本报告不应用。

## 不执行理由

GPD candidate 2 原始 base target：

```text
[0.262647,0.033376,0.048025]
```

该点相对观测物体中心高约38.8mm，属于 GPD hand/TCP 参考点，不是已验证的指尖接触中心。不能直接生成真机动作。

## 进入真机前人工条件

用户确认：

```text
木块在标记原位
机械臂当前/目标状态明确
路径无障碍
急停可用
```

之后只执行：

```text
home → 高位 pregrasp
```

人工确认后再继续；不自动闭合、不自动抬升、不自动回 home。
