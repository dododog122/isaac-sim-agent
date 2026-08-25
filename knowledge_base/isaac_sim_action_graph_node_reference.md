# Isaac Sim Action Graph 節點級接線手冊

> 本手冊只做一件事：把六張核心 ROS2 Action Graph 拆到「每個節點、每條線、每個欄位」的精細度，並附上 NVIDIA 官方文件對照的其他常見範例圖。可直接照抄節點清單在 GUI 裡搭建，或把節點型別字串餵給 Isaac Sim Agent 用 `og.Controller.edit()` 自動生成。
>
> 版本基準：Isaac Sim 4.5，`isaacsim.ros2.bridge` / `isaacsim.core.nodes` 命名空間（Isaac Sim 4.x 之後的新命名法）。若你的版本較舊，節點型別字串前綴要換成 `omni.isaac.ros2_bridge` / `omni.isaac.core_nodes`（見附錄 D 對照表）。若版本是 6.0 以後，TF 發布機制有結構性變動（見附錄 E），請先確認自己的版本再照抄。

---

## 目錄

- [0. 開始之前：兩個通用元件](#0-開始之前兩個通用元件)
- [1. Graph：Clock](#1-graphclock)
- [2. Graph：Odometry + Transform Tree](#2-graphodometry--transform-tree)
- [3. Graph：RTX Lidar（PointCloud2）](#3-graphrtx-lidarpointcloud2)
- [4. Graph：Camera（RGB + Depth + Info）](#4-graphcamerargb--depth--info)
- [5. Graph：IMU](#5-graphimu)
- [6. Graph：差速控制（cmd_vel → 輪子）](#6-graph差速控制cmd_vel--輪子)
- [附錄 A：官方選單快捷方式（不用手拉線）](#附錄-a官方選單快捷方式不用手拉線)
- [附錄 B：其他常見範例圖（來自官方教學）](#附錄-b其他常見範例圖來自官方教學)
- [附錄 C：完整節點型別字串速查表](#附錄-c完整節點型別字串速查表)
- [附錄 D：新舊命名空間對照](#附錄-d新舊命名空間對照)
- [附錄 E：版本差異警示](#附錄-e版本差異警示)
- [附錄 F：Python 一鍵生成範本](#附錄-fpython-一鍵生成範本)

---

## 0. 開始之前：兩個通用元件

每一張 ROS2 Action Graph 幾乎都會用到下面兩個節點，設定邏輯完全通用，先講一次：

### ROS2 Context

| 欄位 | 型別 | 說明 | 預設值 |
|---|---|---|---|
| `Domain Id` (inputs:domainId) | int | DDS domain，同一套系統裡所有 Context 節點必須填同一個值，且要跟 terminal 端 `ROS_DOMAIN_ID` 一致 | 0 |
| `Use Domain ID Env Var` (inputs:useDomainIDEnvVar) | bool | 勾選後改吃系統環境變數，**建議取消勾選、手動填值**，因為 Isaac Sim process 啟動時讀到的環境變數是舊值，之後改 terminal 端不會回頭同步 | false |

輸出：`Context` (outputs:context)，型別是特殊的 `uint64` context handle，接到任何 ROS2 Publish/Subscribe 節點的 `Context` 輸入。

### ROS2 QoS Profile

| 欄位 | 說明 |
|---|---|
| `Reliability` | `RELIABLE`（保證送達，較慢）或 `BEST_EFFORT`（可能漏包，較快）。Clock/Odometry 建議 RELIABLE；高頻率的 Lidar/Camera 可用 BEST_EFFORT 換取效能 |
| `History` / `Depth` | 訊息佇列深度，預設值通常夠用，不需特別調整 |

輸出：`Qos Profile` (outputs:qosProfile)，接到 Publish/Subscribe 節點的 `Qos Profile` 輸入。

---

## 1. Graph：Clock

**目的**：發布 `/clock`，統一所有其他節點的 timestamp 基準。必須最先建立。

### 節點清單與型別字串

| 節點別名 | 節點型別 |
|---|---|
| OnTick | `omni.graph.action.OnPlaybackTick` |
| Context | `isaacsim.ros2.bridge.ROS2Context` |
| QoS | `isaacsim.ros2.bridge.ROS2QoSProfile` |
| SimTime | `isaacsim.core.nodes.IsaacReadSimulationTime` |
| PublishClock | `isaacsim.ros2.bridge.ROS2PublishClock` |

### ROS2PublishClock 輸入欄位

| 欄位 | 型別 | 接誰 |
|---|---|---|
| `Exec In` (inputs:execIn) | execution | `OnTick.outputs:tick` |
| `Context` (inputs:context) | uint64 | `Context.outputs:context` |
| `Qos Profile` (inputs:qosProfile) | string | `QoS.outputs:qosProfile` |
| `Time Stamp` (inputs:timeStamp) | double | `SimTime.outputs:simulationTime` |

### 接線總覽

```
OnTick.outputs:tick ────────────────────► PublishClock.inputs:execIn
Context.outputs:context ────────────────► PublishClock.inputs:context
QoS.outputs:qosProfile ─────────────────► PublishClock.inputs:qosProfile
SimTime.outputs:simulationTime ─────────► PublishClock.inputs:timeStamp
```

### 驗證

```bash
ros2 topic hz /clock
```

---

## 2. Graph：Odometry + Transform Tree

**目的**：發布 `/odom` 數值訊息 + `/tf`（動態 odom→base_link）+ `/tf`（靜態，車體→各感測器）。

### 節點清單與型別字串

| 節點別名 | 節點型別 |
|---|---|
| OnTick | `omni.graph.action.OnPlaybackTick` |
| Context | `isaacsim.ros2.bridge.ROS2Context` |
| QoS | `isaacsim.ros2.bridge.ROS2QoSProfile` |
| SimTime | `isaacsim.core.nodes.IsaacReadSimulationTime` |
| ComputeOdom | `isaacsim.core.nodes.IsaacComputeOdometry` |
| PublishOdom | `isaacsim.ros2.bridge.ROS2PublishOdometry` |
| PublishRawTF | `isaacsim.ros2.bridge.ROS2PublishRawTransformTree` |
| PublishTF | `isaacsim.ros2.bridge.ROS2PublishTransformTree` |

### IsaacComputeOdometry 輸入/輸出

| 欄位 | 型別 | 說明 |
|---|---|---|
| `Chassis Prim` (inputs:chassisPrim) | prim relationship（陣列） | 機器人車體的根 prim，**填 Xform 型別的車體節點，不是 Articulation Root**，兩者可能是同一個也可能不同，依實際結構而定 |
| `Angular Velocity` (outputs:angularVelocity) | vector3 | 角速度輸出 |
| `Linear Velocity` (outputs:linearVelocity) | vector3 | 線速度輸出 |
| `Orientation` (outputs:orientation) | quatd | 姿態四元數 |
| `Position` (outputs:position) | vector3d | 位置 |

### ROS2PublishOdometry 輸入欄位

| 欄位 | 接誰 |
|---|---|
| `Exec In` | `ComputeOdom.outputs:execOut` |
| `Context` / `Qos Profile` | 同上 |
| `Timestamp` | `SimTime.outputs:simulationTime` |
| `Angular Velocity` | `ComputeOdom.outputs:angularVelocity` |
| `Linear Velocity` | `ComputeOdom.outputs:linearVelocity` |
| `Orientation` | `ComputeOdom.outputs:orientation` |
| `Position` | `ComputeOdom.outputs:position` |
| `Odom Frame Id` (inputs:odomFrameId) | 字串，預設 `odom`，通常不用改 |
| `Robot Front` (inputs:robotFront) | 座標軸慣例（X/Y），依機器人前進方向設定，走錯方向時優先檢查這裡 |

### ROS2PublishRawTransformTree 輸入欄位（動態 odom→base_link）

| 欄位 | 接誰 |
|---|---|
| `Exec In` | `ComputeOdom.outputs:execOut` |
| `Context` / `Qos Profile` / `Timestamp` | 同上 |
| `Translation` (inputs:translation) | `ComputeOdom.outputs:position` |
| `Rotation` (inputs:rotation) | `ComputeOdom.outputs:orientation` |
| `Parent Frame Id` (inputs:parentFrameId) | 字串，手動填 `odom`（**必填，不會自動帶入**） |
| `Child Frame Id` (inputs:childFrameId) | 字串，手動填你車體的實際 frame 名稱，先用 `ros2 topic echo /odom --once` 確認真正的 child_frame_id 是什麼再填 |

### ROS2PublishTransformTree 輸入欄位（靜態 base_link→各感測器）

**注意**：這個節點跟上面那顆邏輯完全不同——不吃手動數值，而是自動走訪 USD 階層算出固定變換。

| 欄位 | 說明 |
|---|---|
| `Exec In` | 接 `OnTick.outputs:tick` 即可（固定關係不需要每幀重算，但仍需要至少觸發一次） |
| `Context` / `Qos Profile` / `Timestamp` | 同上 |
| `Parent Prim` (inputs:parentPrim) | prim relationship，填車體根節點 |
| `Target Prims` (inputs:targetPrims) | prim relationship **陣列**，填所有要納入 TF 樹的感測器 prim 路徑 |

### 接線總覽

```
OnTick.outputs:tick ──► ComputeOdom.inputs:execIn
ComputeOdom.outputs:execOut ──┬─► PublishOdom.inputs:execIn
                               ├─► PublishRawTF.inputs:execIn
                               └─► PublishTF.inputs:execIn（或直接接 OnTick 亦可）

ComputeOdom.outputs:{angularVelocity,linearVelocity,orientation,position}
    ──► PublishOdom 對應四個同名輸入

ComputeOdom.outputs:position    ──► PublishRawTF.inputs:translation
ComputeOdom.outputs:orientation ──► PublishRawTF.inputs:rotation

Context/QoS/SimTime ──► 全部四個 Publish 節點對應輸入
```

### 驗證

```bash
ros2 topic echo /odom --once          # 先確認實際 frame_id / child_frame_id
ros2 topic list | grep tf             # 確認 /tf 存在
ros2 run tf2_ros tf2_echo odom <實際child_frame_id>
ros2 run tf2_ros tf2_echo <實際child_frame_id> <任一感測器prim對應的frame>
ros2 run tf2_tools view_frames
```

---

## 3. Graph：RTX Lidar（PointCloud2）

**目的**：發布 `sensor_msgs/PointCloud2`。

### 節點清單與型別字串

| 節點別名 | 節點型別 |
|---|---|
| OnTick | `omni.graph.action.OnPlaybackTick` |
| RunFrame | `isaacsim.core.nodes.IsaacRunOneSimulationFrame` |
| Context | `isaacsim.ros2.bridge.ROS2Context` |
| CreateRP | `isaacsim.core.nodes.IsaacCreateRenderProduct` |
| LidarHelper | `isaacsim.ros2.bridge.ROS2RtxLidarHelper` |

### IsaacCreateRenderProduct 輸入/輸出

| 欄位 | 說明 |
|---|---|
| `Camera Prim` (inputs:cameraPrim) | prim relationship（陣列），**欄位名稱雖然叫 Camera Prim，但填 Lidar prim 完全正常**，因為 RTX Lidar 底層共用渲染管線 |
| `Render Product Path` (outputs:renderProductPath) | string，輸出的渲染通道路徑，接到 Helper 節點 |

### ROS2RtxLidarHelper 輸入欄位

| 欄位 | 型別 | 說明 |
|---|---|---|
| `Exec In` | execution | 接 `CreateRP.outputs:execOut` |
| `Context` | uint64 | 同上 |
| `Render Product Path` (inputs:renderProductPath) | string | 接 `CreateRP.outputs:renderProductPath` |
| `Topic Name` (inputs:topicName) | string | 例如 `front_3d_lidar/lidar_points` |
| `Frame Id` (inputs:frameId) | string | 訊息裡的 frame_id（**這個欄位值不一定完全等於你填的 topic 名稱前綴，實際發布出來的值以 `ros2 topic echo` 為準**） |
| `Type` (inputs:type) | token | 輸出型別，`point_cloud` 給 PointCloud2；其他選項可選 `laser_scan`（見附錄 B） |

### 接線總覽

```
OnTick.outputs:tick ──► RunFrame.inputs:execIn
RunFrame.outputs:step ──► CreateRP.inputs:execIn
CreateRP.outputs:execOut ──► LidarHelper.inputs:execIn
CreateRP.outputs:renderProductPath ──► LidarHelper.inputs:renderProductPath
Context.outputs:context ──► LidarHelper.inputs:context
```

### 設定值範例

```
CreateRP.inputs:cameraPrim   = ["/World/YourRobot/chassis_link/front_3d_lidar"]
LidarHelper.inputs:topicName = "front_3d_lidar/lidar_points"
```

### 驗證

```bash
ros2 topic hz /front_3d_lidar/lidar_points
ros2 topic echo /front_3d_lidar/lidar_points --once   # 確認 width > 0
```

---

## 4. Graph：Camera（RGB + Depth + Info）

**目的**：發布 `sensor_msgs/Image`（RGB、深度）+ `sensor_msgs/CameraInfo`。

### 節點清單與型別字串（單顆相機一組，多顆需複製整組 CreateRP/Helper）

| 節點別名 | 節點型別 |
|---|---|
| OnTick | `omni.graph.action.OnPlaybackTick` |
| RunFrame | `isaacsim.core.nodes.IsaacRunOneSimulationFrame` |
| Context | `isaacsim.ros2.bridge.ROS2Context` |
| CreateRP | `isaacsim.core.nodes.IsaacCreateRenderProduct` |
| RgbHelper | `isaacsim.ros2.bridge.ROS2CameraHelper` |
| DepthHelper | `isaacsim.ros2.bridge.ROS2CameraHelper`（另一個獨立節點實例，`type` 設為 depth） |
| InfoHelper | `isaacsim.ros2.bridge.ROS2CameraInfoHelper` |

### ROS2CameraHelper 輸入欄位

| 欄位 | 型別 | 說明 | 預設值 |
|---|---|---|---|
| `Context` (inputs:context) | uint64 | ROS2 context handle | 0 |
| `Enabled` (inputs:enabled) | bool | 開關 | true |
| `Enable Semantic Labels` (inputs:enableSemanticLabels) | bool | 僅語意分割/偵測類型輸出用得到，一般 RGB/Depth 不用開 | false |
| `Exec In` (inputs:execIn) | execution | 接 `CreateRP.outputs:execOut` | — |
| `Frame Id` (inputs:frameId) | string | **官方預設值是 `sim_camera`，不是你直覺猜的相機 prim 名稱**，务必自己填成你要的值，並用 echo 驗證實際生效的值 | `sim_camera` |
| `Frame Skip Count` (inputs:frameSkipCount) | int | 每隔 N 幀發布一次，0 代表每幀都發 | 0 |
| `Render Product Path` (inputs:renderProductPath) | string | 接 `CreateRP.outputs:renderProductPath` | — |
| `Topic Name` (inputs:topicName) | string | 發布的 topic 名稱 | — |
| `Type` (inputs:type) | token | `rgb`／`depth`／`depth_pcl`／`rgb_h264`（H264 壓縮串流）等 | `rgb` |

> **官方已知限制**：`sensor_type == camera_info` 這個用法從 Isaac Sim 4.1.0 起已棄用，CameraInfo 一律改用獨立的 `ROS2CameraInfoHelper` 節點，不要在 `ROS2CameraHelper` 裡把 type 設成 camera_info。

### ROS2CameraInfoHelper 輸入欄位

| 欄位 | 型別 | 說明 | 預設值 |
|---|---|---|---|
| `Context` | uint64 | 同上 | 0 |
| `Frame Id` (inputs:frameId) | string | 單目或立體左相機的 frame id | `sim_camera` |
| `Frame Id Right` (inputs:frameIdRight) | string | 立體右相機用，單目相機留預設即可 | `sim_camera_right` |
| `Render Product Path` | string | 同上接法 | — |
| `Topic Name` (inputs:topicName) | string | 單目/左相機 topic | `camera_info` |
| `Topic Name Right` (inputs:topicNameRight) | string | 右相機 topic，單目不用管 | `camera_info_right` |
| `Use System Time` (inputs:useSystemTime) | bool | true 用系統時間，false 用模擬時間（**建議 false**，跟其他所有節點的 timestamp 基準保持一致） | false |

### 接線總覽（單顆相機，RGB+Info）

```
OnTick.outputs:tick ──► RunFrame.inputs:execIn
RunFrame.outputs:step ──► CreateRP.inputs:execIn
CreateRP.outputs:execOut ──┬─► RgbHelper.inputs:execIn
                            └─► InfoHelper.inputs:execIn
CreateRP.outputs:renderProductPath ──┬─► RgbHelper.inputs:renderProductPath
                                       └─► InfoHelper.inputs:renderProductPath
Context.outputs:context ──┬─► RgbHelper.inputs:context
                            └─► InfoHelper.inputs:context
```

**多顆相機時**：每一顆都必須有自己**獨立**的 `CreateRP` 節點，指向各自的 Camera Prim——絕不能共用同一個 `CreateRP` 餵給多組 Helper，否則所有 topic 會輸出同一張畫面。

### 設定值範例

```
CreateRP.inputs:cameraPrim     = ["/World/YourRobot/.../Camera_Color"]
RgbHelper.inputs:type          = "rgb"
RgbHelper.inputs:topicName     = "front_camera/image_raw"
RgbHelper.inputs:frameId       = "front_camera"
InfoHelper.inputs:topicName    = "front_camera/camera_info"
InfoHelper.inputs:frameId      = "front_camera"
```

### 驗證

```bash
ros2 topic hz /front_camera/image_raw
ros2 topic echo /front_camera/camera_info --once   # 確認 K 矩陣不是全 0
rviz2   # Image display 目視確認畫面內容
```

---

## 5. Graph：IMU

**目的**：發布 `sensor_msgs/Imu`。

### 節點清單與型別字串

| 節點別名 | 節點型別 |
|---|---|
| OnTick | `omni.graph.action.OnPlaybackTick` |
| Context | `isaacsim.ros2.bridge.ROS2Context` |
| QoS | `isaacsim.ros2.bridge.ROS2QoSProfile` |
| SimTime | `isaacsim.core.nodes.IsaacReadSimulationTime` |
| ReadIMU | `isaacsim.sensors.physics.IsaacReadIMU` |
| PublishIMU | `isaacsim.ros2.bridge.ROS2PublishImu` |

### IsaacReadIMU 輸入/輸出

| 欄位 | 說明 |
|---|---|
| `IMU Prim` (inputs:imuPrim) | prim relationship，必須是真正掛了 IMU 相關 Schema 的 prim（型別通常顯示為 `IsaacImuSensor`），不能隨便找個 Xform 填 |
| `Angular Velocity Vector` (outputs:angularVelocity) | 輸出 |
| `Linear Acceleration Vector` (outputs:linearAcceleration) | 輸出 |
| `Sensor Orientation Quaternion` (outputs:orientation) | 輸出 |

### ROS2PublishImu 輸入欄位

| 欄位 | 接誰 |
|---|---|
| `Exec In` | `ReadIMU.outputs:execOut` |
| `Angular Velocity` | `ReadIMU.outputs:angularVelocity` |
| `Linear Acceleration` | `ReadIMU.outputs:linearAcceleration` |
| `Orientation` | `ReadIMU.outputs:orientation` |
| `Context` / `Qos Profile` / `Timestamp` | 同上通用接法 |

### 驗證

```bash
ros2 topic echo /imu --once
# 車體靜止時：linear_acceleration.z ≈ 9.8，angular_velocity ≈ 0
```

---

## 6. Graph：差速控制（cmd_vel → 輪子）

**目的**：訂閱 `/cmd_vel`，驅動差速輪。

### 節點清單與型別字串

| 節點別名 | 節點型別 |
|---|---|
| OnTick | `omni.graph.action.OnPlaybackTick` |
| Context | `isaacsim.ros2.bridge.ROS2Context` |
| QoS | `isaacsim.ros2.bridge.ROS2QoSProfile` |
| SubTwist | `isaacsim.ros2.bridge.ROS2SubscribeTwist` |
| DiffController | `isaacsim.robot.wheeled_robots.DifferentialController` |
| ArtController | `isaacsim.core.nodes.IsaacArticulationController` |

### ROS2SubscribeTwist 輸出

| 欄位 | 型別 |
|---|---|
| `Angular Velocity` (outputs:angularVelocity) | vector3（只用得到 z 分量） |
| `Linear Velocity` (outputs:linearVelocity) | vector3（只用得到 x 分量） |
| `Exec Out` | execution |

### DifferentialController 輸入/輸出

| 欄位 | 說明 |
|---|---|
| `Wheel Radius` (inputs:wheelRadius) | 實測值，用輪子 bounding box 量出（見附錄 F） |
| `Wheel Distance` (inputs:wheelDistance) | 左右輪中心距，實測值 |
| `Desired Angular Velocity` (inputs:angularVelocity) | 接 `SubTwist` 拆出來的 z 分量 |
| `Desired Linear Velocity` (inputs:linearVelocity) | 接 `SubTwist` 拆出來的 x 分量 |
| `Velocity Command` (outputs:velocityCommand) | **輸出 2 元素陣列，慣例順序 `[left, right]`**，這是最容易接錯的地方，見下方警示 |

### IsaacArticulationController 輸入欄位

| 欄位 | 說明 |
|---|---|
| `Robot Path` (inputs:robotPath) | **必須是帶 `PhysicsArticulationRootAPI` 的 prim 路徑**，絕不能留空 |
| `Joint Names` (inputs:jointNames) | string 陣列，例如 `["joint_wheel_left", "joint_wheel_right"]`，**順序必須跟 Velocity Command 陣列順序一致** |
| `Velocity Command` (inputs:velocityCommand) | 接 `DiffController.outputs:velocityCommand` |
| `Exec In` | 接 `OnTick.outputs:tick` |

### ⚠️ 最隱蔽的陷阱：陣列索引錯位

如果你的圖裡用 `Get Array Index` 節點手動拆解/重組 `velocityCommand` 陣列（例如要餵給某個自訂順序），**務必確認每個 `Get Array Index` 的 `index` 欄位彼此不同**（0 和 1，不是兩個都設成 0）。這個錯誤不會報任何警告或錯誤訊息，車子只會表現出「方向錯亂」或「轉彎完全沒反應」，非常難憑肉眼發現，必須用程式碼直接印出每個節點的即時屬性值核對。

### 接線總覽

```
OnTick.outputs:tick ──┬─► SubTwist.inputs:execIn
                       └─► ArtController.inputs:execIn
SubTwist.outputs:execOut ──► DiffController.inputs:execIn
Context.outputs:context ──► SubTwist.inputs:context

SubTwist.outputs:linearVelocity(x分量)  ──► DiffController.inputs:linearVelocity
SubTwist.outputs:angularVelocity(z分量) ──► DiffController.inputs:angularVelocity

DiffController.outputs:velocityCommand ──► ArtController.inputs:velocityCommand
```

### 驗證

```bash
# 三層驗證，缺一不可
ros2 topic info /cmd_vel -v            # ROS2層：Isaac Sim 有沒有真的訂閱到
# OmniGraph層：Play狀態下直接讀節點屬性
python: node.get_attribute("inputs:robotPath").get()   # 絕不能是空字串
python: node.get_attribute("inputs:jointNames").get()  # 陣列長度須與velocityCommand一致
# 物理層：
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}" -r 10
ros2 topic echo /odom   # position.x 應持續遞增
```

---

## 附錄 A：官方選單快捷方式（不用手拉線）

NVIDIA 官方在 `Tools → Robotics → OmniGraph Controllers`（部分版本路徑是 `Tools → Robotics → ROS2 OmniGraphs`）底下提供了現成的圖產生精靈，選擇圖種類後只要填幾個參數，就能自動生成完整節點與接線，等同於本手冊前六節手拉的結果。可用的官方快捷方式包括：

| 快捷方式 | 對應本手冊章節 | 需要填的參數 |
|---|---|---|
| Differential Controller | 第 6 節 | Robot（Articulation Root prim）、左右輪 joint 名稱、Wheel Radius、Wheel Distance（若用官方 Robot Assets，預設值可在資產說明頁的 Wheeled Robots 區塊找到） |
| Joint Position Controller | （手臂/固定關節用，本手冊未涵蓋） | Robot、Joint Names |
| Joint Velocity Controller | 同上 | Robot、Joint Names |
| Open Loop Gripper Controller | 夾爪控制 | Parent Robot、Gripper Root |
| Odometry Publisher（ROS2 OmniGraphs 選單下） | 第 2 節 | Graph Path、Node Namespace（可選）、Articulation Root prim、Chassis prim |
| Camera（ROS2 OmniGraphs 選單下） | 第 4 節 | 相機 prim、要勾選的輸出型別（RGB / Depth / Camera Info） |

**注意事項（官方文件明確提醒）**：這些快捷方式不會檢查場景裡是否已經有功能重複的圖，也不會檢查是否已經有圖在控制同一台機器人——重複執行快捷方式會建立多組圖，必須自己確保場景裡沒有殘留/衝突的舊圖。這正好對應本系列踩過的坑：多次執行快捷方式或手動複製貼上節點，容易留下 `_01`、`_02` 尾碼的殘留節點群，造成同一個機器人被兩組邏輯同時控制。

用快捷方式生成後，建議照本手冊各節的「驗證」步驟走一遍，確認生成結果符合預期，而不是假設精靈產生的一定完全正確。

---

## 附錄 B：其他常見範例圖（來自官方教學）

### B.1 雙相機 + Transform Tree 範例（官方 ROS2 Transform Trees 教學）

官方教學示範了幫兩顆固定相機（`Camera_1`、`Camera_2`）建立 Transform Tree 的做法：在 `ROS2 Publish Transform Tree` 節點的 `Target Prims` 欄位，同時加入兩顆相機的 prim 路徑，這樣一張圖就能同時發布兩顆相機相對世界座標系的 TF，不需要每顆相機各自建一張圖。這跟本手冊第 2 節「靜態 TF」的做法完全一致，只是官方範例是拿相機當例子，你可以照樣把任意數量的感測器 prim 塞進同一個 `Target Prims` 陣列。

### B.2 Lidar 輸出 LaserScan 而非 PointCloud2

如果你的下游套件（例如某些 2D SLAM 或 Nav2 costmap 設定）只吃 2D `sensor_msgs/LaserScan` 而不是 3D `PointCloud2`，把第 3 節 `ROS2RtxLidarHelper` 節點的 `Type` (inputs:type) 欄位從 `point_cloud` 改成 `laser_scan` 即可，其餘節點與接線完全不變。

### B.3 用 Isaac Simulation Gate 控制個別 Publisher 的發布頻率

官方教學提到一個進階技巧：Camera Helper 節點內部會自動生成一個 `/Render/PostProcess/SDGPipeline` 子圖，這個子圖裡有 `Isaac Simulation Gate` 節點，可以針對「每一個 Publisher」個別設定「每隔 N 幀發布一次」，讓 RGB、Depth、Camera Info 三者用不同頻率發布（例如 RGB 30Hz、Depth 10Hz），藉此降低整體渲染負擔——這跟本系列第 7.9 節「效能不穩定」問題的其中一種解法對應：如果你不需要 Depth 那麼高頻率，調降它的 Simulation Gate 設定，能讓 GPU 資源更多分給其他重要的即時資料流。

### B.4 精確控制 Domain ID 的 Python 範例（官方 Standalone 教學）

官方文件提供了一段用 `og.Controller.edit()` 純程式碼建立 Clock 圖並精確指定 Domain ID 的範例，節點型別字串與本手冊第 1 節完全一致（`isaacsim.core.nodes.IsaacReadSimulationTime`、`isaacsim.ros2.bridge.ROS2Context`、`isaacsim.ros2.bridge.ROS2PublishClock`），差別只在於官方範例額外接了一個 `omni.graph.action.OnImpulseEvent` 節點取代 `On Playback Tick`，讓發布動作只在手動觸發 impulse 事件時才執行一次，而不是每幀自動發布——這對「需要精確控制發布時機」的除錯場景很有用（例如你想單步測試某個 Publisher，而不是讓它跟著模擬幀率狂發）。

---

## 附錄 C：完整節點型別字串速查表

| 功能 | 節點型別字串（Isaac Sim 4.x+） |
|---|---|
| 觸發源（每幀） | `omni.graph.action.OnPlaybackTick` |
| 觸發源（手動impulse） | `omni.graph.action.OnImpulseEvent` |
| ROS2 Context | `isaacsim.ros2.bridge.ROS2Context` |
| ROS2 QoS Profile | `isaacsim.ros2.bridge.ROS2QoSProfile` |
| 讀模擬時間 | `isaacsim.core.nodes.IsaacReadSimulationTime` |
| 推進一次模擬幀 | `isaacsim.core.nodes.IsaacRunOneSimulationFrame` |
| 建立渲染通道 | `isaacsim.core.nodes.IsaacCreateRenderProduct` |
| 發布 Clock | `isaacsim.ros2.bridge.ROS2PublishClock` |
| 計算里程計 | `isaacsim.core.nodes.IsaacComputeOdometry` |
| 發布 Odometry | `isaacsim.ros2.bridge.ROS2PublishOdometry` |
| 發布動態TF（手動數值） | `isaacsim.ros2.bridge.ROS2PublishRawTransformTree` |
| 發布靜態TF（自動走訪階層） | `isaacsim.ros2.bridge.ROS2PublishTransformTree` |
| RTX Lidar 發布 | `isaacsim.ros2.bridge.ROS2RtxLidarHelper` |
| 相機影像發布 | `isaacsim.ros2.bridge.ROS2CameraHelper` |
| 相機內參發布 | `isaacsim.ros2.bridge.ROS2CameraInfoHelper` |
| 相機內參發布（手動填K/P矩陣版） | `isaacsim.ros2.bridge.ROS2PublishCameraInfo` |
| 讀取IMU | `isaacsim.sensors.physics.IsaacReadIMU` |
| 發布IMU | `isaacsim.ros2.bridge.ROS2PublishImu` |
| 訂閱Twist | `isaacsim.ros2.bridge.ROS2SubscribeTwist` |
| 差速控制器 | `isaacsim.robot.wheeled_robots.DifferentialController` |
| 關節驅動控制器 | `isaacsim.core.nodes.IsaacArticulationController` |

> 這份表格會隨 Isaac Sim 版本更新，**若某個型別字串在你的版本裡建立失敗，第一步永遠是去 Window → Extensions 確認對應 extension（通常是 `isaacsim.ros2.bridge`）已啟用，第二步是直接在 Action Graph 編輯器的 Add Node 搜尋框打關鍵字，讓編輯器自動列出你這個版本實際可用的節點名稱**，比死記表格更可靠。

---

## 附錄 D：新舊命名空間對照

Isaac Sim 在版本演進過程中，把 ROS2/核心節點的命名空間從 `omni.isaac.*` 遷移到 `isaacsim.*`。如果你參考的是比較舊的教學文章或範例程式碼，看到下面左欄的寫法，換算成右欄即可：

| 舊命名空間（Isaac Sim ≤ 2023.x） | 新命名空間（Isaac Sim 4.x+） |
|---|---|
| `omni.isaac.ros2_bridge.*` | `isaacsim.ros2.bridge.*` |
| `omni.isaac.core_nodes.*` | `isaacsim.core.nodes.*` |
| `omni.isaac.wheeled_robots.*` | `isaacsim.robot.wheeled_robots.*` |
| `omni.isaac.range_sensor.*`（舊版IMU/Lidar讀取節點） | `isaacsim.sensors.physics.*` / `isaacsim.sensors.rtx.*` |

---

## 附錄 E：版本差異警示

- **Isaac Sim 6.0 起，TF 發布機制有結構性變動**：`ROS2 Publish Transform Tree` 不再自己內部走訪 USD 階層解析 prim，而是改成讀取一個新的 `Isaac Compute Transform Tree` 節點預先算好的 frame 資料。如果你是 6.0 以後的版本，第 2 節「靜態 TF」那段的節點清單需要額外插入這個新節點，官方文件有專門的「Migrating ROS2 Publish Transform Tree」遷移指南可以查。
- **Isaac Sim 4.1.0 起，`ROS2CameraHelper` 的 `camera_info` 輸出類型已棄用**，一律改用獨立的 `ROS2CameraInfoHelper` 節點（本手冊第 4 節已經是採用新做法）。
- 官方近期版本的 Nova Carter 範例場景，Odometry/TF 相關圖的結構也有調整（新增 `joint_states` 圖搭配 `robot_state_publisher` 發布 TF，而不是單一巨大的 transform_tree_odometry 圖），如果你參考官方 Nova Carter 範例場景的圖結構，不用假設跟本手冊第 2 節完全一樣，先展開實際看過再對照。

---

## 附錄 F：Python 一鍵生成範本

把第 1~6 節的節點清單/接線代入下面的通用模板，可以完全用程式碼生成，不用在 GUI 手拉：

```python
import omni.graph.core as og

def build_graph(graph_path, nodes, connects, values):
    try:
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                og.Controller.Keys.CREATE_NODES: nodes,
                og.Controller.Keys.CONNECT: connects,
                og.Controller.Keys.SET_VALUES: values,
            },
        )
        print(f"[OK] {graph_path}")
    except Exception as e:
        print(f"[ERROR] {graph_path}: {e}")

# 範例：Clock 圖
build_graph(
    "/World/ROS2_clock",
    nodes=[
        ("OnTick", "omni.graph.action.OnPlaybackTick"),
        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("QoS", "isaacsim.ros2.bridge.ROS2QoSProfile"),
        ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
    ],
    connects=[
        ("OnTick.outputs:tick", "PublishClock.inputs:execIn"),
        ("Context.outputs:context", "PublishClock.inputs:context"),
        ("QoS.outputs:qosProfile", "PublishClock.inputs:qosProfile"),
        ("SimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
    ],
    values=[
        ("Context.inputs:domainId", 42),
    ],
)

# 量測輪子半徑與輪距的輔助函式（第6節用）
from pxr import UsdGeom

def measure_wheel_radius(stage, wheel_prim_path):
    prim = stage.GetPrimAtPath(wheel_prim_path)
    bbox = UsdGeom.BBoxCache(0, ["default"]).ComputeWorldBound(prim).GetRange()
    return (bbox.GetMax()[2] - bbox.GetMin()[2]) / 2

def measure_wheel_distance(stage, left_wheel_path, right_wheel_path):
    bbox_cache = UsdGeom.BBoxCache(0, ["default"])
    left_center = bbox_cache.ComputeWorldBound(stage.GetPrimAtPath(left_wheel_path)).GetRange().GetMidpoint()
    right_center = bbox_cache.ComputeWorldBound(stage.GetPrimAtPath(right_wheel_path)).GetRange().GetMidpoint()
    return (left_center - right_center).GetLength()
```

其餘五張圖照本手冊第 2~6 節的節點清單/接線表，代入同樣的 `build_graph()` 呼叫模式即可批次生成。

---

## 使用建議

1. 先用附錄 A 的官方快捷方式生成一版基礎骨架，再對照本手冊第 1~6 節逐一檢查欄位值是否符合你的實際 prim 路徑——快捷方式省事，但仍需人工驗證。
2. 任何節點型別字串在你的版本裡找不到，先查附錄 D 的新舊命名空間對照，再查附錄 E 的版本差異警示，最後才考慮是不是自己記錯了。
3. 六張圖建立順序固定：Clock → Odometry/TF → Lidar → Camera → IMU → Control，跟另一份《Isaac Sim × ROS2 Action Graph 自駕車建置手冊》的方法論與陷阱清單搭配使用，這份是「精確欄位值查詢」，那份是「除錯方法論與踩坑記錄」。
