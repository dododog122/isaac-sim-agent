# Isaac Sim × ROS2 Action Graph 自駕車建置手冊

> 開發環境：Isaac Sim 4.5 + ROS2 Humble + RTAB-Map + Nav2
> 範例機器人：Nova Carter（Simple_Warehouse），但方法論設計為**機器人無關（robot-agnostic）**——核心是「如何探索任何一份陌生 USD 資產的 Stage 結構，找出可用的感測器與關節，並正確建立 Action Graph」，換到其他機器人（TurtleBot、Carter b0、自製機械臂底盤等）一樣適用。
> 本手冊由實際除錯過程整理而成，包含每一個踩過的坑與對應解法，可直接餵給 Isaac Sim Agent 作為執行依據。

---

## 目錄

1. [核心概念：Action Graph 的語言](#1-核心概念action-graph-的語言)
2. [環境前置檢查](#2-環境前置檢查)
3. [USD Stage 基礎知識：Layer、Prim、Schema 的關係](#3-usd-stage-基礎知識layerprimschema-的關係)
4. [機器人無關的資產探索方法論](#4-機器人無關的資產探索方法論)
5. [六張核心 Action Graph 詳解](#5-六張核心-action-graph-詳解)
6. [連線正確性驗證方法論](#6-連線正確性驗證方法論)
7. [已知陷阱清單（按發生頻率排序）](#7-已知陷阱清單)
8. [給 Isaac Sim Agent 的執行指引](#8-給-isaac-sim-agent-的執行指引)

---

## 1. 核心概念：Action Graph 的語言

在動手之前，必須先分清楚 Action Graph 裡兩種本質不同的「線」：

| 類型 | 外觀 | 意義 | 範例 |
|---|---|---|---|
| **執行流（Exec）** | 白色三角形接頭、粗白線 | 「先做這個，再做下一個」的**順序控制**，不帶資料 | `On Playback Tick.Tick → Node.Exec In` |
| **資料流（Data）** | 彩色圓形接頭、細灰線 | 「這個值傳給那個輸入」的**數值傳遞**，不會觸發任何動作 | `Context.Context`（紅褐）、`QoS.Qos Profile`（粉紫）、`float/vector`（綠） |

**關鍵規則**：
- 資料流的線本身不會「觸發」任何事，它只是管線，值會一直待在裡面。真正推動整張圖運作的是執行流，像時脈一樣一路點亮下去。
- 每張圖都需要一個觸發源，通常是 `On Playback Tick`（每一個模擬 frame 觸發一次）。**沒有按 Play，整張圖是死的，不管接線多正確都不會有任何 topic 出現。**
- 不同顏色的圓點代表不同資料型別，同色才能接：紅褐＝Context、粉紫＝QoS Profile、綠＝float/vector/string 等基本值。

### 每張 ROS2 Action Graph 的固定骨架

```
[On Playback Tick] ──exec──▶ [做事的節點] ──exec──▶ [ROS2 Publish/Subscribe 節點]
                                                            ▲        ▲
[ROS2 Context] ──────────────data(紅褐)────────────────────┘        │
[ROS2 QoS Profile] ───────────data(粉紫)──────────────────────────┘
```
`ROS2 Context` 和 `QoS Profile` 是「設定」用的資料，不需要每幀重算，靜態接進去即可。

---

## 2. 環境前置檢查

### 2.1 系統分離原則

- ROS2（Humble）用 **system Python**，不要用 conda。Isaac Sim 有自己的 Python runtime，也不要進 conda。
- 每次要用 ROS2 的 terminal，開頭先確認 prompt 沒有 `(base)` 或任何 conda env 名稱：
  ```bash
  conda deactivate
  source /opt/ros/humble/setup.bash
  ```
- `conda config --set auto_activate_base false` 設一次，避免每次開 terminal 都要手動 deactivate。

### 2.2 ROS_DOMAIN_ID 隔離（多人共用內網時必做）

同一個內網、預設 `ROS_DOMAIN_ID=0` 的所有機器會互相收到彼此的 topic。務必：
```bash
echo "export ROS_DOMAIN_ID=42" >> ~/.bashrc   # 團隊內約定一個獨立數字
source ~/.bashrc
ros2 daemon stop && ros2 daemon start
ros2 topic list   # 應只剩 /parameter_events, /rosout
```

**同時**，Isaac Sim 裡每張圖的 `ROS2 Context` 節點，`Domain Id` 欄位要手動設成同一個數字（例如 42），**不要依賴 `Use Domain ID Env Var`**——因為 Isaac Sim process 啟動當下讀到的環境變數是舊值，之後 terminal 端改 `ROS_DOMAIN_ID` 不會回頭影響已經在跑的 Isaac Sim。手動填值最保險。

### 2.3 apt source 衝突排查（如果 `apt update` 報 Signed-By 衝突）

常見於同時存在舊式 `.list`（keyring 路徑）與新式 `.sources`（deb822 內嵌 key）兩份定義同一個 repo：
```bash
grep -rl "packages.ros.org" /etc/apt/ 2>/dev/null
ls -la /etc/apt/sources.list.d/   # 檢查有無 ros2.list 與 ros2.sources 並存
sudo rm /etc/apt/sources.list.d/ros2.list   # 保留官方自動管理的 .sources，刪掉手動建的
sudo apt update
```

### 2.4 必要套件清單

```bash
sudo apt install ros-humble-desktop -y
sudo apt install ros-dev-tools -y
sudo apt install ros-humble-xacro ros-humble-navigation2 ros-humble-nav2-bringup -y
sudo apt install ros-humble-rtabmap-ros -y
```

---

## 3. USD Stage 基礎知識：Layer、Prim、Schema 的關係

這節是後面所有排查方法的地基。無論換到哪一台機器人，你面對的永遠是同一套 USD 概念系統，搞懂這五個名詞，就能自己看懂任何一份陌生資產。

### 3.1 Stage（舞台）vs Layer（圖層）vs Prim（物件節點）

| 概念 | 是什麼 | 類比 |
|---|---|---|
| **Stage** | 目前開啟的整個場景，是所有 Layer 疊加運算後的**最終結果** | 一份合成好的圖片 |
| **Layer** | 一個實際存在硬碟上的 `.usd`/`.usda` 檔案，可以互相 reference／sublayer | PSD 檔裡的一個圖層 |
| **Prim**（Primitive） | Stage 裡的一個節點，可能是 Xform（純空間容器）、Mesh（幾何體）、Camera、Material 等 | 圖層裡的一個物件 |

一個機器人資產常常是「外層 USD reference 了好幾層別的 USD」疊出來的（例如 `nova_carter.usd` 本身又 reference 了 `rsd455.usd` 這種感測器資產）。這解釋了為什麼在 Stage 樹裡看到的 prim，實際定義可能來自完全不同的來源檔案——**你在 Stage 樹裡操作的永遠是「合成後的結果」**，如果想知道某個 prim 原始定義在哪個檔案，要看它的 `References`／`Payload` 屬性（Property 面板的 `References` 區塊，或 `prim.GetPrimStack()`）。

```python
# 追查某個 prim 的定義來源（來自哪個 layer/檔案）
prim = stage.GetPrimAtPath("/Root/nova_carter/chassis_link/rsd455")
for spec in prim.GetPrimStack():
    print(spec.layer.identifier)
```

### 3.2 Xform、Mesh、Camera、Sensor 只是「型別」，型別不等於「功能」

一個 prim 的**型別**（`prim.GetTypeName()`）只說明它「是什麼種類的物件」，不代表它「有沒有實際功能」：

- `Xform`：純空間容器/座標系，可以有子節點，本身不渲染任何東西
- `Mesh`：幾何體，通常是視覺外觀（給人看的模型），**不會**自動具備物理或感測功能
- `Camera`：USD 內建型別，具備相機該有的內建屬性（焦距、光圈等），**只要型別是 Camera，Isaac Sim 的 Render Product 機制就能抓到它**
- 感測器（Lidar／IMU）：通常不是獨立型別，而是在某個 prim 上掛了額外的 **API Schema**（見 3.3）

**血淋淋的教訓**：資產裡任何一個 prim 的**名字**看起來多像感測器（`hawk`、`lidar_mount`、`XT32`）都不代表它真的有用——很多資產只做了「外觀佔位」，機器人設計者預留了視覺模型和空間位置，但沒有掛上真正的感測器功能。唯一可靠的判斷方式是檢查**型別**與**Schema**，絕不能只看名字。

### 3.3 API Schema：功能是「掛」上去的，不是「長」出來的

USD 的一大特色是 **Applied API Schema**——一個 prim 的核心型別（Xform/Mesh/Camera）之外，可以額外「掛」上一組或多組功能性屬性，讓同一個 prim 同時具備多種角色。這就是為什麼同一個 prim 可能同時是 Mesh + RigidBody + Collision：

```python
from pxr import UsdPhysics

prim.HasAPI(UsdPhysics.RigidBodyAPI)          # 這個 prim 有沒有物理剛體行為
prim.HasAPI(UsdPhysics.CollisionAPI)          # 有沒有碰撞形狀
prim.HasAPI(UsdPhysics.ArticulationRootAPI)   # 是不是一個可動關節結構的根節點
prim.GetAppliedSchemas()                       # 列出所有掛載的 schema，不用一個個猜
```

同理，**IMU 感測器**在 Isaac Sim 裡常常是一個 `Xform` 掛了 `IsaacImuSensor` 相關 schema（型別可能直接顯示為 `IsaacImuSensor`，視版本而定）；**Lidar** 則常常是掛在 `Camera` 型別 prim 上的額外 RTX Lidar schema（這也是為什麼 Isaac Sim 的 Lidar 相關節點欄位常常寫著 `Camera Prim`——因為底層真的就是一個 Camera prim 外加感測器 schema）。

### 3.4 Xform 的「父子座標系」與 world / local transform

每個 `Xform` 節點都有自己的座標系，子節點的座標永遠是**相對於父節點**（local transform）。而你在 Viewport 裡看到的位置、或用 `ComputeLocalToWorldTransform` 算出來的，是把從根節點到這個 prim 一路的所有 local transform **連乘**之後的結果（world transform）。

這個概念是 4.4 節「自建感測器」時最容易出錯的地方：**世界座標不能直接塞進 local transform 欄位**，必須先做 `world_matrix × parent_world_matrix⁻¹` 才能還原成正確的 local 座標（詳細程式碼見 4.4）。

### 3.5 ArticulationRootAPI 與 Joint：機器人「能動」的骨架

一個可動的機器人，物理上會有：

- 一個 prim（通常是機器人根節點）掛著 `UsdPhysics.ArticulationRootAPI`，告訴物理引擎「這整棵樹是一個關節結構，要一起解算」
- 一串 `RigidBodyAPI` prim（各個連桿/輪子），各自代表一個剛體
- 一串 `PhysicsJoint`（Revolute/Prismatic/Fixed），每個 Joint 用 `body0`／`body1` 兩個 relationship 指定它連接哪兩個剛體

**任何機器人**（不限 Nova Carter），要建 Control Graph 之前，第一件事永遠是先找出真正的 Articulation Root 和 Joint 清單，而不是憑猜測填路徑：

```python
from pxr import UsdPhysics, Usd

# 1. 找 Articulation Root（Articulation Controller 的 Robot Path 要填這個）
roots = [p.GetPath() for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]

# 2. 列出所有 RigidBody（確認剛體數量與結構是否符合預期）
def find_rigid_bodies(root_path):
    root = stage.GetPrimAtPath(root_path)
    return [p.GetPath() for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]

# 3. 列出所有 Joint 與其連接關係（找出真正的輪子關節名稱）
def dump_joints(root_path):
    root = stage.GetPrimAtPath(root_path)
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim)
            print(prim.GetPath(), "body0=", joint.GetBody0Rel().GetTargets(),
                  "body1=", joint.GetBody1Rel().GetTargets())
```

這三個函式**對任何機器人資產都通用**——不管是 Nova Carter、TurtleBot、還是自製的四輪/差速/履帶車，永遠用同一套方法找出骨架結構，不需要事先知道任何 prim 命名慣例。

---

## 4. 機器人無關的資產探索方法論

拿到一份全新的機器人 USD（不管來源是 Isaac Sim 內建資產庫、Asset Store 手動加入、還是同事給的檔案），在建任何 Action Graph 之前，先照這個順序探索一遍，而不是憑資產名稱或說明文件的描述就假設它「應該有什麼」。

### 4.1 標準探索流程（五步）

```python
import omni.usd
from pxr import UsdPhysics, UsdGeom, Usd

stage = omni.usd.get_context().get_stage()
robot_root = "/World/YourRobotName"   # 换成实际根节点路径

# Step 1：完整遞迴列出整棵樹的型別，先建立全貌認知
def print_full_tree(prim_path, depth=0, max_depth=6):
    if depth > max_depth:
        return
    prim = stage.GetPrimAtPath(prim_path)
    print("  " * depth + f"{prim.GetPath()} - {prim.GetTypeName()}")
    for child in prim.GetAllChildren():
        print_full_tree(child.GetPath(), depth + 1, max_depth)

print_full_tree(robot_root)

# Step 2：篩出所有真正的 Camera 型別 prim（不看名字，只看型別）
cameras = [p.GetPath() for p in Usd.PrimRange(stage.GetPrimAtPath(robot_root))
           if p.GetTypeName() == "Camera"]
print("可用相機：", cameras)

# Step 3：篩出所有帶物理/感測器相關 Schema 的 prim
for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_root)):
    schemas = prim.GetAppliedSchemas()
    if schemas:
        print(prim.GetPath(), "-", schemas)

# Step 4：找 Articulation Root 與所有 Joint（見 3.5）
roots = [p.GetPath() for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
print("Articulation Root：", roots)

# Step 5：確認每個候選 prim 的真實世界座標（避免後續 Action Graph 填錯位置）
def get_world_transform(prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
    return m.ExtractTranslation(), m.ExtractRotationQuat()
```

### 4.2 判斷一個候選 prim「能不能用」的檢查清單

拿到任何一個看起來像感測器的 prim，依序確認：

- [ ] `prim.GetTypeName()` 是否為 `Camera`，或型別/Schema 名稱裡有 `Imu`／`Lidar`／`RtxSensor` 等關鍵字
- [ ] `prim.GetAppliedSchemas()` 是否有掛任何感測器相關 API
- [ ] 是否有子節點只是 `Mesh`（純視覺模型，本身無功能，但可能底下或旁邊真正藏著功能 prim，需要繼續往下挖，不要看到第一層是 Mesh 就放棄）
- [ ] 用 `get_world_transform()` 確認座標合理（不是全 0、不是明顯偏離機器人本體的位置）

### 4.3 案例記錄：一次實際探索的完整過程（保留作為範例，非通用結論）

以下是針對某台 Nova Carter 資產的一次實際探索記錄，用來示範上述方法論怎麼應用，**結論僅適用於那一份資產／那次匯入的版本，換一份資產、換一個版本都可能不同，不能當作「Nova Carter 都是這樣」的通用假設**：

1. 資產原生的 `chassis_link/Carter_Sen_Pos_Ctrl_Doc/` 底下有 `hawk`、`RPLidar_S2E_02`、`XT32` 等 prim，經型別檢查後確認只是 `Xform`／`Mesh`，沒有掛任何感測器 Schema，純粹是外觀佔位。
2. 這台機器人上另外**手動從 Asset Browser 加入了一顆 RealSense D455**（`rsd455`），並非原始 Nova Carter 資產內建。往下 Traverse 這顆手動加入的資產，發現它本身是完整功能版，內部有：
   ```
   rsd455/RSD455/Camera_Pseudo_Depth              - Camera（深度）
   rsd455/RSD455/Camera_OmniVision_OV9782_Color   - Camera（RGB彩色）
   rsd455/RSD455/Camera_OmniVision_OV9782_Left    - Camera（左紅外線）
   rsd455/RSD455/Camera_OmniVision_OV9782_Right   - Camera（右紅外線）
   rsd455/RSD455/Imu_Sensor                        - IsaacImuSensor（內建IMU）
   ```
3. 因為 Nova Carter 主體本身沒有可用的 Lidar，另外用 `IsaacSensorCreateRtxLidar` 指令自建了一顆，並用 3.4 節的 world→local 轉換方法，定位到原本 `XT32`（外觀佔位模型）的位置。

**這個案例真正的通用教訓是方法，不是結論**：拿到任何機器人資產，不要相信名字、不要相信「這個型號應該內建什麼」的先驗知識，一律用 4.1 的五步流程實際跑一遍，才知道這一份資產、這次加入的組合，到底有什麼可用。

### 4.4 自建感測器的標準流程（當探索後確認資產缺失時）

如果 4.1～4.3 的探索流程跑完，確認某類感測器（例如 Lidar）在這份資產裡完全找不到可用的，可以自己建立並精確定位到參考位置：

```python
import omni.usd
import omni.kit.commands
from pxr import Gf, UsdGeom, Usd

stage = omni.usd.get_context().get_stage()

def get_world_transform(prim_path):
    prim = stage.GetPrimAtPath(prim_path)
    xform = UsdGeom.Xformable(prim)
    m = xform.ComputeLocalToWorldTransform(0)
    return m.ExtractTranslation(), m.ExtractRotationQuat()

def world_to_local(world_translate, world_quat, parent_path):
    """世界座標轉成相對於 parent 的 local 座標 —— 這一步絕對不能省略！"""
    parent_prim = stage.GetPrimAtPath(parent_path)
    parent_world_matrix = UsdGeom.Xformable(parent_prim).ComputeLocalToWorldTransform(0)
    parent_world_inv = parent_world_matrix.GetInverse()

    world_matrix = Gf.Matrix4d()
    world_matrix.SetRotate(Gf.Rotation(world_quat))
    world_matrix.SetTranslateOnly(Gf.Vec3d(world_translate))

    local_matrix = world_matrix * parent_world_inv
    return local_matrix.ExtractTranslation(), local_matrix.ExtractRotationQuat()

def force_set_transform_local(prim_path, world_translate, world_quat, parent_path):
    prim = stage.GetPrimAtPath(prim_path)
    local_t, local_q = world_to_local(world_translate, world_quat, parent_path)
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(local_t))
    xform.AddOrientOp(precision=UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(local_q))

# 建立 RTX Lidar
omni.kit.commands.execute(
    "IsaacSensorCreateRtxLidar",
    path="/front_3d_lidar",
    parent="/Root/nova_carter/chassis_link",
    config="Example_Rotary",
)

# 建立 IMU
omni.kit.commands.execute(
    "IsaacSensorCreateImuSensor",
    path="/imu_sensor",
    parent="/Root/nova_carter/chassis_link",
)
```

---

## 5. 六張核心 Action Graph 詳解（以 Nova Carter 案例走過完整流程）

> 以下沿用 4.3 案例裡的實際 prim 路徑作為範例，換到其他機器人時，把路徑換成你依照第 4 章方法論探索出來的實際結果即可，接線邏輯與節點種類是通用的。

### 4.1 ROS2_clock

**目的**：發布模擬時間到 `/clock`，讓所有其他節點的 timestamp 同步。**必須最先建立**，否則之後 RTAB-Map / Nav2 會因為 timestamp 對不上而 timeout。

| 節點 | 作用 |
|---|---|
| `On Playback Tick` | 觸發源 |
| `ROS2 Context` | Domain ID 手動設定（見 2.2） |
| `ROS2 QoS Profile` | 品質設定，預設值即可 |
| `Isaac Read Simulation Time` | 讀「模擬時間」而非「真實時間」，這點決定了之後所有 timestamp 對齊的基準 |
| `ROS2 Publish Clock` | 發布 `/clock` |

**接線**：
```
Tick → PublishClock.Exec In
Context.Context → PublishClock.Context
QoS.QosProfile → PublishClock.Qos Profile
SimTime.SimulationTime → PublishClock.Time Stamp
```

**驗證**：
```bash
ros2 topic hz /clock
```
應穩定輸出，數值持續遞增。**同時用這個指令判斷系統負載**：如果 `/clock` 本身標準差很大（例如 std dev > 0.05s），代表整個模擬引擎超載，不是某張特定圖的問題（見 7.9）。

---

### 4.2 ROS2_lidar

| 節點 | 作用 |
|---|---|
| `On Playback Tick` | 觸發源 |
| `Isaac Run One Simulation Frame` | 強制推進一次物理/渲染運算，確保等一下抓的畫面是最新的 |
| `ROS2 Context` | 同一組 Domain 設定 |
| `Isaac Create Render Product` | 幫指定 prim 開一條「渲染輸出通道」——Lidar/Camera 底層共用此機制，欄位名叫 `Camera Prim` 但可以指向 Lidar |
| `ROS2 RTX Lidar Helper` | 讀取 Render Product 資料，包裝成 `sensor_msgs/PointCloud2` |

**接線**：
```
Tick → RunFrame.Exec In
RunFrame.Step → CreateRP.Exec In
CreateRP.Exec Out → LidarHelper.Exec In
CreateRP.Render Product Path → LidarHelper.Render Product Path
Context.Context → LidarHelper.Context
```

**設定**：`Camera Prim` = `/Root/nova_carter/chassis_link/front_3d_lidar`

**驗證**：
```bash
ros2 topic hz /front_3d_lidar/lidar_points
ros2 topic echo /front_3d_lidar/lidar_points --once   # 確認 width > 0，不是空幀
```
健康標準：頻率穩定（std dev < 0.001），width 有實際點數（例如 12261）。

**⚠️ 陷阱**：實際發布出來的 `frame_id` 不一定等於你填的 prim 名稱（本例中 prim 叫 `front_3d_lidar`，但 `echo` 出來 `frame_id: sim_lidar`）。**永遠以 `ros2 topic echo` 印出的實際內容為準**，不要假設等於你填的欄位值，之後 Rviz2 的 Fixed Frame、TF 查詢都要用這個實際值。

---

### 4.3 ROS2_camera（每顆相機獨立一組）

| 節點 | 作用 |
|---|---|
| `Isaac Create Render Product` | 每顆相機各自獨立一個，指向各自的 Camera Prim |
| `ROS2 Camera Helper` | 發布 `sensor_msgs/Image` |
| `ROS2 Camera Info Helper` | 發布相機內參（焦距、畸變係數）——**RTAB-Map 做立體幾何運算必需，不可省略** |

**⚠️ 最容易犯的錯**：多顆相機**絕不能共用同一個 `Isaac Create Render Product`**。每顆必須各自獨立一份，指向各自的 Camera Prim，否則多個 topic 會輸出同一張畫面。

**接線**（單顆為例，其餘複製同樣結構）：
```
RunFrame.Step → CreateRP.Exec In
CreateRP.Exec Out → CamHelper.Exec In  同時 → InfoHelper.Exec In
CreateRP.Render Product Path → CamHelper.RP Path  同時 → InfoHelper.RP Path
Context.Context → CamHelper.Context  同時 → InfoHelper.Context
```

**驗證**：
```bash
ros2 topic hz /front_camera_0/image_raw
rviz2   # Image display 切著看，確認畫面內容確實不同（排除共用 render product 的錯誤）
```

**效能備忘**：頻率不穩定（std dev 大、min/max 差距懸殊）時，先跑 `ros2 topic hz /clock` 對照。如果 `/clock` 本身也在抖，這是**渲染負載問題**不是 Graph 邏輯問題，解法見 7.9，不要在 Graph 接線上鑽牛角尖。

---

### 4.4 ROS2_imu

| 節點 | 作用 |
|---|---|
| `Isaac Read IMU Node` | 讀取角速度、線加速度、姿態四元數 |
| `ROS2 Publish Imu` | 發布 `sensor_msgs/Imu` |

**接線**：
```
Tick → ReadIMU.Exec In
ReadIMU.Exec Out → PublishIMU.Exec In
ReadIMU.Angular Velocity Vector → PublishIMU.Angular Velocity
ReadIMU.Linear Acceleration Vector → PublishIMU.Linear Acceleration
ReadIMU.Sensor Orientation Quaternion → PublishIMU.Orientation
Context / QoS / SimTime → 對應接口
```

**設定**：`IMU Prim` 指向真正的 `IsaacImuSensor` 型別 prim（依第 4 章方法論探索出來的實際路徑；本案例是手動加入的 `rsd455/RSD455/Imu_Sensor`，見 4.3）。

**驗證**：
```bash
ros2 topic echo /imu --once
```
車靜止時：`linear_acceleration.z ≈ 9.8`（重力），`angular_velocity ≈ 0`。全部是 0 代表 prim 路徑沒填對。

---

### 4.5 ROS2_odom_tf

這是定位/導航的地基，也是最容易踩坑的一張圖。

| 節點 | 作用 |
|---|---|
| `Isaac Compute Odometry Node` | 依 chassis prim 的位移，反推里程計數值 |
| `ROS2 Publish Odometry` | 發布 `/odom`（純數值訊息，**不會**自動產生 TF！） |
| `ROS2 Publish Raw Transform Tree` | 發布**動態**變化的 TF：`odom → base_link`，數值直接來自 Compute Odometry |
| `ROS2 Publish Transform Tree` | 發布**固定**的 TF：走訪 `Parent Prim → Target Prims` 之間的空間關係（例如各感測器相對車體的偏移） |

**⚠️ 關鍵區分**：`Raw Transform Tree` 吃的是**手動塞入的數值**（Translation/Rotation 接口）；`Transform Tree`（無 Raw）吃的是 **Parent Prim / Target Prims 兩個路徑欄位**，自動走訪 USD 階層算出固定變換。兩者用途完全不同，不要混用或誤以為是重複節點。

**接線（Raw，動態 odom→base_link）**：
```
Tick → ComputeOdom.Exec In
ComputeOdom.Exec Out → PublishOdom.Exec In  同時 → PublishRawTF.Exec In
ComputeOdom.{AngularVel, LinearVel, Orientation, Position} → PublishOdom 對應接口
ComputeOdom.Position → PublishRawTF.Translation
ComputeOdom.Orientation → PublishRawTF.Rotation
```

**接線（固定，base_link→各感測器）**：
```
Tick → PublishTransformTree.Exec In
Parent Prim = /Root/nova_carter/chassis_link
Target Prims = [front_3d_lidar, front_camera_0~3, imu_sensor]  # 陣列
```

**設定**：`Chassis Prim` = `/Root/nova_carter/chassis_link`

**驗證（分層驗證，缺一不可）**：
```bash
ros2 topic echo /odom --once           # 檢查 frame_id / child_frame_id 是否符合預期
ros2 topic list | grep tf              # 確認 /tf 真的存在（不是只有 /odom）
ros2 run tf2_ros tf2_echo odom base_link          # 驗證動態鏈
ros2 run tf2_ros tf2_echo base_link front_3d_lidar # 驗證固定鏈（感測器分支）
ros2 run tf2_tools view_frames          # 產生 frames.pdf，肉眼確認整棵樹完整
```

**⚠️ 常見錯誤模式**：
1. `/odom` 正常但 `/tf` 完全是空的（`view_frames` 回傳 `frame_yaml='[]'`）→ 代表 `ROS2 Publish Raw Transform Tree` 沒有真正被觸發或 `Parent/Child Frame Id` 欄位是空的（這兩個是**手動文字輸入**，不會自動抓）。
2. `tf2_echo odom base_link` 正常，但 `base_link → 感測器` 全部缺失 → `ROS2 Publish Transform Tree` 的 `Target Prims` 陣列是空的，用程式碼直接檢查/覆蓋比在 GUI 用眼睛判斷可靠：
   ```python
   node = og.Controller.node(node_path)
   node.get_attribute("inputs:parentPrim").set(["/Root/nova_carter/chassis_link"])
   node.get_attribute("inputs:targetPrims").set([...])
   ```
3. 實際 `child_frame_id` 可能不是預設猜測的 `base_link`，也可能是 `chassis_link`（取決於節點內部命名邏輯的版本差異）——**永遠先 `echo` 一次確認實際名稱，再拿去做後續 tf2_echo 查詢**，不要憑印象假設。

---

### 4.6 ROS2_control（cmd_vel → 輪子，最容易出隱藏 bug 的一張圖）

| 節點 | 作用 |
|---|---|
| `ROS2 Subscribe Twist` | 訂閱 `/cmd_vel`，拆成 Angular/Linear Velocity |
| `Scale To/From Stage Units` + `Break 3-Vector` | 單位換算 + 拆出需要的分量（linear.x, angular.z） |
| `Differential Controller` | 把「線速度+角速度」換算成左右輪各自的角速度，輸出 2 元素陣列（慣例順序 `[left, right]`） |
| `Articulation Controller` | 把速度命令送進物理引擎驅動關節 |

**必要參數（务必實測量出，不要用猜的）**：
```python
# Wheel Radius：量輪子 bounding box 的 z 軸範圍
bbox = UsdGeom.BBoxCache(0, ["default"]).ComputeWorldBound(wheel_prim).GetRange()
radius = (bbox.GetMax()[2] - bbox.GetMin()[2]) / 2

# Wheel Distance：量左右輪中心點距離
distance = (left_wheel_center - right_wheel_center).GetLength()
```

**設定**：
```
Robot Path  = /Root/nova_carter    # 必須是帶 PhysicsArticulationRootAPI 的 prim，用下面指令找
Joint Names = ["joint_wheel_left", "joint_wheel_right"]
```
找 Articulation Root 的正確路徑：
```python
for prim in stage.Traverse():
    if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
        print(prim.GetPath())
```

**驗證（三層驗證，每層都要獨立確認，不能只看最終結果）**：
```bash
# 1. ROS2 層：訊息真的送達了嗎
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}" -r 10
ros2 topic info /cmd_vel -v   # 檢查 Subscription count = 1，且 node name 是你的 Articulation graph

# 2. Isaac Sim 內部：每一節資料流是否正確傳遞（Play 狀態下即時查）
```
```python
# Subscribe Twist 輸出
node.get_attribute("outputs:linearVelocity").get()   # 應為 [0.3, 0, 0]

# Differential Controller 輸出
node.get_attribute("outputs:velocityCommand").get()  # 應為 2 元素，如 [v_left, v_right]

# Articulation Controller 輸入
node.get_attribute("inputs:robotPath").get()          # 絕不能是空字串！
node.get_attribute("inputs:jointNames").get()          # 陣列長度須與 velocityCommand 一致
node.get_attribute("inputs:velocityCommand").get()
```
```bash
# 3. 物理層：車真的動了嗎（比肉眼看 Viewport 更客觀）
ros2 topic echo /odom   # position.x 應持續遞增（前進）；angular.z 打指令時 orientation 應持續變化（轉彎）
```

**驗證：轉彎方向與差速**：
```bash
# 純轉彎，正值應為逆時針(左轉)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.5}}" -r 10
# 前進+轉彎同時，應走弧線而非直線或原地打轉
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.3}}" -r 10
```

---

## 6. 連線正確性驗證方法論

這是本次除錯過程中最重要的心得：**不要只看最終行為（車有沒有動），要分層驗證每一段資料流**。從 ROS2 topic 層 → OmniGraph 節點屬性層 → USD Stage 結構層 → 物理引擎輸出層，任何一層斷掉，最終行為都會顯示「不正常」，但原因可能完全不同。

### 5.1 通用四步驗證法

對任何一張新建的 Graph，依序做：

1. **Topic 存在性**：`ros2 topic list | grep <關鍵字>`
2. **Topic 健康度**：`ros2 topic hz <topic>`（頻率穩定性）+ `ros2 topic echo <topic> --once`（內容非空、非零）
3. **節點屬性即時值**：用 `og.Controller.node(path).get_attribute(name).get()` 直接讀該節點在 Play 狀態下的即時輸入/輸出值，比在 GUI 用眼睛判斷「線有沒有接對」可靠得多
4. **物理/幾何層驗證**：如果涉及空間變換（感測器位置、TF），額外用 `ComputeLocalToWorldTransform` 反查，確認寫入的座標跟預期一致

### 5.2 節點屬性快速掃描模板（強烈建議寫成常駐工具）

```python
import omni.graph.core as og

def dump_graph(graph_path, keyword_filter=None):
    """列出一張 Graph 底下所有節點的所有屬性，keyword_filter 可過濾節點名稱"""
    graph = og.Controller.graph(graph_path)
    if graph is None:
        print(f"[NOT FOUND] {graph_path}")
        return
    for node in graph.get_nodes():
        path = node.get_prim_path()
        if keyword_filter and keyword_filter not in path:
            continue
        print(f"--- {path} ---")
        for attr in node.get_attributes():
            name = attr.get_name()
            try:
                val = attr.get()
            except Exception:
                continue  # 有些屬性尚未 evaluate，讀取會拋錯，跳過即可
            print(f"  {name} = {val}")

def list_all_graphs():
    for g in og.get_all_graphs():
        print(g.get_path_to_graph())
```

### 5.3 USD 結構驗證模板

```python
import omni.usd
from pxr import UsdPhysics, UsdGeom, Usd

stage = omni.usd.get_context().get_stage()

def find_articulation_roots():
    return [p.GetPath() for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]

def find_rigid_bodies(root_path):
    root = stage.GetPrimAtPath(root_path)
    return [p.GetPath() for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]

def dump_joints(root_path):
    root = stage.GetPrimAtPath(root_path)
    for prim in Usd.PrimRange(root):
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim)
            print(prim.GetPath(), "body0=", joint.GetBody0Rel().GetTargets(),
                  "body1=", joint.GetBody1Rel().GetTargets())

def print_full_tree(prim_path, depth=0):
    prim = stage.GetPrimAtPath(prim_path)
    print("  " * depth + f"{prim.GetPath()} - {prim.GetTypeName()}")
    for child in prim.GetAllChildren():
        print_full_tree(child.GetPath(), depth + 1)
```

---

## 7. 已知陷阱清單

按照實際踩坑頻率與排查難度排序，**建立新專案時可以直接對照此清單預先避開**。

### 7.1 apt source 重複定義（新式 `.sources` + 舊式 `.list` 並存）
症狀：`E: Conflicting values set for option Signed-By`
排查：`grep -rl "packages.ros.org" /etc/apt/`，`ls -la /etc/apt/sources.list.d/`
解法：只保留一份（優先保留官方自動管理的 `.sources`）

### 7.2 conda 汙染 ROS2 環境
症狀：`ros2: command not found`，即使 ROS2 已安裝
排查：`which python3`、`conda env list`、prompt 是否顯示 `(base)`
解法：`conda deactivate`，`conda config --set auto_activate_base false`

### 7.3 ROS_DOMAIN_ID 不一致（Isaac Sim 端與 terminal 端各說各話）
症狀：Isaac Sim 明明在跑，`ros2 topic list` 卻是空的，或收到「別人的」topic
排查：`echo $ROS_DOMAIN_ID`，检查 `ROS2 Context` 節點的 `Domain Id` 欄位實際值
解法：兩邊手動設成同一個值，不要依賴 env var 自動同步（Isaac Sim process 啟動時讀到的是舊值）

### 7.4 世界座標誤當成 local 座標寫入（造成座標值加倍）
症狀：`ComputeLocalToWorldTransform` 讀出的世界座標，直接塞進子 prim 的 `AddTranslateOp`，結果因為父層 transform 被疊加了兩次，位置出現規律性的加倍偏移
解法：務必先做 `world_matrix × parent_world_matrix⁻¹` 轉換成 local 座標再寫入（見 4.4 的 `world_to_local`）

### 7.5 XformCommonAPI 精度/相容性靜默失敗
症狀：`Could not determine xform ops for incompatible xformable` 警告，之後讀回座標全部相同（卡在建立時的預設值，沒有真的套用成功）
解法：改用 `xform.ClearXformOpOrder()` + `AddTranslateOp(precision=PrecisionDouble)` + `AddOrientOp(precision=PrecisionDouble)` 手動指定精度，繞過相容性檢查；**每次 Set() 後立刻重新 ComputeLocalToWorldTransform 讀回驗證**，不要只看 print 出來的「要求值」

### 7.6 陣列型輸入欄位長度不匹配或索引重複（最隱蔽的一類 bug）
症狀 A：`Incompatible size of velocity tensor... expected 6, received 12 with shape (2,6)` —— 這類 physx tensor 錯誤有時是**背景服務的無害雜訊**（即使沒有 Control Graph 也會出現），用「重啟前後是否一致」+「實際功能是否受影響」判斯，不要盲目為了消除警告而重建整個 USD
症狀 B：兩個 `Get Array Index` 節點意外都設成 `index=0`，導致 `Velocity Command = [v0, v0]` 而非 `[v0, v1]`，左右輪拿到相同速度，表現為方向錯亂或轉彎失效
排查：逐一印出每個 `Get Array Index` 的 `inputs:index`，逐一印出每個 `Make Array` 的所有 input 來源
解法：務必確保陣列建構節點的索引彼此不重複，且與對應的 Joint Names 陣列順序完全一致（`velocityCommand[i]` 必須對應 `jointNames[i]`）

### 7.7 Articulation Controller 的 robotPath 為空字串
症狀：所有前置節點（Subscribe Twist、Differential Controller）數值都正常，車子卻完全不動
排查：直接印出 `inputs:robotPath`，**空字串很容易在 GUI 裡被忽略**，肉眼不容易發現
解法：明確設成 Articulation Root 的完整路徑（用 6.9 的方法先確認該路徑）

### 7.8 手動設定的 joint Drive 殘留值與 Action Graph 動態命令衝突
症狀：懷疑是 Action Graph 驅動車子移動，但其實是之前在 Property 面板手動測試時留下的固定 `targetVelocity` 值在作用；當時方向恰好相反造成誤判
排查：
```python
for attr in joint_prim.GetAttributes():
    if "drive" in attr.GetName().lower() or "target" in attr.GetName().lower():
        print(attr.GetName(), attr.Get())
```
解法：測試 Action Graph 前，先把所有手動殘留的 Drive 屬性歸零，確保觀察到的行為純粹來自 Graph 本身

### 7.9 渲染負載造成的頻率不穩定，誤判成邏輯錯誤
症狀：Camera/Lidar topic 頻率忽快忽慢、標準差很大
排查：**先看 `/clock` 本身是否也在抖**——如果 `/clock` 標準差也很大（同樣的系統性抖動），代表是 GPU/渲染管線超載，不是這張圖接錯
解法：降低 Viewport 渲染模式（`RTX Real-Time` → `Storm`）、降低 Camera Helper 的解析度、確認同時運行的 Graph 數量是否超出硬體負擔

### 7.10 資產本身只有「外觀模型」沒有真正的感測器 API
症狀：Stage 樹裡看到 `lidar`、`hawk`、`camera` 等名稱很像感測器的 prim，接進 Action Graph 卻完全沒有輸出
排查：`prim.GetTypeName()` 確認實際型別，不要只看名字；`prim.HasAPI(...)` 確認有沒有對應 schema
解法：往下層繼續 Traverse（很可能藏在更深的巢狀結構裡，如 `rsd455/RSD455/`），或自行建立真正的感測器 prim

### 7.11 UI 層 crash 導致 Graph 沒有真正寫入 Stage
症狀：`RuntimeError: Accessed invalid null prim` 或類似 UI 層錯誤發生後，以為 Graph 建好了，實際上檔案重啟後完全消失
排查：`for g in og.get_all_graphs(): print(g.get_path_to_graph())` 逐一核對是否所有預期的 Graph 都真實存在
解法：UI crash 後不要信任畫面顯示，一律用程式碼重新確認，必要時整張圖重建

### 7.12 巢狀同名 prim 造成誤判（非真正的重複）
症狀：Traverse 發現 `chassis_link/chassis_link` 這種同名巢狀結構，直覺懷疑是重複建立造成的 bug
排查：分別檢查兩層各自的 API（`HasRigidBodyAPI`、`HasCollisionAPI`），常見情況是外層是剛體、內層只是碰撞網格容器，**這是官方資產常見的合理設計，不是錯誤**
解法：不要看到同名就急著刪除，先確認兩者的 API/子節點差異，判斷是否真的是重複

---

## 8. 給 Isaac Sim Agent 的執行指引

> 以下段落可直接複製給自動化 Agent（如自建的 Qwen3 Isaac Sim Agent）作為任務執行 SOP。

### 任務：在任意機器人資產 + 任意場景中建立完整自駕感測器與控制系統

**執行原則**：
1. 拿到任何新機器人資產，先完整跑一遍 §4 的五步探索流程，不要憑資產名稱、型號或說明文件的先驗知識假設它有什麼感測器——一律用 `GetTypeName()` 與 `HasAPI()` 實測確認。
2. 每完成一張 Action Graph，立即用 §6 的驗證方法論做四步驗證，**不要連續建好幾張圖才一次驗證**，出錯了難以定位是哪一張的問題。
3. 任何 prim 路徑填入前，先用 `stage.GetPrimAtPath(path).IsValid()` 確認存在，並用 `GetTypeName()` 確認型別符合預期（Camera / IsaacImuSensor / 帶 Lidar schema）。
4. 任何座標設定，一律走 §4.4 的 `world_to_local` 流程，不可直接把世界座標塞進 local transform 欄位。
5. 陣列型輸入（Joint Names、Target Prims、Velocity Command）建立後，必須逐一印出每個索引值核對，不可假設 GUI 顯示正確。
6. 若遇到 physx tensor 相關錯誤（如 `Incompatible size of velocity tensor`），先確認是否為背景雜訊（重啟前後一致、且不影響 `ros2 topic echo /odom` 的實際數值），再決定是否需要深入排查，避免無謂重建。
7. 每個節點的 `Context`／`QoS Profile` 統一使用同一組設定（`Domain Id` 手動填入團隊約定值），不要每張圖各自新建一份，避免 Domain 不一致。
8. 完成順序建議：`ROS2_clock → ROS2_odom_tf → ROS2_lidar → ROS2_camera → ROS2_imu → ROS2_control`，Clock 最先（時間同步基礎），Control 最後（依賴所有前置驗證通過的 prim 路徑與參數）。

**每張圖完成後的驗收標準（Definition of Done）**：

| Graph | DoD |
|---|---|
| ROS2_clock | `ros2 topic hz /clock` 穩定輸出，std dev 小 |
| ROS2_odom_tf | `/odom` 內容合理 + `/tf` 非空 + `view_frames` 顯示完整樹（含所有感測器分支） |
| ROS2_lidar | `hz` 穩定 + `echo` width > 0 |
| ROS2_camera | 各顆 `hz` 穩定 + Rviz2 目視確認畫面互不相同 |
| ROS2_imu | 靜止時 z 軸加速度 ≈ 9.8，其餘 ≈ 0 |
| ROS2_control | `/odom.position.x` 隨 `linear.x` 指令持續遞增；`orientation` 隨 `angular.z` 指令持續變化；正值 angular.z 對應逆時針轉 |

**遇到「行為異常但找不到原因」時的標準排查順序**：
1. ROS2 topic 層是否真的收到指令（`ros2 topic info -v` 看 Subscription count）
2. OmniGraph 節點屬性層，從輸入到輸出逐節點印出（§6.2 模板）
3. USD Stage 結構層，確認 prim 路徑、型別、API schema 都正確（§6.3 模板）
4. 是否有手動殘留設定與 Graph 動態命令衝突（§7.8）
5. 是否為渲染負載造成的表象問題而非邏輯錯誤（§7.9，對照 `/clock` 的穩定度）

---

## 附錄：後續階段（尚待展開）

以下沿用本手冊案例（RGB-D 相機 + 深度相機組合），換到其他機器人時把 topic/prim 名稱換成該機器人依 §4 探索出的實際結果：

- **Phase 3：RTAB-Map** —— 使用 RGB 相機 + 深度相機（本案例是 `Camera_OmniVision_OV9782_Color` + `Camera_Pseudo_Depth`）做 RGB-D SLAM 輸入，評估重點：loop closure 是否正確觸發、地圖是否對齊不分裂
- **Phase 4：Occupancy Map** —— 由 RTAB-Map 自動輸出，評估邊界清晰度與走道連通性
- **Phase 5：Nav2** —— 全域/區域路徑規劃，評估重規劃反應速度與避障能力

（此三階段的詳細節點清單與驗證方法，待實際操作後補充進本手冊對應章節，維持同一套「分層驗證＋已知陷阱」的文件結構）
