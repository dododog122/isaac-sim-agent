# SLAM + Navigation 整合技能手冊

> 銜接《Isaac Sim × ROS2 Action Graph 自駕車建置手冊》之後的下一階段：把感測器資料接上 RTAB-Map（SLAM）與 Nav2（導航），做出「使用者說一個地點，車子自主開過去」的完整閉環。
>
> 本手冊由實際除錯過程整理而成——過程中踩過的每一個坑都記錄下來，因為這些坑不是理論上會發生，是**真實會發生、而且會反覆發生**的，Agent 執行時應該把這份清單當作標準檢查點，而不是「萬一發生再說」的例外處理。
>
> **重要設計原則**：本手冊裡出現的所有 topic 名稱（`/scan_3d`、`/odom`、`chassis_link` 等）都只是**一次實際案例的具體結果**，不是規格。換一套機器人、換一個人的系統，這些名字大概率完全不同。第3章的「Topic 自動檢索方法論」才是 Agent 應該真正學會的核心能力——**先檢索、再假設**，任何時候都不要把本手冊出現過的具體字串寫死當作永遠成立的規格。

---

## 目錄

1. [整體架構](#1-整體架構)
2. [前置套件安裝](#2-前置套件安裝)
3. [Topic 自動檢索方法論（不要假設任何名稱）](#3-topic-自動檢索方法論)
4. [里程計感測融合（EKF）](#4-里程計感測融合ekf)
5. [階段一：3D 點雲降維成 2D LaserScan](#5-階段一3d-點雲降維成-2d-laserscan)
6. [階段二：建圖模式（Mapping）](#6-階段二建圖模式mapping)
7. [階段三：切換定位模式（Localization）](#7-階段三切換定位模式localization)
8. [階段四：啟動 Nav2](#8-階段四啟動-nav2)
9. [階段五：接收自然語言指令並導航](#9-階段五接收自然語言指令並導航)
10. [同時建圖與導航（SLAM Navigation）：可行性與取捨](#10-同時建圖與導航slam-navigation可行性與取捨)
11. [完整踩坑清單（依故障現象查找）](#11-完整踩坑清單依故障現象查找)
12. [標準驗證流程（每階段必做）](#12-標準驗證流程)
13. [給 Agent 的執行 SOP](#13-給-agent-的執行-sop)

---

## 1. 整體架構

```
Wheel Odometry ──┐
                  ├──► EKF #1（可選，見第4節）──► /odometry/filtered
IMU ──────────────┘                                      │
                                                          ▼
front_3d_lidar (3D PointCloud2)                  （取代原始 /odom）
        │                                                │
        ▼                                                │
pointcloud_to_laserscan_node  ──── 把 3D 點雲切一層高度，降維成 2D LaserScan
        │  /scan_3d                                       │
        ▼                                                ▼
RTAB-Map (rtabmap_slam) ──────── 純 2D Lidar SLAM，不依賴相機（odom_topic 接上方輸出）
        │  ├─ Mapping 模式：累積、擴建地圖，存進 rtabmap.db
        │  └─ Localization 模式：只用既有地圖定位，不再修改地圖
        │  /map (nav_msgs/OccupancyGrid)
        ▼
Nav2 (nav2_bringup) ──────────── 全域/區域路徑規劃、避障、速度控制
        │  /global_costmap, /local_costmap
        ▼
/cmd_vel ──────────────────────► Isaac Sim（ROS2_control Action Graph）驅動輪子
```

**關鍵設計決策**：全程只用 Lidar，不用相機（RGB-D）。這是從多次除錯後得出的結論——相機路徑涉及 Frame ID 對齊、RGB/Depth 時間同步、渲染負載等大量額外變因，Lidar-only 架構能把 SLAM 品質的變因收斂到「掃描高度切片選得好不好」這一件事上，除錯效率高很多。

**EKF 融合層是可選的一步**（第4節），純模擬、地面平坦、輪子不打滑的環境可以先跳過直接用原始 `/odom`；準備 sim-to-real 或平台本身里程計雜訊較大時，建議加上。

---

## 2. 前置套件安裝

```bash
sudo apt install ros-humble-rtabmap-ros -y
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup -y
sudo apt install ros-humble-pointcloud-to-laserscan -y
```

環境確認（每次開新 terminal 必做，這不是廢話，是踩過的坑）：
```bash
conda deactivate
source /opt/ros/humble/setup.bash
echo $ROS_DOMAIN_ID   # 團隊約定值，必須跟 Isaac Sim 端的 ROS2 Context Domain Id 一致
```

---

## 3. Topic 自動檢索方法論

**核心原則：Agent 永遠不應該把任何 topic 名稱寫死當作假設。每次接手一套新系統（不同機器人、不同的人建的、甚至同一套系統換了 Action Graph 重建過），第一步永遠是先檢索，再決定要用哪個名字，而不是套用「上次那套系統長這樣」的記憶。**

這一節提供的是**方法**，不是**答案**。下面每個角色（lidar 點雲、odometry、TF、地圖等）都給一段「怎麼找到它」的檢索程序，而不是直接給一個固定字串。

### 3.1 依訊息型別搜尋，而非依名稱猜測

topic 的名字可以任意取，但**訊息型別（message type）是由它承載的資料性質決定的，相對穩定**。先用型別縮小範圍，比用名稱關鍵字搜尋可靠得多：

```bash
# 列出所有 topic 與其型別
ros2 topic list -t

# 依型別分類找出候選（用型別關鍵字，不是 topic 名稱關鍵字）
ros2 topic list -t | grep "sensor_msgs/msg/PointCloud2"    # 候選：3D 點雲(lidar/depth)
ros2 topic list -t | grep "sensor_msgs/msg/LaserScan"       # 候選：2D 掃描
ros2 topic list -t | grep "nav_msgs/msg/Odometry"           # 候選：odometry
ros2 topic list -t | grep "sensor_msgs/msg/Imu"             # 候選：IMU
ros2 topic list -t | grep "nav_msgs/msg/OccupancyGrid"      # 候選：地圖/costmap
ros2 topic list -t | grep "geometry_msgs/msg/Twist"         # 候選：速度指令(cmd_vel)
ros2 topic list -t | grep "tf2_msgs/msg/TFMessage"          # 候選：TF (通常固定叫 /tf, /tf_static)
```

若同一型別有多個候選（例如場景裡有好幾顆 lidar 或好幾個 odometry 來源），用內容進一步判斷：

```bash
ros2 topic hz <候選topic>              # 頻率合理嗎？（lidar通常10-30Hz，IMU常見50-200Hz）
ros2 topic echo <候選topic> --once     # 看 header.frame_id、實際數值是否合理
```

### 3.2 依 frame_id 而非 topic 名稱去理解「這是誰的資料」

topic 名稱是任意的，但**訊息內部的 `header.frame_id` 通常對應到 TF 樹裡真實存在的座標系名稱**，這是更可靠的錨點：

```bash
ros2 topic echo <候選topic> --once | grep frame_id
ros2 run tf2_tools view_frames    # 產生完整 TF 樹圖，交叉比對這個 frame_id 是否存在、掛在哪裡
```

如果一個 PointCloud2 的 `frame_id` 對應到 TF 樹裡一個看起來像光達的節點（無論它叫 `front_3d_lidar`、`velodyne`、`sim_lidar` 或任何名字），那它就是要找的 lidar topic，不需要 topic 名稱本身有任何特定關鍵字。

### 3.3 找 Articulation Root / base frame 名稱（給 odometry 和 costmap 用）

不要假設 base frame 叫 `base_link` 或 `chassis_link`。查詢方式：

```bash
# 列出所有 Odometry 型別 topic，看它的 child_frame_id 欄位——這就是真正的 base frame 名稱
ros2 topic echo <odometry候選topic> --once | grep -E "frame_id|child_frame_id"
```
`frame_id` 通常是 odom frame（例如 `odom`），`child_frame_id` 就是這套系統實際的 base frame 名稱——**這是 Nav2 params 檔案裡 `robot_base_frame` 該填的值，不是預設的 `base_link`**。

### 3.4 找可用的 base/costmap 座標

同理，`map_frame_id` 通常固定叫 `map`（這是 ROS2 導航生態的強慣例，一般不太會變），但務必用下面指令實測確認，不要無條件信任慣例：

```bash
ros2 topic echo <地圖候選topic> --once | grep frame_id
```

### 3.5 一次案例的具體結果（僅供參照，不是規格）

以下是本手冊實際建置那套系統時，用上述方法論找出來的具體對照，**只用來示範方法論跑出來的樣子，換一套系統這欄的值全部要重新檢索，不能照抄**：

| 角色 | 型別關鍵字 | 該次案例找到的名稱 | 找到方式 |
|---|---|---|---|
| 3D Lidar 點雲 | `sensor_msgs/msg/PointCloud2` | `/front_3d_lidar/lidar_points` | 唯一候選，frame_id 對應 TF 樹裡的 lidar 節點 |
| 2D 降維後掃描 | `sensor_msgs/msg/LaserScan` | `/scan_3d`（自訂命名，是轉換節點自己配置的輸出 topic，非任何預設） | 這是 Agent/使用者自己在啟動 `pointcloud_to_laserscan` 時決定的名字 |
| Odometry | `nav_msgs/msg/Odometry` | `/odom`，`child_frame_id: chassis_link` | 用 3.3 節方法讀出 child_frame_id |
| 地圖 | `nav_msgs/msg/OccupancyGrid` | `/map`（經 remap，RTAB-Map 原生預設會發到 `/rtabmap/map`） | 需確認 RTAB-Map 與 Nav2 兩端的 `map_topic` 參數是否一致，見第11節 |
| 速度指令 | `geometry_msgs/msg/Twist` | `/cmd_vel` | ROS2 導航生態強慣例，但仍建議用型別搜尋確認，不要照抄 |

### 3.6 黃金法則（不變的部分）

不管 topic 叫什麼名字，任何一段串接失敗時的排查方式是通用的：

```bash
ros2 topic info <topic> -v
```
看 `Publisher count` 和 `Subscription count` 是不是都 ≥1。`Publisher count: 0` 代表發布方沒有真的在跑，或者你要接的另一端用了不同的名字——**先解決「兩邊名字是否一致」，這永遠是第一個要排除的可能性，不管這套系統換到哪裡都一樣**。

### 3.7 給 Agent 的檢索 SOP（每次接手新系統時執行一次）

```bash
# Step 1：建立這次系統的角色→topic 對照表（存成變數或設定檔，本次 session 全程沿用，不要中途換）
LIDAR_TOPIC=$(ros2 topic list -t | grep "PointCloud2" | head -1 | awk '{print $1}')
ODOM_TOPIC=$(ros2 topic list -t | grep "nav_msgs/msg/Odometry" | head -1 | awk '{print $1}')
CMDVEL_TOPIC=$(ros2 topic list -t | grep "geometry_msgs/msg/Twist" | head -1 | awk '{print $1}')

# Step 2：讀取 base frame 名稱
BASE_FRAME=$(ros2 topic echo $ODOM_TOPIC --once | grep child_frame_id | awk '{print $2}')

# Step 3：把這些變數代入後續所有指令，而不是寫死字串
echo "Lidar: $LIDAR_TOPIC, Odom: $ODOM_TOPIC, Base frame: $BASE_FRAME"
```

若 Step 1 找到多個候選（例如多顆相機或多顆 lidar），必須先跟使用者確認要用哪一個，或依 3.1/3.2 節的方法進一步篩選，不能自己隨機選第一個就繼續往下走。

---

## 4. 里程計感測融合（EKF）

### 4.1 為什麼需要這一步

系統裡通常存在多個獨立的姿態/位置來源，各自有不同的優缺點，Agent 必須理解這些差異才能正確設計融合方式：

| 來源 | 優點 | 缺點 |
|---|---|---|
| Wheel Odometry（輪速里程計） | 輸出連續、平滑、高頻率 | 長時間累積會產生漂移；打滑或碰撞時誤差會突然變大 |
| IMU（慣性測量單元） | 角速度、線加速度量測準確、頻率高 | 沒有絕對位置資訊；對角速度/加速度做積分同樣會隨時間漂移 |
| SLAM 定位輸出（例如 RTAB-Map 的 `localization_pose`，或 AMCL 的等效輸出） | 提供絕對位置修正，長期不會累積漂移 | 輸出**不連續**——每次 loop closure 或重新定位觸發時，估計值會突然跳動一次，不適合直接拿來做高頻率的即時控制 |

**核心問題**：如果把這三種來源不分青紅皂白地丟進同一個濾波器，濾波器的輸出會被「不連續來源」的跳動污染，變得也不平滑——這正是本手冊前面實際踩過的坑（地圖修正時 pose 大幅跳動）的同一種病灶。正確做法是分層處理，而不是全部混在一起融合。

### 4.2 標準分層架構（`robot_localization` 套件的慣例）

```
Wheel Odometry ─┐
                ├──► EKF #1（局部濾波器）──► /odometry/filtered ──► 發布 odom → base_link TF
IMU ────────────┘         （只吃連續、高頻的來源，輸出永遠平滑，不受絕對定位跳動影響）

/odometry/filtered ─┐
                     ├──► EKF #2（全域濾波器，可選）──► /odometry/filtered_map ──► 發布 map → odom TF
SLAM/定位輸出 ───────┘         （吸收絕對定位的跳動修正，只用來維持 map→odom 這條 TF，不影響上層平滑度）
```

**兩層的分工原則**：
- **EKF #1（局部）**：只融合 wheel odometry 和 IMU，這兩者都是連續、可微分的訊號，適合用標準卡爾曼濾波做即時融合。輸出的 `/odometry/filtered` 要餵給下游所有需要「平滑、高頻率」姿態資料的地方（例如 Nav2 的 controller、SLAM 系統的 `odom_topic` 輸入）
- **EKF #2（全域，視情況決定要不要加）**：融合 EKF #1 的輸出和 SLAM 的絕對定位輸出，專門用來維持 `map → odom` 這條會跳動的 TF。**如果你的 SLAM 系統（如 RTAB-Map）本身已經在自己管理 `map → odom` 這條 TF，通常不需要疊加第二層 EKF 去做重複的事**，直接讓 SLAM 系統原生的機制處理即可，加了反而增加複雜度和潛在的 TF 衝突風險

**給 Agent 的判斷準則**：預設只做 EKF #1；只有在 SLAM 系統本身沒有提供 `map→odom` TF 發布能力、或需要額外融合 GPS 等其他絕對定位來源時，才考慮加 EKF #2。

### 4.3 安裝

```bash
sudo apt install ros-humble-robot-localization -y
```

### 4.4 設定檔案（EKF #1，局部濾波器）

先用第3節的方法論檢索出實際的 topic 名稱和 frame 名稱，再代入下面設定，**不要照抄範例裡的字串**：

```yaml
# ekf_local.yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0                    # 濾波器輸出頻率，建議跟下游消費者(如Nav2 controller)的需求頻率相近
    two_d_mode: true                   # 地面機器人設 true，忽略 z/roll/pitch 的獨立估計，只用平面運動
    publish_tf: false                  # 見4.5節說明，通常設 false，把 odom→base_link 交給既有來源
    odom_frame: odom                   # 用第3.3節檢索到的 odom frame 名稱
    base_link_frame: chassis_link      # 用第3.3節檢索到的 base frame 名稱，不要假設是 base_link
    world_frame: odom                  # 對 EKF#1 而言，world_frame 設成跟 odom_frame 一樣

    # ---- Wheel Odometry 輸入 ----
    odom0: /odom                       # 用第3.7節檢索到的 Odometry topic
    odom0_config: [true,  true,  false,   # x, y, z (位置)：wheel odom 提供 x,y，不提供z(平面假設)
                   false, false, true,    # roll, pitch, yaw (姿態)：wheel odom 通常只有 yaw 可信
                   true,  true,  false,   # vx, vy, vz (線速度)：提供 x,y 方向速度
                   false, false, true,    # vroll, vpitch, vyaw (角速度)：提供 yaw 角速度
                   false, false, false]   # ax, ay, az (加速度)：wheel odom 通常不提供加速度估計
    odom0_differential: false          # 是否對輸入做差分處理，wheel odom 通常不需要
    odom0_relative: false

    # ---- IMU 輸入 ----
    imu0: /imu                         # 用第3.1節依型別檢索到的 IMU topic
    imu0_config: [false, false, false,   # x, y, z (位置)：IMU 不提供絕對位置
                  true,  true,  true,    # roll, pitch, yaw (姿態)：IMU 的姿態估計通常可信
                  false, false, false,   # vx, vy, vz (線速度)：不直接使用，避免雙重採計
                  true,  true,  true,    # vroll, vpitch, vyaw (角速度)：IMU 角速度量測精準，建議採用
                  true,  true,  true]    # ax, ay, az (加速度)：IMU 加速度量測，若場景有明顯震動雜訊可考慮關閉部分軸
    imu0_differential: false
    imu0_relative: false

    # ---- 制程雜訊與初始不確定性（可用預設值起步，之後依實際表現微調） ----
    process_noise_covariance: [0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                0, 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                0, 0, 0.06, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                0, 0, 0, 0.03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                0, 0, 0, 0, 0.03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                0, 0, 0, 0, 0, 0.06, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                0, 0, 0, 0, 0, 0, 0.025, 0, 0, 0, 0, 0, 0, 0, 0,
                                0, 0, 0, 0, 0, 0, 0, 0.025, 0, 0, 0, 0, 0, 0, 0,
                                0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0, 0, 0, 0, 0, 0,
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0,
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0,
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.02, 0, 0, 0,
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0,
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0,
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.015]
```

`*_config` 陣列固定是 15 個布林值，依序對應：`[x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]`，`true` 代表「這個感測來源這一項要被這個濾波器採用」。這個對應順序是 `robot_localization` 套件的固定規格，不會因系統而變。

### 4.5 為什麼 `publish_tf` 通常設 `false`

如果你的機器人平台（例如 Isaac Sim 端的 Odometry Action Graph）已經有獨立的機制在發布 `odom → base_link` 這條 TF，**不要讓 EKF 節點同時也發布同一條 TF**，兩個發布者搶同一條 TF 會造成衝突、TF 樹出現跳動或報錯。此時 EKF 節點只負責輸出融合後的 `/odometry/filtered` 這個 topic 供下游訂閱，TF 發布權維持給原本的來源。

若你的系統目前**沒有**其他機制在發布這條 TF，才把 `publish_tf` 設成 `true`，讓 EKF 節點接手。**Agent 執行前務必先用 `ros2 run tf2_ros tf2_echo <odom_frame> <base_frame>` 確認目前這條 TF 由誰負責**，不要同時開兩個發布者。

### 4.6 啟動與接線

```bash
ros2 run robot_localization ekf_node --ros-args --params-file ekf_local.yaml
```

驗證輸出：
```bash
ros2 topic hz /odometry/filtered
ros2 topic echo /odometry/filtered --once
```
確認頻率穩定、`pose`/`twist` 數值合理（跟原始 `/odom` 走勢一致但更平滑，不應該出現原始訊號沒有的大幅跳動）。

### 4.7 下游接線：讓 SLAM 系統改吃融合後的里程計

把第6節（建圖模式）和第7節（定位模式）啟動 RTAB-Map 時的 `odom_topic` 參數，從原始的里程計來源改成這一步輸出的融合結果：

```bash
odom_topic:=/odometry/filtered   # 取代原本直接指向 /odom 的設定
```

其餘所有串接方式（`scan_topic`、`frame_id`、`map_topic` 等）維持不變。

### 4.8 何時值得做這一步、何時可以跳過

**建議做**：
- 準備做 sim-to-real 轉移時（真實輪子編碼器的雜訊、打滑程度通常比模擬環境明顯很多，IMU 融合能顯著提升穩健度）
- 場景裡地面不平整、機器人容易顛簸或輕微打滑
- 觀察到純 wheel odometry 在長距離行駛後出現明顯的角度漂移（可用「回到起點時 `/odom` 讀數是否吻合實際位移」來判斷）

**可以先跳過，直接用原始 `/odom`**：
- 純模擬環境、地面完全平坦、輪子不打滑（wheel odometry 本身已經接近 ground truth）
- 任務只是快速驗證 SLAM+Nav2 pipeline 能否跑通，尚未進入精度要求階段

Agent 在決定要不要啟用這一步時，應該先參照第11節「完整踩坑清單」裡跟地圖/定位相關的項目確認問題根源，**不要把 EKF 當作萬用解法**——如果定位發散是因為掃描特徵不足（第11節「covariance 持續 9999」那條），加 EKF 不會解決這個問題，因為問題不在里程計精度，而在 SLAM 掃描比對階段。EKF 解決的是「里程計本身的漂移/雜訊」，不是「SLAM 比對不到特徵」。

---

## 5. 階段一：3D 點雲降維成 2D LaserScan

```bash
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
  -r cloud_in:=/front_3d_lidar/lidar_points \
  -r scan:=/scan_3d \
  -p use_sim_time:=true \
  -p target_frame:=chassis_link \
  -p transform_tolerance:=0.1 \
  -p min_height:=0.3 -p max_height:=1.5 \
  -p angle_min:=-3.14159 -p angle_max:=3.14159 \
  -p angle_increment:=0.01745 \
  -p range_min:=0.1 -p range_max:=50.0 \
  -p use_inf:=true
```

### 高度範圍（`min_height`/`max_height`）怎麼選——這是地圖品質的關鍵參數

| 範圍選擇 | 後果 |
|---|---|
| 太窄（如 `0.3~0.7`） | 只切到很薄一層，容易只掃到障礙物的局部（例如貨架某層橫樑），輪廓斷斷續續、不連貫 |
| 太廣（如 `0.0~2.0`） | 容易掃到地面雜訊或懸空的物體（貨架上層堆疊的箱子），造成假障礙物 |
| **建議起點：`0.3~1.5`** | 涵蓋大多數貨架垂直支撐柱、牆壁的中段區間，這段通常從地面到頂都存在、最連貫穩定，同時避開地面雜訊和懸空雜物 |

**校準方法**：不要憑感覺猜，用這個流程調整：
```bash
ros2 topic echo /scan_3d --once
```
看 `ranges` 陣列：
- 如果車子靠近貨架（1~3公尺內）但大部分值是 `.inf` 或很大的數字（例如 30~40），代表切片沒有掃到近處障礙物，需要調整高度範圍去對齊實際貨架/牆壁的幾何分佈
- 健康的資料應該在靠近障礙物時看到密集的短距離讀數（1~5公尺量級），不是一片空曠的大數字

### 驗證
```bash
ros2 topic hz /scan_3d   # 應穩定在跟 lidar 相近的頻率（本例約24-28Hz）
```

---

## 6. 階段二：建圖模式（Mapping）

```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
    rtabmap_args:="--delete_db_on_start --Grid/Sensor 0 --Grid/3D false --Grid/RangeMax 0" \
    depth:=false \
    subscribe_rgb:=false \
    subscribe_scan:=true \
    scan_topic:=/scan_3d \
    subscribe_scan_cloud:=false \
    odom_topic:=/odom \
    frame_id:=chassis_link \
    approx_sync:=true \
    use_sim_time:=true \
    rtabmap_viz:=true \
    visual_odometry:=false \
    icp_odometry:=false \
    map_topic:=/map
```

### 逐項參數說明

| 參數 | 作用 |
|---|---|
| `--delete_db_on_start` | 清空舊資料庫，全新建圖。**只在第一次或確定要放棄舊地圖時加，續建地圖時絕對不能加** |
| `depth:=false, subscribe_rgb:=false` | 完全不用相機，純 Lidar 架構 |
| `--Grid/Sensor 0` | occupancy grid 用 2D scan 生成（不是點雲），對應輸入是 LaserScan 時必須設成 0 |
| `--Grid/3D false` | 輸出 2D grid，不做 3D voxel（會連帶讓 OctoMap 模組報 `not 3d` 警告，此警告可忽略，見第11節） |
| `visual_odometry:=false, icp_odometry:=false` | 兩種 RTAB-Map 自帶的 odometry 都關掉，完全依賴 `odom_topic` 提供的 wheel odometry 當唯一運動來源 |
| `map_topic:=/map` | **決定地圖發布到哪個 topic 名稱，之後 Nav2 端的設定必須跟這裡完全一致** |

### 建圖操作要點

- 讓車子實際繞完整個可通行區域，不要只走一小段
- 每個轉角稍微放慢，確保 loop closure 有機會抓到足夠特徵
- 刻意繞回起點附近，觸發至少一次明確的 loop closure（RTAB-Map Viz 的 Loop closure detection 面板會顯示 `Match ID`）
- 建圖過程中**絕對不要中途 Ctrl+C 又重開**，除非前一次啟動確實失敗。每次不完整的中斷重啟，都會在資料庫裡留下一個新的、跟舊資料**座標系不連續**的 Map ID，混雜多個 Map ID 的資料庫會導致地圖顯示錯位、定位失敗，且無法簡單修復，只能整個重建

### 收工，正常關閉（讓資料庫完整寫入）

```bash
# Ctrl+C，讓 launch 自然收到 SIGINT 正常關閉，不要用 kill -9 強制終止
```
正常關閉時 Console 會顯示：
```
rtabmap: Saving database/long-term memory... done! (located at ~/.ros/rtabmap.db, XXX MB)
```
看到這行才代表地圖真的存檔完整。

---

## 7. 階段三：切換定位模式（Localization）

建圖完成後，之後每次要做導航，都用這個模式重新啟動，**不要用 mapping 模式做導航**（地圖會持續被 loop closure 優化而整體平移/旋轉，跟導航目標點的座標系脫節）。

```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
    localization:=true \
    rtabmap_args:="--Grid/Sensor 0 --Grid/3D false --Grid/RangeMax 0" \
    depth:=false \
    subscribe_rgb:=false \
    subscribe_scan:=true \
    scan_topic:=/scan_3d \
    subscribe_scan_cloud:=false \
    odom_topic:=/odom \
    frame_id:=chassis_link \
    approx_sync:=true \
    use_sim_time:=true \
    rtabmap_viz:=true \
    visual_odometry:=false \
    icp_odometry:=false \
    map_topic:=/map
```

**唯一差異**：加上 `localization:=true`，**拿掉** `--delete_db_on_start`（要延續使用既有地圖）。

### 啟動後立即確認真的進入 localization 模式

```bash
ros2 param get /rtabmap/rtabmap Mem/IncrementalMemory
```
必須是 `false`。Console 開頭應該明確顯示：
```
rtabmap: Localization mode (Mem/IncrementalMemory=false)
rtabmap: 2D occupancy grid map loaded (WxH)
rtabmap: Working Memory = N, Local map = M
```

### 初始定位收斂——這是整個系統裡最容易卡住的一步

Localization 模式啟動後，系統需要先「找到自己在地圖的哪裡」，這個過程**不是自動保證成功的**，尤其如果：
- 車子啟動時剛好在特徵稀疏的空曠區域（掃描到的都是遠距離、模糊的邊界，見第5節的高度範圍校準）
- 車子的物理起始位置跟建圖時的起點差太多

**判斷是否收斂**：
```bash
ros2 topic echo /rtabmap/localization_pose --once
```
看 `covariance` 陣列：
- 對角線數值是正常小數（例如 0.01~0.5 量級）→ 已收斂，定位可信
- 對角線出現 `9999.0` → **完全沒有收斂，這個 pose 不可信，不能拿去導航**

**如果沒有收斂，強制給一個精確的初始猜測**：

方法A（Rviz2 GUI）：點工具列的 `2D Pose Estimate`，在地圖上點擊車子實際所在的位置並拖曳決定朝向。

方法B（指令，更可靠、可寫進腳本自動化）：
```bash
ros2 topic pub -1 /rtabmap/initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{
  header: {frame_id: 'map'},
  pose: {
    pose: {
      position: {x: 0.0, y: 0.0, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    },
    covariance: [0.25, 0, 0, 0, 0, 0,  0, 0.25, 0, 0, 0, 0,  0, 0, 0.06, 0, 0, 0,  0, 0, 0, 0.06, 0, 0,  0, 0, 0, 0, 0.06, 0,  0, 0, 0, 0, 0, 0.06]
}}"
```
**注意 topic 名稱要用 `ros2 node info /rtabmap/rtabmap` 確認實際訂閱的完整路徑**（可能帶 `/rtabmap` namespace 前綴），不要假設一定是 `/initialpose`。

送出後立刻重新檢查 covariance 是否收斂到小數值，若 10~15 秒內沒收斂，換一個更接近車子實際位置的猜測值重試。

---

## 8. 階段四：啟動 Nav2

### 先準備一份把 `base_link` 改成實際 base frame 名稱的 params 檔案

Nav2 官方預設 params 檔案裡所有地方都寫死假設 base frame 叫 `base_link`，但你的系統實際用的是別的名字（例如 `chassis_link`），需要全域取代：

```bash
cp /opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml ~/nav2_params_custom.yaml
sed -i 's/base_link/chassis_link/g' ~/nav2_params_custom.yaml
```

### 確認 `static_layer` 的 `map_topic` 跟階段二/三啟動 RTAB-Map 時用的完全一致

```bash
grep "map_topic" ~/nav2_params_custom.yaml
```
必須跟你啟動 RTAB-Map 時的 `map_topic:=` 參數值完全相同（大小寫、有無 namespace 前綴都要一致）。**這是本次除錯耗時最久的一個坑**：兩邊如果不一致，`ros2 topic info /map -v` 會顯示 `Publisher count: 0`，costmap 會卡在極小的預設尺寸（如 4.98×4.98），車體永遠被判定「out of bounds」，且這個現象容易被誤判成定位或地圖本身的問題，其實只是兩邊 topic 名字對不上。

### 啟動

```bash
ros2 launch nav2_bringup navigation_launch.py \
    use_sim_time:=true \
    params_file:=/home/dododog/nav2_params_custom.yaml
```

等待 Console 顯示：
```
[lifecycle_manager_navigation]: Managed nodes are active
```

---

## 9. 階段五：接收自然語言指令並導航

這是給 Agent 用的自主導航行為模式。

### 9.1 建立命名地點對照表

在場景裡預先標記幾個關鍵地點的座標（可以用 Rviz2 手動移動車子到該處，然後讀取 `/rtabmap/localization_pose` 記錄座標，或直接在地圖上目視估算）：

```yaml
# locations.yaml（範例格式，Agent 可維護這份清單）
locations:
  貨架A區: {x: 5.2, y: 12.8, yaw: 0.0}
  貨架B區: {x: -8.1, y: 20.3, yaw: 1.57}
  出口: {x: 0.0, y: 0.0, yaw: 3.14}
  充電站: {x: 15.0, y: -5.0, yaw: 0.0}
```

### 9.2 把地點名稱轉成 Nav2 目標，並發送

用 Nav2 的 action 介面（比純發布 topic 更可靠，能取得執行狀態回饋）：

```python
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
import math

class NavigateToNamedLocation(Node):
    def __init__(self):
        super().__init__('navigate_to_named_location')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def send_goal(self, x, y, yaw):
        self.client.wait_for_server()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if not goal_handle.accepted:
            print("目標被拒絕")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

# 使用範例：
# rclpy.init()
# nav = NavigateToNamedLocation()
# nav.send_goal(**locations['貨架A區'])
```

### 9.3 導航前的強制檢查清單（Agent 執行前必須全部通過）

```bash
# 1. RTAB-Map 是否在 localization 模式且已收斂
ros2 param get /rtabmap/rtabmap Mem/IncrementalMemory   # 必須是 false
ros2 topic echo /rtabmap/localization_pose --once        # covariance 不能是 9999

# 2. Nav2 是否 active
ros2 topic echo /global_costmap/costmap --once | head -5  # width/height 必須遠大於個位數

# 3. 車體是否在地圖範圍內
ros2 topic echo /odom --once   # 記錄目前位置，人工或程式判斷是否在地圖邊界內
```

**任何一項沒通過，都先解決，不要送出導航目標**——送一個目標給還沒準備好的系統，最好的情況是失敗報錯，最壞的情況是車子往錯誤方向衝撞。

### 9.4 導航中的監控

```bash
ros2 topic echo /plan --once   # 確認路徑已生成
ros2 topic hz /cmd_vel         # 確認 Nav2 持續在發送速度命令（不是手動 pub 殘留造成的假訊號）
```

---

## 10. 同時建圖與導航（SLAM Navigation）：可行性與取捨

**可以，這是真實存在的模式，一般稱為「SLAM Navigation」或「on-the-fly mapping with navigation」**，跟本手冊前面主推的「先完整建圖、再切 localization 模式導航」是兩種不同的工作模式，各有適用場景。

### 10.1 兩種模式的本質差異

| | 先建圖後導航（本手冊主線） | 邊建圖邊導航（SLAM Navigation） |
|---|---|---|
| RTAB-Map 設定 | `localization:=true`（`Mem/IncrementalMemory=false`） | 不加 `localization:=true`，維持預設 mapping 模式（`Mem/IncrementalMemory=true`） |
| 地圖穩定性 | 完全固定，不會變動 | **持續變動**：每次 loop closure 觸發，過去的姿態圖會被重新優化，導致地圖局部甚至整體平移/旋轉 |
| Nav2 目標點的有效性 | 目標點座標永久有效 | 目標點座標可能在下一次 loop closure 後失準（這正是本手冊前面實際踩過的坑：「地圖一直在動，導致設定的目標點找不到」） |
| 適用場景 | 已經探索過的固定環境，要求精確、可重複的導航 | 環境未知或部分未知，車子要一邊探索一邊完成任務，可以接受目標點在探索過程中需要動態修正 |

### 10.2 什麼情況下「邊建圖邊導航」是合理選擇

- 環境完全陌生，沒有機會事先跑一輪純建圖
- 任務目標是「探索」本身（例如巡邏、地毯式搜索），不要求對某個絕對座標的精確到達
- 可以容忍「導航到一半，因為 loop closure 修正地圖，中途重新規劃路徑」這種行為

### 10.3 什麼情況下不建議

- 需要精確、可重複地到達同一個座標點（例如回充電座、精確對齊到貨架前）
- 環境裡有需要頻繁做 loop closure 修正的長走廊（修正幅度大，容易讓當下正在執行的導航目標大幅偏移）
- 這正是本手冊最初實際發生的問題：在 mapping 模式下設定 Nav Goal，車子還沒到達，地圖就因為新的 loop closure 而整體挪動了，目標點座標系統跟著失準，車子表現得像「找不到路」

### 10.4 若要採用邊建圖邊導航，需要額外注意的參數

```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
    rtabmap_args:="--Grid/Sensor 0 --Grid/3D false --Grid/RangeMax 0" \
    depth:=false \
    subscribe_rgb:=false \
    subscribe_scan:=true \
    scan_topic:=<你的LaserScan topic> \
    subscribe_scan_cloud:=false \
    odom_topic:=<你的Odometry topic> \
    frame_id:=<你的base frame> \
    approx_sync:=true \
    use_sim_time:=true \
    visual_odometry:=false \
    icp_odometry:=false \
    map_topic:=<你決定的地圖topic名稱>
    # 不加 localization:=true，不加 --delete_db_on_start（若要延續舊圖）或加上（若要全新開始）
```

差異只在**拿掉 `localization:=true`**，其餘串接方式（Nav2、topic 對接）完全不變。

**建議做法**：讓 Nav2 使用**較短的目標重新規劃週期**，並且在 Agent 邏輯裡持續監控目標點是否因地圖跳動而需要重新換算——具體來說，導航前記錄目標的 `map` frame 座標，導航過程中若偵測到 `map→odom` TF 出現非連續的大幅跳動（例如單次變化超過某個閾值，如 0.5 公尺或 10 度），視為地圖被重新優化過，此時應該重新確認目標點是否仍然合理（用第9.1節維護的「地點名稱」重新查詢座標，而不是沿用一開始換算好的絕對數值）。

### 10.5 折衷方案：分段式「建一點、鞏固一點」

如果任務允許，實務上更穩妥的做法是把「探索」和「精確導航」交錯進行，而不是全程同時：

1. 先用 mapping 模式，讓車子探索**一小段**新區域（不追求精確導航，只是移動過去）
2. 切到 localization 模式，確認這段新地圖穩定、covariance 正常
3. 在這段已鞏固的地圖上執行精確導航任務
4. 需要探索更多區域時，重複步驟1（mapping 模式下**不加** `--delete_db_on_start`，延續既有地圖繼續擴建）

這個折衷方案犧牲了「完全即時」，換取了目標點座標的穩定性，是本手冊建議的預設策略，除非任務明確要求純粹的即時探索式導航。

---

## 11. 完整踩坑清單（依故障現象查找）

### 現象：車子完全不動，即使 `/cmd_vel` 有訊息送達
- 檢查 `Differential Controller` 輸出的 `velocityCommand` 陣列，是否有兩個 `Get Array Index` 節點被設成同一個 index（例如都是0），導致左右輪拿到相同速度
- 檢查 `Articulation Controller` 的 `robotPath` 是否為空字串——這個欄位空著不會報錯，但車子永遠不動
- 檢查是否有 Property 面板手動設定的固定 `targetVelocity` 殘留值，跟 Action Graph 動態命令衝突

### 現象：車體在 RTAB-Map/Nav2 眼中「定在原地」不動，即使 Isaac Sim 裡車子真的在移動
- `Isaac Compute Odometry Node` 的 `position`/`orientation` 輸出沒有接到 `ROS2 Publish Raw Transform Tree` 的 `translation`/`rotation` 輸入。這個節點即使沒收到資料仍會持續執行、發布 identity transform，不會報錯，很難察覺

### 現象：TF 報 `frame does not exist`
- 檢查該 frame 是否真的存在於 `ROS2 Publish Transform Tree`（靜態）的 `Target Prims` 陣列裡
- 檢查訊息裡實際的 `frame_id` 欄位（用 `ros2 topic echo <topic> --once`），跟 TF 樹裡的 child_frame_id 是否完全一致的字串——**這兩者是兩個獨立的設定來源**（一個是 Camera/Lidar Helper 節點的 `Frame Id` 欄位，一個是 Transform Tree 節點自動使用的 prim 名稱），必須手動對齊，不會自動同步

### 現象：`Republishing data of requested node(s)` 持續出現
- 通常是無害的，代表 RTAB-Map 在重新發送已快取的資料。真正該看的是地圖內容有沒有實際變化（`local map=N` 這個數字有沒有隨著新的觀測而遞增）

### 現象：`/map` 或 costmap 的 `Publisher count: 0`
- RTAB-Map 端 `map_topic` 參數，和 Nav2 端 `static_layer.map_topic` 參數，字串不完全一致（含大小寫、有無前綴）

### 現象：Nav2 報 `Robot is out of bounds of the costmap`，且邊界範圍異常小（如 4.98×4.98）
- 同上一條，是 `/map` topic 對不上導致 costmap 卡在初始化預設值，不是座標系本身的問題

### 現象：`localization_pose` 的 covariance 持續是 `9999`，且 pose 數值跟 `/odom` 完全對不上、持續往同一方向發散
- 定位從未收斂。原因通常是：初始位置猜測跟地圖差太遠，或車子當下所在區域掃描特徵不足（附近沒有明顯幾何輪廓可比對）
- 解法：先確認 `/scan_3d` 在車子當前位置能掃到近距離障礙物（不是一片 `inf` 或大數字），再用 `2D Pose Estimate` 或手動 `initialpose` 給一個接近真實位置的猜測

### 現象：地圖顯示錯位、分裂、或看起來一直在「動」
- 用 `rtabmap-databaseViewer ~/.ros/rtabmap.db` 打開檢查，看是否有多個不同的 `Map ID`（代表資料庫混雜了多次不連續的建圖 session）。若確認，這份資料庫不值得修復，直接 `rm` 掉重建
- 也可能是誤把 mapping 模式當作導航階段在用（loop closure 持續優化導致地圖整體平移旋轉），應切換成 `localization:=true`

### 現象：Isaac Sim 突然 Segmentation fault
- 檢查 Console 有沒有 `Duplicate joint name 'FixedJoint' in articulation metatype` 這類警告，可能是機器人 USD 資產本身有命名重複的 joint，長時間運行/大量 Action Graph 動態修改後可能觸發底層崩潰。重開後先確認場景檔案完整、TF 修復是否還在（存檔是否成功），必要時把重複命名的 joint 改名

### 現象：`Incompatible size of velocity tensor... expected 6, received 12 with shape (2, 6)`
- 在多次驗證中確認這通常是背景雜訊，不影響 TF、Odometry、Control 等實際功能。判斷方式：完全重啟 Isaac Sim 後，若這個警告在按 Play 前就出現，代表是資產本身結構問題（而非某個 Graph 的錯誤設定），可以忽略，除非有實際功能受影響的證據

### 現象：頻率不穩定（Camera/Lidar topic 的 hz 標準差很大）
- 先看 `/clock` 本身是否也在抖，如果是，代表整體渲染負載過重（GPU 被榨乾），不是特定 Graph 的邏輯問題。解法：切換 Viewport 為輕量渲染模式（如 Storm）、降低不必要的解析度、關閉沒在用的 Graph

### 現象：鍵盤遙控（teleop_twist_keyboard）按鍵完全沒反應
- Isaac Sim 這類全螢幕 3D 渲染應用程式可能攔截系統層級鍵盤事件。改用 `ros2 topic pub -1` 手動分段指令，或寫一個自動巡邏腳本，不依賴鍵盤即時輸入

---

## 12. 標準驗證流程

每個階段完成後的檢查清單（Definition of Done）：

| 階段 | 通過標準 |
|---|---|
| pointcloud_to_laserscan | `hz /scan_3d` 穩定；`echo /scan_3d --once` 的 ranges 在障礙物附近顯示合理短距離值 |
| RTAB-Map Mapping | Console 無 TF 錯誤；3D Map/Loop closure 面板持續有內容；正常關閉時顯示 "Saving database... done!" |
| RTAB-Map Localization | `Mem/IncrementalMemory=false`；`localization_pose` covariance 非 9999 |
| Nav2 | `Managed nodes are active`；`/map` 和 costmap 的 `Publisher/Subscription count` 都 ≥1；costmap 尺寸跟實際地圖吻合（不是個位數） |
| 完整導航 | 送出 goal 後 `/plan` 有內容；`/cmd_vel` 由 Nav2 持續發布；車體實際朝目標移動且能繞過障礙物 |

---

## 13. 給 Agent 的執行 SOP

### 開機自主導航的標準流程

0. **先跑第3.7節的 Topic 檢索 SOP**，把這次系統實際的 topic 名稱、base frame 名稱找出來，存成變數，後續步驟一律引用變數，不寫死字串
1. 確認機器人模擬/實機場景已啟動，各感測器 topic 依步驟0檢索到的名稱正常發布
2. **判斷是否需要 EKF 融合**（第4.8節的判斷準則）：若需要，啟動第4節的 EKF 節點，後續步驟的 `odom_topic` 一律改用 `/odometry/filtered`；若不需要，直接使用原始 odometry topic
3. 啟動 `pointcloud_to_laserscan`（第5節參數，`cloud_in`/`scan`/`target_frame` 用步驟0找到的值），驗證輸出的 LaserScan topic 健康
4. 啟動 RTAB-Map，**用 localization 模式**（第7節參數，`odom_topic` 用步驟2決定的來源、`frame_id`/`scan_topic` 用步驟0找到的值），確認 `Mem/IncrementalMemory=false` 且成功載入既有資料庫
5. 檢查 `localization_pose` covariance，若為 9999，執行初始位置校正流程，直到收斂
6. 啟動 Nav2（第8節），確認 `map_topic` 與步驟4一致，確認 lifecycle 進入 active
7. 執行第9.3節的導航前檢查清單，全部通過才繼續
8. 接收使用者的地點名稱，查詢第9.1節的座標對照表，透過第9.2節的 action client 發送目標
9. 持續監控第9.4節的指標，直到 Nav2 回報到達或失敗

### 若使用者要求「重新建圖」或「探索新區域」

1. 停止 Nav2（避免跟建圖過程互相干擾）
2. 用第6節的 mapping 模式（不加 `localization:=true`，且**不加** `--delete_db_on_start` 以延續既有地圖），讓車子探索新區域
3. 完成後正常關閉（Ctrl+C，等待 "Saving database... done!"）
4. 重新回到第7節的 localization 模式驗證流程

### 若定位持續無法收斂

不要無限重試同一個初始猜測。改變策略：
1. 先用 `/odom` 確認車子的物理位移量（相對起點）
2. 在地圖上找出跟這個位移量、以及建圖時已知起點相符的位置
3. 若地圖本身在該區域特徵稀疏（第11節「現象：covariance 持續 9999」提到的情況），考慮把車子移動到特徵豐富的區域（靠近貨架/牆角）再重新校正，收斂後再導航到目標，而不是在空曠區域強行校正
