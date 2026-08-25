# Isaac Sim Agent

自然語言驅動的 NVIDIA Isaac Sim 機器人數位孿生建置與導航系統。用中文/英文指令取代手動點選 GUI 或撰寫 USD/OmniGraph 程式碼。

## 目標

用自然語言驅動 Isaac Sim 完成三類工作：
1. **場景與機器人建置**：建立物件、匯入資產、設定材質物理、建立關節驅動
2. **ROS2 Action Graph**：Clock、Odometry、Lidar、Camera、IMU、差速控制，六張標準圖一鍵生成
3. **SLAM + Nav2 自主導航**：建圖、定位、路徑規劃

## 核心設計理念：參數化範本優先於自由生成程式碼

每個工具背後是驗證過的固定邏輯，語言模型只負責判斷該用哪個工具、填對參數。實測顯示自由生成程式碼時，語言模型經常編造不存在的 API（幻覺），固定範本工具的失敗率遠低於此。

## 系統架構

```
你打指令（中文或英文）
    │
【大腦】Ollama + Qwen3 8B（自架，免費、內網穩定、資料留在本地）
    │ 判斷該呼叫哪個工具、填什麼參數
    ▼
【手】isaac_agent.py（對話迴圈，透過 TOOL_REGISTRY 動態查詢工具）
    ▼
【橋樑】isaac-sim-mcp extension，TCP socket 8766
    ▼
【身體】Isaac Sim
```

## 快速開始

```bash
# 1. 伺服器端（先啟動）
ssh <server>
OLLAMA_KEEP_ALIVE=30m OLLAMA_HOST=0.0.0.0:11434 ollama serve

# 2. 工作站端：啟動 Isaac Sim 並掛載 extension
conda activate env_isaacsim_45
isaacsim --ext-folder ~/isaac-sim-mcp --enable isaac.sim.mcp_extension

# 3. 確認 port 監聽
ss -antp | grep 8766

# 4.（如更新知識庫）重建索引
python3 build_docs_index.py

# 5. 啟動 Agent
python3 isaac_agent.py
```

## 工具總覽（34個，六大類別）

| 類別 | 數量 | 範例 |
|---|---|---|
| 基礎場景操作 | 6 | get_scene_info, execute_script |
| 材質與物理 | 3 | create_material, apply_physics_by_type |
| 資產匯入與關節 | 5 | import_cad_asset, measure_wheel_geometry |
| ROS2 六張標準 Action Graph | 7 | create_ros2_clock_graph 等 |
| 診斷與驗證 | 6 | inspect_action_graph, query_isaac_docs |
| 外部行程管理 | 5 | start_background_process |

完整參數規格見 `docs/tools_reference.md`

## 關鍵除錯案例：差速控制圖

代表性案例，展現「測量、不要用猜的」核心方法論：
- 現象：圖建立成功但車子不動
- 追查：主控台顯示向量型別不相容 → 載入 NVIDIA 官方範例場景，用 `inspect_action_graph` 讀取真實接線 → 發現需要 `Break 3-Vector` 節點拆解分量
- 驗證方式：在 Script Editor 對已存在節點呼叫 `get_type_name()`，取得真正的 Python 型別字串，不憑印象猜測

完整除錯記錄見 `docs/debugging_log.md`（11項問題與解法）

## 已知未解決問題

`map → odom` TF 始終未成功建立，AMCL 已 active、`/scan` 資料正常、`/initialpose` 成功送達，但比對階段疑似有問題。誠實記錄於 `docs/known_issues.md`，尚待查看 `/amcl` 完整 log 排查。

## 未來規劃：跨機器人形態的泛化

```
                    ISAAC SIM AGENT
                           │
                    Task Understanding
                           │
                    Robot Capability
                           │
        ┌──────────────────┼──────────────────┐
        ▼                  ▼                  ▼
     Mobile            Manipulator          Quadruped
      Robot                Arm
        │                  │                  │
   ┌────┴────┐        ┌────┴────┐
   ▼         ▼        ▼         ▼
Differential Ackermann Joint   Gripper
  Drive       Drive   Control
```

目標讓 Agent 先理解機器人類型，再判斷該用哪套底層控制邏輯，而非針對單一機器人寫死工具。目前實測仍會遇到判斷或執行錯誤，代表泛化需要更深入理解各形態底層運作差異。

## 與 NVIDIA 官方 Isaac Sim MCP Server 的定位差異

官方 MCP Server 偏向「文件語意搜尋輔助」，本專案是「直接控制 Isaac Sim 執行動作」的 agent。比較測試計畫見 `docs/mcp_comparison.md`。

## 資料夾結構

```
tools.py                — 所有工具定義（@register_tool 裝飾器自動註冊）
isaac_agent.py           — 對話迴圈主程式
isaac_client.py           — 底層 socket 通訊
build_docs_index.py        — 知識庫向量索引建立
knowledge_base/               — isaac_docs_*.txt/.md 知識庫文件
docs/
  architecture.md
  tools_reference.md
  debugging_log.md
  known_issues.md
  future_generalization.md
  mcp_comparison.md
reports/                        — 完整技術報告與附錄（docx）
```

## 相關專案

- [amr-autonomous-navigation](../amr-autonomous-navigation) — 本 Agent 生成的 Action Graph 實際用於此專案的 SLAM/Nav2 系統
