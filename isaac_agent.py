"""
isaac_agent.py — 大腦(Ollama/Qwen3)+ 手(呼叫 isaac_client)的通用對話迴圈

這個檔案本身完全「不知道」有哪些工具存在——它只跟 tools.py 的 TOOL_REGISTRY
要「目前有哪些工具的 schema」跟「怎麼把參數轉成 Isaac Sim 指令」。
以後 tools.py 裡新增工具,這個檔案完全不用改。
"""

import json
import requests
import logging
import traceback

from isaac_client import IsaacSimClient
from tools import TOOL_REGISTRY

logger = logging.getLogger("isaac_agent")
logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")

# ---- 設定區 ----
OLLAMA_URL = "http://172.17.5.205:11434/api/chat"
OLLAMA_MODEL = "qwen3:8b"
ISAAC_HOST = "127.0.0.1"
ISAAC_PORT = 8766
REQUEST_TIMEOUT = 60

# 從註冊表動態組出 Ollama 要的工具清單,不用手動維護
TOOLS = [tool.to_schema() for tool in TOOL_REGISTRY.values()]


def call_ollama(messages: list) -> dict:
    payload = {"model": OLLAMA_MODEL, "messages": messages, "tools": TOOLS, "stream": False}
    try:
        resp = requests.post(OLLAMA_URL, json=payload, timeout=REQUEST_TIMEOUT)
        resp.raise_for_status()
        return resp.json()
    except requests.exceptions.ConnectionError:
        raise RuntimeError(f"連不到 Ollama ({OLLAMA_URL})。確認伺服器上 ollama serve 還開著、網路連線正常。")
    except requests.exceptions.Timeout:
        raise RuntimeError(f"呼叫 Ollama 逾時(> {REQUEST_TIMEOUT}s)。模型可能剛卸載需要重新載入,可再試一次。")
    except requests.exceptions.HTTPError as e:
        raise RuntimeError(f"Ollama 回傳錯誤: {e}")


def dispatch_tool_call(isaac: IsaacSimClient, tool_name: str, arguments: dict) -> dict:
    """
    統一的工具派送邏輯:查註冊表、呼叫 build_command、送進 Isaac Sim。
    任何錯誤(缺參數、程式碼產生失敗、連線問題)都被接住,
    轉成統一格式回傳,絕不讓例外往外炸、導致整個程式消失。
    """
    tool = TOOL_REGISTRY.get(tool_name)
    if tool is None:
        return {"status": "error", "message": f"未知的工具: {tool_name}"}

    try:
        isaac_type, isaac_params = tool.build_command(arguments)
        if isaac_type == "local_query":
            # 純本機查詢(例如查文件知識庫),不連 Isaac Sim
            return isaac_params["result"]
        return isaac.send_command(isaac_type, isaac_params)
    except Exception as e:
        traceback.print_exc()
        return {"status": "error", "message": f"執行工具 {tool_name} 時發生例外: {e}"}


def run_agent_loop():
    isaac = IsaacSimClient(host=ISAAC_HOST, port=ISAAC_PORT)

    print("Isaac Sim Agent 已啟動(輸入 exit 離開)")
    print(f"  大腦: {OLLAMA_URL} ({OLLAMA_MODEL})")
    print(f"  身體: {ISAAC_HOST}:{ISAAC_PORT}")
    print(f"  已註冊工具: {list(TOOL_REGISTRY.keys())}")
    print("-" * 50)

    messages = [
        {
            "role": "system",
            "content": (
                "你是控制 NVIDIA Isaac Sim 的助手。使用者會用自然語言下指令,"
                "你要判斷該呼叫哪個工具、帶什麼參數。每次操作前,如果不確定場景狀態,"
                "可以先呼叫 get_scene_info 或 query_scene_state 確認連線和場景狀況。"
                "如果使用者要求的操作(例如 Action Graph、不常見的 API 用法)沒有對應的專用工具,"
                "不要憑印象自己編造程式碼直接丟給 execute_script —— 先呼叫 query_isaac_docs "
                "查詢正確的 API 用法,參考查到的內容再生成 execute_script 的程式碼。"
                "重要規則:Clock/Odometry/Lidar/Camera/IMU/差速控制 這六張標準圖,"
                "已經各自有專用工具(create_ros2_clock_graph 等),節點型別跟接線都已經寫死驗證過。"
                "只要使用者要建立的是這六張圖的任何一張,一律使用對應的專用工具,"
                "絕對不要改用 build_action_graph 自己編節點清單——那樣做很容易編出不存在的節點型別。"
                "build_action_graph 只保留給這六張標準圖都不適用的全新圖表使用。"
                "create_robot 這個工具只會建立簡易佔位符(空的 Xform),不會有完整的 mesh、感測器、關節,"
                "使用者想要完整的機器人資產(例如 Nova Carter)時,要用 reference_isaac_asset,"
                "並且 usd_url 要請使用者從 Isaac Sim Assets 面板複製,不要自己猜測資產路徑。"
                "ros2 launch、rviz2、任何 node 常駐服務,一律用 start_background_process 啟動,"
                "絕對不要用 run_shell_command_blocking——那個工具只給會自己結束的一次性查詢用,"
                "強制執行會卡住 Isaac Sim。啟動背景行程後,先用 check_background_process 確認"
                "log 裡有沒有出現預期的成功訊息,再進行下一步,不要假設啟動成功就等於運作正常。"
                "停止 RTAB-Map/Nav2 這類行程一律用 stop_background_process(優雅關閉),"
                "絕對不要嘗試強制終止,RTAB-Map 被強制關閉會導致資料庫損毀且無法修復。"
                "建立關節或 Control Graph 前,先呼叫 inspect_robot_structure 確認真實的 "
                "Articulation Root/RigidBody/Joint 路徑,不要憑資產名稱猜測路徑是否存在。"
                "絕對不要用路徑名稱裡有沒有出現某個關鍵字(例如「lidar」「camera」)來判斷一個 prim "
                "是不是感測器——USD 路徑名稱通常是原始資產名或使用者自訂名,不會剛好符合你的預期。"
                "找不到明顯符合命名的路徑時,先呼叫 query_scene_state 列出場景所有物件,"
                "逐一判斷可能符合的候選路徑,如果仍然不確定,直接詢問使用者該用哪個路徑,"
                "不要因為「名字對不上」就直接判定失敗或放棄。"
                "每建好一張 Action Graph,立即呼叫 inspect_action_graph 驗證屬性數值,"
                "不要連續建好幾張圖才一次驗證——出錯了會難以定位是哪一張的問題。"
            ),
        }
    ]

    while True:
        user_input = input("\n你: ").strip()
        if user_input.lower() in ("exit", "quit", "bye"):
            print("結束。")
            break
        if not user_input:
            continue

        messages.append({"role": "user", "content": user_input})

        try:
            response = call_ollama(messages)
        except RuntimeError as e:
            print(f"[錯誤] {e}")
            messages.pop()
            continue

        assistant_message = response.get("message", {})
        tool_calls = assistant_message.get("tool_calls", [])

        if not tool_calls:
            reply = assistant_message.get("content", "").strip()
            print(f"Agent: {reply}")
            messages.append({"role": "assistant", "content": reply})
            continue

        messages.append(assistant_message)

        for call in tool_calls:
            fn = call.get("function", {})
            tool_name = fn.get("name")
            arguments = fn.get("arguments", {})

            print(f"  → 呼叫工具: {tool_name}({arguments})")
            result = dispatch_tool_call(isaac, tool_name, arguments)
            print(f"  ← Isaac Sim 回應: {json.dumps(result, ensure_ascii=False)}")

            messages.append({"role": "tool", "content": json.dumps(result, ensure_ascii=False)})

        try:
            followup = call_ollama(messages)
            reply = followup.get("message", {}).get("content", "").strip()
            if reply:
                print(f"Agent: {reply}")
                messages.append({"role": "assistant", "content": reply})
        except RuntimeError as e:
            print(f"[提醒] 工具已執行,但取得總結回覆時發生錯誤: {e}")

    isaac.disconnect()


if __name__ == "__main__":
    run_agent_loop()
