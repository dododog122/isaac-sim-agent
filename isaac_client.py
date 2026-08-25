"""
isaac_client.py — 對應「橋樑」這一層的底層通訊模組

職責:純粹負責跟 Isaac Sim 裡的 isaac_sim_mcp_extension(port 8766)講話。
不涉及 Ollama、不涉及自然語言理解,只做「送一個 command,拿回一個 response」這件事。

協議規格(從你工作站上的 extension.py / server.py 原始碼確認,不是憑空猜測):
  送出: {"type": "<command_type>", "params": {...}}   一次性 JSON,sendall() 送出
  收回: {"status": "success"|"error", "result": ..., "message": ...}

關鍵細節(這是可靠性的核心,原始碼裡就是這樣處理的):
  TCP 是串流協議,一次 recv() 不保證收到完整 JSON。
  正確做法是「持續接收並疊加到 buffer,每次嘗試 json.loads(buffer),
  失敗就繼續收,直到成功解析出完整 JSON 為止」。
  這裡完全比照你 extension.py 裡 handle_client() 的邏輯來實作。
"""

import json
import socket
import logging

logger = logging.getLogger("isaac_client")
logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")


class IsaacSimClient:
    def __init__(self, host: str = "127.0.0.1", port: int = 8766, timeout: float = 300.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock = None

    def connect(self) -> bool:
        """建立 TCP 連線。回傳 True/False,不丟例外,方便呼叫端用 if 判斷。"""
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(10.0)  # 連線本身給短一點的 timeout,避免卡死
            self.sock.connect((self.host, self.port))
            logger.info(f"已連線到 Isaac Sim {self.host}:{self.port}")
            return True
        except Exception as e:
            logger.error(f"連線失敗: {e}")
            self.sock = None
            return False

    def disconnect(self):
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _receive_full_response(self, buffer_size: int = 16384) -> bytes:
        """
        持續接收資料直到能成功解析出完整 JSON。
        這是整個協議裡最容易寫錯、但也是最關鍵的部分——
        TCP 不保證一次 recv() 就拿到完整訊息,尤其 execute_script
        這種指令回傳的內容可能很長,一定會分好幾次 recv()。
        """
        self.sock.settimeout(self.timeout)
        data = b""
        while True:
            chunk = self.sock.recv(buffer_size)
            if not chunk:
                # 對方關閉連線,但手上已經有一些資料時,仍嘗試解析看看
                if data:
                    break
                raise ConnectionError("連線中斷,且未收到任何資料")
            data += chunk
            try:
                json.loads(data.decode("utf-8"))
                # 能成功解析,代表這就是完整的一包 JSON
                break
            except (json.JSONDecodeError, UnicodeDecodeError):
                # 還沒收完整,繼續收
                continue
        return data

    def send_command(self, command_type: str, params: dict = None) -> dict:
        """
        送一個指令、拿一個結果。這是外部唯一該呼叫的入口。

        可靠性設計:
        - 如果目前沒連線,自動嘗試 connect() 一次
        - 任何失敗都回傳統一格式 {"status": "error", "message": "..."},
          不讓例外直接炸到呼叫端,方便上層 agent 邏輯統一處理
        """
        if not self.sock:
            if not self.connect():
                return {"status": "error", "message": f"無法連線到 Isaac Sim ({self.host}:{self.port})"}

        command = {"type": command_type, "params": params or {}}

        try:
            logger.info(f"送出指令: {command_type}, 參數: {params}")
            self.sock.sendall(json.dumps(command).encode("utf-8"))

            response_data = self._receive_full_response()
            response = json.loads(response_data.decode("utf-8"))
            logger.info(f"收到回應,status={response.get('status', 'unknown')}")
            return response

        except socket.timeout:
            logger.error(f"等待回應逾時(> {self.timeout}s)")
            self.disconnect()
            return {"status": "error", "message": "等待 Isaac Sim 回應逾時"}
        except Exception as e:
            logger.error(f"送出指令時發生錯誤: {e}")
            self.disconnect()
            return {"status": "error", "message": str(e)}


if __name__ == "__main__":
    # 最小驗證:不需要 Ollama、不需要 agent 邏輯,
    # 單獨跑這個檔案就能測試「橋樑」這一層本身通不通。
    client = IsaacSimClient(host="127.0.0.1", port=8766)
    result = client.send_command("get_scene_info")
    print(json.dumps(result, indent=2, ensure_ascii=False))
    client.disconnect()
