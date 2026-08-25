"""
build_docs_index.py — 把 Isaac Sim 文件切段、建立向量索引

用法:
  1. 把要納入知識庫的文件存成 .txt 或 .md,放進 ~/isaac_docs/ 資料夾
     (建議只放你實際會用到的:joint API、physics API、omni.kit.commands 清單,
      不要整站塞進來,兩週內處理不完,而且查詢時噪音也會變多)
  2. 跑這支腳本,產生 docs_index.pkl(向量索引檔)
  3. tools.py 裡的 QueryIsaacDocsTool 會讀這個檔案做查詢

用 Ollama 的 nomic-embed-text 模型做 embedding,不需要額外的向量資料庫套件,
資料量小(幾百段文字)的話,單純算 cosine similarity 就夠快,不需要 FAISS 這類東西。
"""

import os
import pickle
import requests

OLLAMA_URL = "http://172.17.5.205:11434/api/embeddings"
EMBED_MODEL = "nomic-embed-text"
DOCS_DIR = os.path.expanduser("~/isaac_docs")
INDEX_PATH = os.path.expanduser("~/isaac_docs/docs_index.pkl")

CHUNK_SIZE = 800  # 字元數,加大一點確保標題+表格內容能留在同一段


def chunk_text(text: str, chunk_size: int = CHUNK_SIZE) -> list:
    """
    依段落(空行)切,但用「累積式」做法:小段落(例如單獨一行標題)
    會先跟後面的段落合併,直到接近 chunk_size 才真正切開。
    這是為了修正一個實測發現的 bug——如果單純每個空行都切開,
    像「### 節點清單與型別字串」這種標題會跟它下面的表格內容被拆成
    兩個獨立段落,標題本身變成一個幾乎沒有資訊量的段落,
    卻可能在多個章節重複出現、排擠掉真正有內容的段落。
    """
    paragraphs = [p.strip() for p in text.split("\n\n") if p.strip()]
    chunks = []
    current = ""
    for p in paragraphs:
        if len(p) > chunk_size:
            # 單一段落本身就超過大小,先把目前累積的存起來,再硬切這個大段落
            if current:
                chunks.append(current)
                current = ""
            for i in range(0, len(p), chunk_size):
                chunks.append(p[i:i + chunk_size])
            continue

        candidate = f"{current}\n\n{p}" if current else p
        if len(candidate) <= chunk_size:
            current = candidate
        else:
            chunks.append(current)
            current = p

    if current:
        chunks.append(current)
    return chunks


def get_embedding(text: str) -> list:
    resp = requests.post(OLLAMA_URL, json={"model": EMBED_MODEL, "prompt": text}, timeout=30)
    resp.raise_for_status()
    return resp.json()["embedding"]


def build_index():
    if not os.path.isdir(DOCS_DIR):
        print(f"找不到 {DOCS_DIR},先建立這個資料夾並放入文件檔案")
        return

    entries = []  # 每筆: {"source": 檔名, "text": 段落內容, "embedding": [...]}
    for filename in os.listdir(DOCS_DIR):
        if not (filename.endswith(".txt") or filename.endswith(".md")):
            continue
        path = os.path.join(DOCS_DIR, filename)
        with open(path, "r", encoding="utf-8") as f:
            content = f.read()

        chunks = chunk_text(content)
        print(f"{filename}: 切成 {len(chunks)} 段")

        for chunk in chunks:
            try:
                embedding = get_embedding(chunk)
                entries.append({"source": filename, "text": chunk, "embedding": embedding})
            except Exception as e:
                print(f"  embedding 失敗,跳過這段: {e}")

    with open(INDEX_PATH, "wb") as f:
        pickle.dump(entries, f)

    print(f"完成,共索引 {len(entries)} 段,存到 {INDEX_PATH}")


if __name__ == "__main__":
    build_index()
