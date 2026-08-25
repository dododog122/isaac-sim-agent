"""
tools.py — 工具定義集中管理的地方

設計原則:每個工具是一個獨立的 class,只需要定義三件事:
  1. name / description / parameters  —— 給 Qwen3 看的工具說明(標準 tool-calling schema)
  2. build_command(params)            —— 把 Qwen3 傳來的參數,轉成要送給 Isaac Sim 的
                                          (command_type, command_params)

之後要加新工具(例如 create_joint_aligned),只要在這個檔案裡多寫一個 class,
用 @register_tool 裝飾,isaac_agent.py 完全不用改一行——
它是透過 TOOL_REGISTRY 動態讀取所有已註冊的工具。

兩種工具類型:
  (a) 直接對應 isaac_sim_mcp_extension 原生 handler 的工具
      (get_scene_info、create_physics_scene、create_robot、omni_kit_command)
      → build_command 直接回傳 (isaac原生的type字串, 原封不動的params)

  (b) extension 沒有原生支援、透過 execute_script 送一段生成程式碼進去的工具
      (create_material、apply_physics_by_type、set_transform、import_cad_asset、query_scene_state)
      → build_command 內部組出一段 Python 程式碼字串,回傳 ("execute_script", {"code": ...})
"""

TOOL_REGISTRY = {}


def register_tool(cls):
    """裝飾器:把工具 class 實例化後,依名稱掛進全域註冊表。"""
    instance = cls()
    TOOL_REGISTRY[instance.name] = instance
    return cls


class BaseTool:
    name: str = None
    description: str = None
    parameters: dict = {"type": "object", "properties": {}}

    def to_schema(self) -> dict:
        """轉成 Ollama tool-calling 需要的標準格式,isaac_agent.py 會呼叫這個組 TOOLS 清單。"""
        return {
            "type": "function",
            "function": {
                "name": self.name,
                "description": self.description,
                "parameters": self.parameters,
            },
        }

    def build_command(self, params: dict) -> tuple:
        """
        回傳 (isaac_command_type, isaac_command_params),
        由 isaac_agent.py 統一呼叫 isaac_client.send_command(*build_command結果)。
        子類別必須覆寫這個方法。
        """
        raise NotImplementedError(f"{self.name} 沒有實作 build_command")


# ---------------------------------------------------------------------------
# (a) 直接對應 extension 原生 handler 的工具
# ---------------------------------------------------------------------------

@register_tool
class GetSceneInfoTool(BaseTool):
    name = "get_scene_info"
    description = (
        "純粹確認 Isaac Sim 連線是否正常(回傳 pong),不會列出場景物件清單。"
        "想知道場景裡有哪些物件,要呼叫 query_scene_state,不是這個。"
    )
    parameters = {"type": "object", "properties": {}}

    def build_command(self, params):
        return "get_scene_info", {}


@register_tool
class CreatePhysicsSceneTool(BaseTool):
    name = "create_physics_scene"
    description = "建立一個物理場景,可包含地板與重力設定,是加入其他物件/機器人前的必要步驟。"
    parameters = {
        "type": "object",
        "properties": {
            "floor": {"type": "boolean", "description": "是否建立地板,預設 true"},
            "gravity": {"type": "array", "items": {"type": "number"}, "description": "重力向量,例如 [0, -0.981, 0]"},
            "scene_name": {"type": "string", "description": "場景名稱"},
        },
    }

    def build_command(self, params):
        return "create_physics_scene", params


@register_tool
class CreateRobotTool(BaseTool):
    name = "create_robot"
    description = "在場景中指定位置建立一個機器人。"
    parameters = {
        "type": "object",
        "properties": {
            "robot_type": {"type": "string", "enum": ["franka", "jetbot", "carter", "g1", "go1"], "description": "機器人類型"},
            "position": {"type": "array", "items": {"type": "number"}, "description": "[x, y, z] 座標"},
        },
        "required": ["robot_type"],
    }

    def build_command(self, params):
        return "create_robot", params


@register_tool
class OmniKitCommandTool(BaseTool):
    name = "omni_kit_command"
    description = "執行一個 Omniverse Kit 指令,例如建立基本幾何物件(方塊、球體等),可指定路徑名稱。"
    parameters = {
        "type": "object",
        "properties": {
            "command": {"type": "string", "description": "例如 CreatePrim"},
            "prim_type": {"type": "string", "description": "例如 Cube, Sphere, Cylinder"},
            "prim_path": {
                "type": "string",
                "description": "指定建立後的 USD path,例如 /World/Base。不給的話 Isaac Sim 會自動取名(例如 /World/Cube)",
            },
        },
        "required": ["command", "prim_type"],
    }

    def build_command(self, params):
        command = params.get("command")
        prim_type = params.get("prim_type")
        if not command or not prim_type:
            raise ValueError(f"omni_kit_command 缺少必要參數,Qwen3 實際傳來的參數是: {params}")

        prim_path = params.get("prim_path")

        # 重要:isaac-sim-mcp 原生的 "omini_kit_command" handler 只接受
        # command/prim_type 兩個參數,不支援指定 prim_path(實測會直接 TypeError)。
        # 要能自訂路徑,必須改走 execute_script,直接呼叫真正的 Kit 指令,
        # 那個指令本身是支援 prim_path 參數的,只是 extension.py 的包裝沒有轉發這個參數。
        lines = ["import omni.kit.commands"]
        if prim_path:
            lines.append(f'omni.kit.commands.execute("{command}", prim_type="{prim_type}", prim_path="{prim_path}")')
        else:
            lines.append(f'omni.kit.commands.execute("{command}", prim_type="{prim_type}")')

        return "execute_script", {"code": "\n".join(lines)}


# ---------------------------------------------------------------------------
# (b) 透過 execute_script 送生成程式碼的工具
# ---------------------------------------------------------------------------

@register_tool
class ExecuteScriptTool(BaseTool):
    name = "execute_script"
    description = "在 Isaac Sim 裡直接執行一段任意 Python 程式碼,用於前面工具做不到的自訂操作。"
    parameters = {
        "type": "object",
        "properties": {"code": {"type": "string", "description": "要執行的 Python 程式碼"}},
        "required": ["code"],
    }

    def build_command(self, params):
        return "execute_script", params


@register_tool
class CreateMaterialTool(BaseTool):
    name = "create_material"
    description = (
        "幫指定物件建立/套用材質。支援純色,或者 Albedo/Roughness/Metallic/Normal/AO 貼圖。"
        "只要有提到顏色(例如「黃色的方塊」)或任何材質屬性(反光、粗糙、貼圖)就呼叫這個。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "prim_path": {"type": "string", "description": "物件的 USD path,例如 /World/Cube"},
            "color": {"type": "array", "items": {"type": "number"}, "description": "RGB 純色,0~1 之間,例如黃色是 [1.0, 1.0, 0.0]"},
            "roughness": {"type": "number", "description": "表面粗糙度 0~1,越低越光滑"},
            "metallic": {"type": "number", "description": "金屬度 0~1"},
            "albedo_texture": {"type": "string", "description": "Albedo/底色貼圖檔案路徑"},
            "normal_texture": {"type": "string", "description": "Normal map 貼圖檔案路徑"},
            "ao_texture": {"type": "string", "description": "AO 貼圖檔案路徑(有給才會開啟 AO,避免全黑)"},
        },
        "required": ["prim_path"],
    }

    def build_command(self, params):
        prim_path = params.get("prim_path")
        if not prim_path:
            raise ValueError(f"create_material 缺少 prim_path,Qwen3 實際傳來的參數是: {params}")

        color = params.get("color")
        roughness = params.get("roughness")
        metallic = params.get("metallic")
        albedo_texture = params.get("albedo_texture")
        normal_texture = params.get("normal_texture")
        ao_texture = params.get("ao_texture")

        lines = [
            "import omni.kit.commands",
            "from pxr import UsdShade, Sdf",
            "stage = omni.usd.get_context().get_stage()",
            f'mat_path = "{prim_path}_material"',
            "omni.kit.commands.execute(",
            '    "CreateMdlMaterialPrim",',
            '    mtl_url="OmniPBR.mdl",',
            '    mtl_name="OmniPBR",',
            "    mtl_path=mat_path,",
            ")",
            'shader = UsdShade.Shader(stage.GetPrimAtPath(mat_path + "/Shader"))',
        ]
        if color:
            lines.append(f'shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(tuple({list(color)}))')
        if roughness is not None:
            lines.append(f'shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set({roughness})')
        if metallic is not None:
            lines.append(f'shader.CreateInput("metallic_constant", Sdf.ValueTypeNames.Float).Set({metallic})')
        if albedo_texture:
            lines.append(f'shader.CreateInput("diffuse_texture", Sdf.ValueTypeNames.Asset).Set("{albedo_texture}")')
        if normal_texture:
            lines.append(f'shader.CreateInput("normalmap_texture", Sdf.ValueTypeNames.Asset).Set("{normal_texture}")')
        if ao_texture:
            lines.append(f'shader.CreateInput("ao_texture", Sdf.ValueTypeNames.Asset).Set("{ao_texture}")')
            lines.append('shader.CreateInput("enable_ao", Sdf.ValueTypeNames.Bool).Set(True)')

        lines.append('material = UsdShade.Material(stage.GetPrimAtPath(mat_path))')
        lines.append(f'UsdShade.MaterialBindingAPI(stage.GetPrimAtPath("{prim_path}")).Bind(material)')

        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class ApplyPhysicsByTypeTool(BaseTool):
    name = "apply_physics_by_type"
    description = (
        "依物件類型自動加上對應的物理屬性(Rigid Body + Collider)。"
        "static=牆/桌用 triangle_mesh、rigid=一般剛體用 convex_hull、"
        "hollow=中空物體(杯子)用 sdf_mesh、door=可開合門片用 convex_hull(之後需另外加 Joint)。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "prim_path": {"type": "string", "description": "物件的 USD path,例如 /World/Cup"},
            "object_type": {"type": "string", "enum": ["static", "rigid", "hollow", "door"], "description": "物件類型,判斷不確定時優先猜 rigid"},
        },
        "required": ["prim_path", "object_type"],
    }

    APPROXIMATION_MAP = {"static": "triangle_mesh", "rigid": "convex_hull", "hollow": "sdf_mesh", "door": "convex_hull"}

    def build_command(self, params):
        prim_path = params.get("prim_path")
        object_type = params.get("object_type")
        if not prim_path or not object_type:
            raise ValueError(f"apply_physics_by_type 缺少必要參數,Qwen3 實際傳來的參數是: {params}")

        approximation = self.APPROXIMATION_MAP.get(object_type, "convex_hull")
        needs_rigid_body = object_type != "static"

        lines = [
            "import omni.kit.commands",
            "from pxr import UsdPhysics",
            f'prim_path = "{prim_path}"',
            "stage = omni.usd.get_context().get_stage()",
            "prim = stage.GetPrimAtPath(prim_path)",
        ]
        if object_type == "static":
            # 明確移除既有的 Rigid Body,避免物件先前被設成 rigid/hollow 時狀態疊加殘留
            lines.append("if prim.HasAPI(UsdPhysics.RigidBodyAPI):")
            lines.append("    prim.RemoveAPI(UsdPhysics.RigidBodyAPI)")

        lines.append(f'omni.kit.commands.execute("SetStaticCollider", path=prim_path, approximationShape="{approximation}")')
        if needs_rigid_body:
            lines.append(f'omni.kit.commands.execute("SetRigidBody", path=prim_path, approximationShape="{approximation}", kinematic=False)')

        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class SetTransformTool(BaseTool):
    name = "set_transform"
    description = "設定物件的位置/旋轉/縮放。每次呼叫是直接覆蓋設定,不會疊加;沒指定的欄位會用預設值(位置0、旋轉0、縮放1),不會保留物件原本的值。"
    parameters = {
        "type": "object",
        "properties": {
            "prim_path": {"type": "string", "description": "物件的 USD path"},
            "translate": {"type": "array", "items": {"type": "number"}, "description": "[x, y, z] 位置"},
            "rotate_euler": {"type": "array", "items": {"type": "number"}, "description": "[x, y, z] 歐拉角,單位:度"},
            "scale": {"type": "array", "items": {"type": "number"}, "description": "[x, y, z] 縮放倍率"},
        },
        "required": ["prim_path"],
    }

    def build_command(self, params):
        prim_path = params.get("prim_path")
        if not prim_path:
            raise ValueError(f"set_transform 缺少 prim_path,Qwen3 實際傳來的參數是: {params}")

        translate = params.get("translate", [0, 0, 0])
        rotate_euler = params.get("rotate_euler", [0, 0, 0])
        scale = params.get("scale", [1, 1, 1])

        # 重要:TransformPrimSRT 這個 Kit 指令要求 translation/rotation/scale
        # 三個參數必須同時給滿,只給部分會導致底層對缺少的參數傳 None,
        # Gf.Vec3d(None) 直接崩潰(實測驗證過的行為,不是憑猜測)。
        # 所以這裡一律補齊三者,沒指定的用單位變換(0 位移、0 旋轉、1 倍縮放)。
        lines = [
            "import omni.kit.commands",
            "from pxr import Gf",
            f'prim_path = "{prim_path}"',
            f"kwargs = {{'new_translation': Gf.Vec3d{tuple(translate)}, "
            f"'new_rotation_euler': Gf.Vec3d{tuple(rotate_euler)}, "
            f"'new_scale': Gf.Vec3d{tuple(scale)}}}",
            'omni.kit.commands.execute("TransformPrimSRT", path=prim_path, **kwargs)',
        ]

        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class ImportCadAssetTool(BaseTool):
    name = "import_cad_asset"
    description = (
        "從本機硬碟匯入 STL/OBJ 檔案到場景裡(不是從 Isaac Sim 內建資產庫)。"
        "STL 通常單位是 mm,匯入 Isaac Sim(單位是公尺)預設會自動縮小 1000 倍(scale=0.001);"
        "OBJ 等其他格式預設不縮放(scale=1.0)。使用者有明確指定縮放倍率時,以使用者指定為準。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "file_path": {"type": "string", "description": "本機檔案的絕對路徑,例如 /home/dododog/isaac_scene_assets/mug.STL"},
            "prim_path": {"type": "string", "description": "匯入後要放在場景裡的 USD path,例如 /World/Mug"},
            "scale": {"type": "number", "description": "縮放倍率。不確定時,STL 給 0.001,其他格式給 1.0"},
        },
        "required": ["file_path", "prim_path"],
    }

    def build_command(self, params):
        file_path = params.get("file_path")
        prim_path = params.get("prim_path")
        if not file_path or not prim_path:
            raise ValueError(f"import_cad_asset 缺少必要參數,Qwen3 實際傳來的參數是: {params}")

        scale = params.get("scale")
        if scale is None:
            scale = 0.001 if file_path.lower().endswith(".stl") else 1.0

        # 重要架構限制:Isaac Sim 的 execute_script 是跑在「已經在運行」的事件迴圈裡面
        # (extension.py 的 execute_wrapper 本身就是一個 async task),
        # 所以不能用 run_until_complete() 那種「同步阻塞等待」的寫法——
        # 那等於在轉動中的迴圈裡再塞一個阻塞式等待,會直接跟 Kit 自己的排程衝突炸掉。
        # 正確做法是用 ensure_future() 把工作排進既有迴圈,轉檔完成後用 callback 接續動作。
        # 代價:這個工具會立刻回傳「已開始轉檔」,不會等轉檔真的完成才回應——
        # 完成狀態要另外用 query_scene_state 或 get_scene_info 確認。
        lines = [
            "import omni.kit.asset_converter as converter",
            "import omni.usd",
            "import omni.kit.commands",
            "import asyncio",
            "import carb",
            "from pxr import Gf",
            f'src_path = "{file_path}"',
            f'dst_path = "{file_path}.usd"',
            f'prim_path = "{prim_path}"',
            f'scale = {scale}',
            "",
            "async def _convert_and_place():",
            "    task_manager = converter.get_instance()",
            "    task = task_manager.create_converter_task(src_path, dst_path)",
            "    success = await task.wait_until_finished()",
            "    if not success:",
            '        carb.log_error(f"CAD 匯入轉檔失敗: {src_path}")',
            "        return",
            "    stage = omni.usd.get_context().get_stage()",
            '    prim = stage.DefinePrim(prim_path, "Xform")',
            "    prim.GetReferences().AddReference(dst_path)",
            "    omni.kit.commands.execute('TransformPrimSRT', path=prim_path, new_scale=Gf.Vec3d(scale, scale, scale))",
            f'    carb.log_info(f"CAD 匯入完成: {{prim_path}}")',
            "",
            "asyncio.ensure_future(_convert_and_place())",
            'result = "轉檔已排程開始,完成後會出現在場景裡(非同步,不會立即完成)"',
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class CreateJointAlignedTool(BaseTool):
    name = "create_joint_aligned"
    description = (
        "在兩個物件之間建立關節(joint),讓它們可以相對運動或被固定連接。"
        "revolute=旋轉關節(門、輪子、機械臂關節),prismatic=滑動關節(抽屜、直線軌道),"
        "fixed=固定死(不能動,純粹接合兩個物件)。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "joint_name": {"type": "string", "description": "關節的 USD path,例如 /World/Joints/ArmJoint1"},
            "body0_path": {"type": "string", "description": "第一個物件(通常是基座/父件)的 USD path"},
            "body1_path": {"type": "string", "description": "第二個物件(會相對第一個運動)的 USD path"},
            "joint_type": {"type": "string", "enum": ["revolute", "prismatic", "fixed"], "description": "關節類型"},
            "axis": {
                "type": "string",
                "enum": ["X", "Y", "Z"],
                "description": "旋轉軸或滑動軸,revolute/prismatic 才需要,fixed 不需要",
            },
            "lower_limit": {"type": "number", "description": "運動下限(度數給 revolute,距離給 prismatic),不給則不限制"},
            "upper_limit": {"type": "number", "description": "運動上限,不給則不限制"},
        },
        "required": ["joint_name", "body0_path", "body1_path", "joint_type"],
    }

    def build_command(self, params):
        joint_name = params.get("joint_name")
        body0_path = params.get("body0_path")
        body1_path = params.get("body1_path")
        joint_type = params.get("joint_type")
        if not all([joint_name, body0_path, body1_path, joint_type]):
            raise ValueError(f"create_joint_aligned 缺少必要參數,Qwen3 實際傳來的參數是: {params}")

        axis = params.get("axis", "Z")
        lower_limit = params.get("lower_limit")
        upper_limit = params.get("upper_limit")

        type_class_map = {
            "revolute": "UsdPhysics.RevoluteJoint",
            "prismatic": "UsdPhysics.PrismaticJoint",
            "fixed": "UsdPhysics.FixedJoint",
        }
        joint_class = type_class_map[joint_type]

        lines = [
            "from pxr import UsdPhysics, Gf",
            "stage = omni.usd.get_context().get_stage()",
            f'joint = {joint_class}.Define(stage, "{joint_name}")',
            f'joint.CreateBody0Rel().SetTargets(["{body0_path}"])',
            f'joint.CreateBody1Rel().SetTargets(["{body1_path}"])',
        ]
        if joint_type in ("revolute", "prismatic"):
            lines.append(f'joint.CreateAxisAttr("{axis}")')
            if lower_limit is not None:
                lines.append(f'joint.CreateLowerLimitAttr({lower_limit})')
            if upper_limit is not None:
                lines.append(f'joint.CreateUpperLimitAttr({upper_limit})')

        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class QueryIsaacDocsTool(BaseTool):
    name = "query_isaac_docs"
    description = (
        "查詢 Isaac Sim 官方文件知識庫,用來確認正確的 API 用法、參數名稱、關節類型等。"
        "當你不確定某個 Isaac Sim/USD API 是否存在、或者不確定正確用法時,先呼叫這個工具查證,"
        "不要憑印象自己編造 API 名稱。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "query": {"type": "string", "description": "要查詢的問題或關鍵字,例如「怎麼建立 revolute joint」"},
        },
        "required": ["query"],
    }

    def __init__(self):
        import os
        self.index_path = os.path.expanduser("~/isaac_docs/docs_index.pkl")
        self._entries = None

    def _load_index(self):
        import pickle
        if self._entries is None:
            try:
                with open(self.index_path, "rb") as f:
                    self._entries = pickle.load(f)
            except FileNotFoundError:
                self._entries = []
        return self._entries

    def build_command(self, params):
        # 這個工具不碰 Isaac Sim,純粹查本機文件索引,直接回傳結果,
        # 不透過 isaac_client 送出去 —— 但為了跟其他工具介面一致,
        # 用一個特殊的 isaac_type "local_query" 讓 isaac_agent.py 知道不用連 Isaac Sim。
        query = params.get("query")
        if not query:
            raise ValueError(f"query_isaac_docs 缺少 query 參數,Qwen3 實際傳來的參數是: {params}")

        entries = self._load_index()
        if not entries:
            return "local_query", {
                "result": {"status": "error", "message": "知識庫索引還沒建立,先跑 build_docs_index.py"}
            }

        import requests
        import numpy as np

        resp = requests.post(
            "http://172.17.5.205:11434/api/embeddings",
            json={"model": "nomic-embed-text", "prompt": query},
            timeout=30,
        )
        query_vec = np.array(resp.json()["embedding"])

        scored = []
        for e in entries:
            v = np.array(e["embedding"])
            sim = float(np.dot(query_vec, v) / (np.linalg.norm(query_vec) * np.linalg.norm(v)))
            scored.append((sim, e))
        scored.sort(key=lambda x: x[0], reverse=True)

        top_k = scored[:5]
        result_text = "\n---\n".join(f"[{e['source']}] {e['text']}" for _, e in top_k)
        return "local_query", {"result": {"status": "success", "result": result_text}}


@register_tool
class SetJointDriveTool(BaseTool):
    name = "set_joint_drive"
    description = (
        "幫已經建立好的關節加上驅動(馬達),讓它主動轉到目標角度/速度,而不是只能被動運動。"
        "沒有加 drive 的關節只是「允許動」,不會自己動——要讓手臂真的轉起來,一定要呼叫這個。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "joint_path": {"type": "string", "description": "已建立的關節 USD path,例如 /World/Joints/ArmJoint1"},
            "drive_type": {"type": "string", "enum": ["angular", "linear"], "description": "revolute joint 用 angular,prismatic joint 用 linear"},
            "target_position": {"type": "number", "description": "目標角度(度,angular)或目標距離(linear),要做位置控制才給"},
            "target_velocity": {"type": "number", "description": "目標速度,要做速度控制(例如持續旋轉)才給"},
            "stiffness": {"type": "number", "description": "位置控制的彈性係數,數值越大回應越快越硬,預設可用 1000"},
            "damping": {"type": "number", "description": "阻尼係數,數值越大動作越平滑不震盪,預設可用 100"},
            "max_force": {"type": "number", "description": "馬達最大出力,不給則不限制"},
        },
        "required": ["joint_path", "drive_type"],
    }

    def build_command(self, params):
        joint_path = params.get("joint_path")
        drive_type = params.get("drive_type")
        if not joint_path or not drive_type:
            raise ValueError(f"set_joint_drive 缺少必要參數,Qwen3 實際傳來的參數是: {params}")

        target_position = params.get("target_position")
        target_velocity = params.get("target_velocity")
        stiffness = params.get("stiffness", 1000)
        damping = params.get("damping", 100)
        max_force = params.get("max_force")

        lines = [
            "from pxr import UsdPhysics",
            "stage = omni.usd.get_context().get_stage()",
            f'joint_prim = stage.GetPrimAtPath("{joint_path}")',
            f'drive = UsdPhysics.DriveAPI.Apply(joint_prim, "{drive_type}")',
            f"drive.CreateStiffnessAttr({stiffness})",
            f"drive.CreateDampingAttr({damping})",
        ]
        if target_position is not None:
            lines.append(f"drive.CreateTargetPositionAttr({target_position})")
        if target_velocity is not None:
            lines.append(f"drive.CreateTargetVelocityAttr({target_velocity})")
        if max_force is not None:
            lines.append(f"drive.CreateMaxForceAttr({max_force})")

        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class CreateActionGraphTool(BaseTool):
    name = "create_action_graph"
    description = (
        "建立一個 Action Graph(OmniGraph),用節點+連線的方式描述控制邏輯,"
        "例如「每個 frame 觸發一次」接到「印出文字」或「控制關節」。"
        "適合需要持續、依 frame 觸發的邏輯,跟 set_joint_drive(單次設定驅動參數)不同——"
        "如果只是要讓關節持續轉動,優先用 set_joint_drive,更簡單可靠;"
        "只有真的需要條件邏輯、多步驟觸發時才用這個。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "圖的 USD path,例如 /World/ActionGraph"},
            "nodes": {
                "type": "array",
                "description": "要建立的節點清單",
                "items": {
                    "type": "object",
                    "properties": {
                        "name": {"type": "string", "description": "節點自訂名稱,例如 OnTick"},
                        "type": {"type": "string", "description": "節點類型字串,例如 omni.graph.action.OnTick"},
                    },
                    "required": ["name", "type"],
                },
            },
            "connections": {
                "type": "array",
                "description": "節點之間的連線,格式 [來源節點.腳位, 目標節點.腳位]",
                "items": {
                    "type": "array",
                    "items": {"type": "string"},
                },
            },
            "set_values": {
                "type": "array",
                "description": "設定節點輸入參數的初始值,每項是 [節點.inputs:參數名, 值]",
                "items": {
                    "type": "array",
                },
            },
        },
        "required": ["graph_path", "nodes"],
    }

    def build_command(self, params):
        graph_path = params.get("graph_path")
        nodes = params.get("nodes")
        if not graph_path or not nodes:
            raise ValueError(f"create_action_graph 缺少必要參數,Qwen3 實際傳來的參數是: {params}")

        connections = params.get("connections", [])
        set_values = params.get("set_values", [])

        create_nodes_repr = ", ".join(f'("{n["name"]}", "{n["type"]}")' for n in nodes)
        connect_repr = ", ".join(f'("{c[0]}", "{c[1]}")' for c in connections)
        set_values_repr = ", ".join(f'("{v[0]}", {v[1]!r})' for v in set_values)

        lines = [
            "import omni.graph.core as og",
            "keys = og.Controller.Keys",
            "og.Controller.edit(",
            f'    {{"graph_path": "{graph_path}", "evaluator_name": "execution"}},',
            "    {",
            f"        keys.CREATE_NODES: [{create_nodes_repr}],",
            f"        keys.SET_VALUES: [{set_values_repr}],",
            f"        keys.CONNECT: [{connect_repr}],",
            "    },",
            ")",
        ]
        return "execute_script", {"code": "\n".join(lines)}


def _indent(code: str, spaces: int = 4) -> str:
    prefix = " " * spaces
    return "\n".join(prefix + line if line.strip() else line for line in code.split("\n"))


def _build_graph_script(graph_path: str, nodes: list, connects: list, values: list, verify_attrs: list = None) -> str:
    """
    共用的程式碼產生器,六張標準圖跟通用的 build_action_graph 都呼叫這個。
    集中在一個地方,以後 og.Controller.edit 的呼叫方式若需要調整,只要改這裡。

    verify_attrs: 選填,[(節點名稱, 屬性名稱, 給人看的標籤), ...]
    建圖成功後自動讀取這些屬性的即時值,一起包進回傳結果——
    這樣即使呼叫端忘記另外執行 inspect_action_graph,關鍵欄位是否為空值
    (例如 robotPath 意外是空字串)也能在這次呼叫的結果裡就直接看到,
    不用等後續行為異常才回頭排查。

    重要修正(實測發現):Context.inputs:domainId 這個屬性,如果跟 CREATE_NODES
    塞在同一次 og.Controller.edit() 呼叫裡的 SET_VALUES 一起設定,會出現
    "Failed trying to look up attribute (node=None)" 的錯誤——節點剛建立、
    還沒完全就緒到能被同一次呼叫裡的 SET_VALUES 查找。修正方式是把 domainId
    的設定拆成建圖完成「之後」的獨立步驟,用 og.Controller.attribute().set()
    處理,並且獨立包一層 try/except,就算這步失敗也不會讓整張圖的建立被判定失敗。

    另一項修正(參考 NVIDIA 官方範例程式碼):建圖前主動呼叫 enable_extension()
    確保 isaacsim.ros2.bridge / isaacsim.core.nodes 這兩個常用命名空間對應的
    extension 已載入——今天實測踩過「節點型別找不到,但其實只是 extension
    沒開」這類坑,與其靠使用者去 GUI 手動開,不如每次建圖前用程式碼主動確保。
    """
    ensure_extensions = [
        "from isaacsim.core.utils.extensions import enable_extension",
        "for _ext in ['isaacsim.ros2.bridge', 'isaacsim.core.nodes', 'isaacsim.robot.wheeled_robots', 'isaacsim.sensors.physics']:",
        "    try:",
        "        enable_extension(_ext)",
        "    except Exception:",
        "        pass",
    ]

    domain_value = None
    filtered_values = []
    for v in values:
        if len(v) == 2 and v[0].endswith("Context.inputs:domainId"):
            domain_value = v[1]
        else:
            filtered_values.append(v)

    lines = [
        "import omni.graph.core as og",
        *ensure_extensions,
        "keys = og.Controller.Keys",
        "try:",
        "    (graph, created_nodes, _, _) = og.Controller.edit(",
        f'        {{"graph_path": "{graph_path}", "evaluator_name": "execution"}},',
        "        {",
        f"            keys.CREATE_NODES: {repr(nodes)},",
        f"            keys.CONNECT: {repr(connects)},",
        f"            keys.SET_VALUES: {repr(filtered_values)},",
        "        },",
        "    )",
        f'    verification = {{}}',
    ]
    if domain_value is not None:
        lines.extend([
            "    try:",
            f'        og.Controller.attribute("{graph_path}/Context.inputs:domainId").set({domain_value})',
            '        verification["domainId"] = "設定成功"',
            "    except Exception as _de:",
            '        verification["domainId"] = f"設定失敗(圖本身已建立成功): {_de}"',
        ])
    if verify_attrs:
        lines.append("    node_lookup = {n.get_prim_path().split('/')[-1]: n for n in created_nodes}")
        for node_name, attr_name, label in verify_attrs:
            lines.extend([
                "    try:",
                f'        _n = node_lookup.get("{node_name}")',
                f'        verification["{label}"] = str(_n.get_attribute("{attr_name}").get()) if _n else "節點未找到"',
                "    except Exception as _e:",
                f'        verification["{label}"] = f"讀取失敗: {{_e}}"',
            ])
    lines.extend([
        f'    result = {{"status": "ok", "graph_path": "{graph_path}", "verification": verification}}',
        "except Exception as e:",
        '    result = {"status": "error", "message": str(e)}',
    ])
    return "\n".join(lines)


@register_tool
class CreateRos2ClockGraphTool(BaseTool):
    name = "create_ros2_clock_graph"
    description = "建立標準的 ROS2 Clock 圖,發布 /clock,是六張核心圖裡必須最先建立的一張。節點與接線已寫死,不需要指定型別字串。"
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "圖的路徑,建議 /World/ROS2_clock"},
            "domain_id": {"type": "integer", "description": "DDS Domain ID,團隊約定的數字,預設 0"},
        },
        "required": ["graph_path"],
    }

    def build_command(self, params):
        graph_path = params.get("graph_path")
        if not graph_path:
            raise ValueError(f"create_ros2_clock_graph 缺少 graph_path,實際參數: {params}")
        domain_id = params.get("domain_id", 0)

        nodes = [
            ("OnTick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("QoS", "isaacsim.ros2.bridge.ROS2QoSProfile"),
            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ]
        connects = [
            ("OnTick.outputs:tick", "PublishClock.inputs:execIn"),
            ("Context.outputs:context", "PublishClock.inputs:context"),
            ("QoS.outputs:qosProfile", "PublishClock.inputs:qosProfile"),
            ("SimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
        ]
        values = [("Context.inputs:domainId", domain_id)]

        return "execute_script", {
            "code": _build_graph_script(
                graph_path, nodes, connects, values,
                verify_attrs=[("Context", "inputs:domainId", "domainId(讀回驗證)")],
            )
        }


@register_tool
class CreateRos2OdometryGraphTool(BaseTool):
    name = "create_ros2_odometry_graph"
    description = (
        "建立標準的 ROS2 Odometry + Transform Tree 圖,發布 /odom、動態 TF(odom→base_link)、"
        "靜態 TF(車體→各感測器)。建立前務必先用 inspect_robot_structure 確認 chassis_prim 是真實存在的路徑。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "圖的路徑,建議 /World/ROS2_odom_tf"},
            "chassis_prim": {"type": "string", "description": "機器人車體的根 prim(Xform,不一定等於 Articulation Root)"},
            "child_frame_id": {"type": "string", "description": "車體的 frame 名稱,例如 base_link"},
            "target_prims": {
                "type": "array",
                "items": {"type": "string"},
                "description": "要納入靜態 TF 樹的所有感測器 prim 路徑",
            },
            "domain_id": {"type": "integer", "description": "DDS Domain ID,預設 0"},
        },
        "required": ["graph_path", "chassis_prim", "child_frame_id"],
    }

    def build_command(self, params):
        graph_path = params.get("graph_path")
        chassis_prim = params.get("chassis_prim")
        child_frame_id = params.get("child_frame_id")
        if not all([graph_path, chassis_prim, child_frame_id]):
            raise ValueError(f"create_ros2_odometry_graph 缺少必要參數,實際參數: {params}")

        target_prims = params.get("target_prims", [])
        domain_id = params.get("domain_id", 0)

        nodes = [
            ("OnTick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("QoS", "isaacsim.ros2.bridge.ROS2QoSProfile"),
            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("ComputeOdom", "isaacsim.core.nodes.IsaacComputeOdometry"),
            ("PublishOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
            ("PublishRawTF", "isaacsim.ros2.bridge.ROS2PublishRawTransformTree"),
            ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
        ]
        connects = [
            ("OnTick.outputs:tick", "ComputeOdom.inputs:execIn"),
            ("ComputeOdom.outputs:execOut", "PublishOdom.inputs:execIn"),
            ("ComputeOdom.outputs:execOut", "PublishRawTF.inputs:execIn"),
            ("ComputeOdom.outputs:execOut", "PublishTF.inputs:execIn"),
            ("ComputeOdom.outputs:angularVelocity", "PublishOdom.inputs:angularVelocity"),
            ("ComputeOdom.outputs:linearVelocity", "PublishOdom.inputs:linearVelocity"),
            ("ComputeOdom.outputs:orientation", "PublishOdom.inputs:orientation"),
            ("ComputeOdom.outputs:position", "PublishOdom.inputs:position"),
            ("ComputeOdom.outputs:position", "PublishRawTF.inputs:translation"),
            ("ComputeOdom.outputs:orientation", "PublishRawTF.inputs:rotation"),
            ("Context.outputs:context", "PublishOdom.inputs:context"),
            ("Context.outputs:context", "PublishRawTF.inputs:context"),
            ("Context.outputs:context", "PublishTF.inputs:context"),
            ("QoS.outputs:qosProfile", "PublishOdom.inputs:qosProfile"),
            ("QoS.outputs:qosProfile", "PublishRawTF.inputs:qosProfile"),
            ("QoS.outputs:qosProfile", "PublishTF.inputs:qosProfile"),
            ("SimTime.outputs:simulationTime", "PublishOdom.inputs:timeStamp"),
            ("SimTime.outputs:simulationTime", "PublishRawTF.inputs:timeStamp"),
            ("SimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
        ]
        values = [
            ("Context.inputs:domainId", domain_id),
            ("ComputeOdom.inputs:chassisPrim", [chassis_prim]),
            ("PublishRawTF.inputs:parentFrameId", "odom"),
            ("PublishRawTF.inputs:childFrameId", child_frame_id),
            ("PublishTF.inputs:parentPrim", [chassis_prim]),
            ("PublishTF.inputs:targetPrims", target_prims),
        ]

        return "execute_script", {
            "code": _build_graph_script(
                graph_path, nodes, connects, values,
                verify_attrs=[
                    ("ComputeOdom", "inputs:chassisPrim", "chassisPrim(不應為空)"),
                    ("PublishRawTF", "inputs:childFrameId", "childFrameId(不應為空字串)"),
                    ("PublishTF", "inputs:targetPrims", "targetPrims"),
                ],
            )
        }


@register_tool
class CreateRos2LidarGraphTool(BaseTool):
    name = "create_ros2_lidar_graph"
    description = "建立標準的 RTX Lidar 圖,發布 PointCloud2(或 LaserScan)。建立前先確認 lidar_prim 是真的掛了 RTX Lidar 功能的 prim,不要只看名字。"
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "圖的路徑,建議 /World/ROS2_lidar"},
            "lidar_prim": {"type": "string", "description": "Lidar 感測器的 prim 路徑(欄位雖叫 Camera Prim,但填 Lidar prim 是正常用法)"},
            "topic_name": {"type": "string", "description": "發布的 topic 名稱,例如 front_3d_lidar/lidar_points"},
            "frame_id": {"type": "string", "description": "訊息裡的 frame_id"},
            "output_type": {"type": "string", "enum": ["point_cloud", "laser_scan"], "description": "輸出型別,預設 point_cloud"},
        },
        "required": ["graph_path", "lidar_prim", "topic_name", "frame_id"],
    }

    def build_command(self, params):
        graph_path = params.get("graph_path")
        lidar_prim = params.get("lidar_prim")
        topic_name = params.get("topic_name")
        frame_id = params.get("frame_id")
        if not all([graph_path, lidar_prim, topic_name, frame_id]):
            raise ValueError(f"create_ros2_lidar_graph 缺少必要參數,實際參數: {params}")

        output_type = params.get("output_type", "point_cloud")

        nodes = [
            ("OnTick", "omni.graph.action.OnPlaybackTick"),
            ("RunFrame", "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("CreateRP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
            ("LidarHelper", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
        ]
        connects = [
            ("OnTick.outputs:tick", "RunFrame.inputs:execIn"),
            ("RunFrame.outputs:step", "CreateRP.inputs:execIn"),
            ("CreateRP.outputs:execOut", "LidarHelper.inputs:execIn"),
            ("CreateRP.outputs:renderProductPath", "LidarHelper.inputs:renderProductPath"),
            ("Context.outputs:context", "LidarHelper.inputs:context"),
        ]
        values = [
            ("CreateRP.inputs:cameraPrim", [lidar_prim]),
            ("LidarHelper.inputs:topicName", topic_name),
            ("LidarHelper.inputs:frameId", frame_id),
            ("LidarHelper.inputs:type", output_type),
        ]

        # 只能檢查 prim 是否存在,不做更強的 schema 假設——手冊本身說明
        # RTX Lidar 常見掛在 Camera 型別 prim 上,單看型別或名字無法可靠判斷,
        # 這是文件自己承認的限制,不假裝有能力做更精確的驗證。
        guard = [
            "stage = omni.usd.get_context().get_stage()",
            f'_check_prim = stage.GetPrimAtPath("{lidar_prim}")',
            "if not _check_prim.IsValid():",
            f'    result = {{"status": "error", "message": "lidar_prim 路徑不存在: {lidar_prim}"}}',
            "else:",
        ]
        main_script = _build_graph_script(
            graph_path, nodes, connects, values,
            verify_attrs=[
                ("CreateRP", "inputs:cameraPrim", "lidar prim(不應為空)"),
                ("LidarHelper", "inputs:topicName", "topicName"),
            ],
        )
        code = "\n".join(guard) + "\n" + _indent(main_script)

        return "execute_script", {"code": code}


@register_tool
class CreateRos2CameraGraphTool(BaseTool):
    name = "create_ros2_camera_graph"
    description = (
        "建立標準的 ROS2 Camera 圖(RGB + 可選 Depth + CameraInfo)。多顆相機要各自呼叫一次、"
        "各給獨立的 graph_path,絕不能共用同一個 CreateRP,否則所有 topic 會輸出同一張畫面。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "圖的路徑,建議 /World/ROS2_camera_<相機名稱>"},
            "camera_prim": {"type": "string", "description": "相機的 prim 路徑"},
            "topic_prefix": {"type": "string", "description": "topic 前綴,例如 front_camera,會產生 front_camera/image_raw 等"},
            "frame_id": {"type": "string", "description": "frame id,注意官方預設是 sim_camera,務必自己填成有意義的值"},
            "include_depth": {"type": "boolean", "description": "是否額外建立深度影像 Helper,預設 false"},
        },
        "required": ["graph_path", "camera_prim", "topic_prefix", "frame_id"],
    }

    def build_command(self, params):
        graph_path = params.get("graph_path")
        camera_prim = params.get("camera_prim")
        topic_prefix = params.get("topic_prefix")
        frame_id = params.get("frame_id")
        if not all([graph_path, camera_prim, topic_prefix, frame_id]):
            raise ValueError(f"create_ros2_camera_graph 缺少必要參數,實際參數: {params}")

        include_depth = params.get("include_depth", False)

        nodes = [
            ("OnTick", "omni.graph.action.OnPlaybackTick"),
            ("RunFrame", "isaacsim.core.nodes.OgnIsaacRunOneSimulationFrame"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("CreateRP", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
            ("RgbHelper", "isaacsim.ros2.bridge.ROS2CameraHelper"),
            ("InfoHelper", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
        ]
        connects = [
            ("OnTick.outputs:tick", "RunFrame.inputs:execIn"),
            ("RunFrame.outputs:step", "CreateRP.inputs:execIn"),
            ("CreateRP.outputs:execOut", "RgbHelper.inputs:execIn"),
            ("CreateRP.outputs:execOut", "InfoHelper.inputs:execIn"),
            ("CreateRP.outputs:renderProductPath", "RgbHelper.inputs:renderProductPath"),
            ("CreateRP.outputs:renderProductPath", "InfoHelper.inputs:renderProductPath"),
            ("Context.outputs:context", "RgbHelper.inputs:context"),
            ("Context.outputs:context", "InfoHelper.inputs:context"),
        ]
        values = [
            ("CreateRP.inputs:cameraPrim", [camera_prim]),
            ("RgbHelper.inputs:type", "rgb"),
            ("RgbHelper.inputs:topicName", f"{topic_prefix}/image_raw"),
            ("RgbHelper.inputs:frameId", frame_id),
            ("InfoHelper.inputs:topicName", f"{topic_prefix}/camera_info"),
            ("InfoHelper.inputs:frameId", frame_id),
            ("InfoHelper.inputs:useSystemTime", False),
        ]

        if include_depth:
            nodes.append(("DepthHelper", "isaacsim.ros2.bridge.ROS2CameraHelper"))
            connects.append(("CreateRP.outputs:execOut", "DepthHelper.inputs:execIn"))
            connects.append(("CreateRP.outputs:renderProductPath", "DepthHelper.inputs:renderProductPath"))
            connects.append(("Context.outputs:context", "DepthHelper.inputs:context"))
            values.append(("DepthHelper.inputs:type", "depth"))
            values.append(("DepthHelper.inputs:topicName", f"{topic_prefix}/depth"))
            values.append(("DepthHelper.inputs:frameId", frame_id))

        return "execute_script", {
            "code": _build_graph_script(
                graph_path, nodes, connects, values,
                verify_attrs=[
                    ("CreateRP", "inputs:cameraPrim", "camera prim(不應為空)"),
                    ("RgbHelper", "inputs:frameId", "frameId(注意官方預設是sim_camera)"),
                ],
            )
        }


@register_tool
class CreateRos2ImuGraphTool(BaseTool):
    name = "create_ros2_imu_graph"
    description = (
        "建立標準的 ROS2 IMU 圖,發布 sensor_msgs/Imu。imu_prim 必須是真正掛了 IMU Schema 的 prim"
        "(型別通常顯示為 IsaacImuSensor),不能隨便找個 Xform 填,建立前先用 inspect_robot_structure 確認。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "圖的路徑,建議 /World/ROS2_imu"},
            "imu_prim": {"type": "string", "description": "IMU 感測器的 prim 路徑"},
            "topic_name": {"type": "string", "description": "發布的 topic 名稱,例如 imu"},
            "domain_id": {"type": "integer", "description": "DDS Domain ID,預設 0"},
        },
        "required": ["graph_path", "imu_prim", "topic_name"],
    }

    def build_command(self, params):
        graph_path = params.get("graph_path")
        imu_prim = params.get("imu_prim")
        topic_name = params.get("topic_name")
        if not all([graph_path, imu_prim, topic_name]):
            raise ValueError(f"create_ros2_imu_graph 缺少必要參數,實際參數: {params}")

        domain_id = params.get("domain_id", 0)

        nodes = [
            ("OnTick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("QoS", "isaacsim.ros2.bridge.ROS2QoSProfile"),
            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("ReadIMU", "isaacsim.sensors.physics.IsaacReadIMU"),
            ("PublishIMU", "isaacsim.ros2.bridge.ROS2PublishImu"),
        ]
        connects = [
            # OnTick 驅動 ReadIMU、ReadIMU 再驅動 PublishIMU——這條線原本是用其他圖的通用模式推論,
            # 後續已用實際截圖與驗證數值(靜止時 z 軸加速度 ≈ 9.8)確認接線正確,不再是推論。
            ("OnTick.outputs:tick", "ReadIMU.inputs:execIn"),
            ("ReadIMU.outputs:execOut", "PublishIMU.inputs:execIn"),
            ("ReadIMU.outputs:angularVelocity", "PublishIMU.inputs:angularVelocity"),
            ("ReadIMU.outputs:linearAcceleration", "PublishIMU.inputs:linearAcceleration"),
            ("ReadIMU.outputs:orientation", "PublishIMU.inputs:orientation"),
            ("Context.outputs:context", "PublishIMU.inputs:context"),
            ("QoS.outputs:qosProfile", "PublishIMU.inputs:qosProfile"),
            ("SimTime.outputs:simulationTime", "PublishIMU.inputs:timeStamp"),
        ]
        values = [
            ("Context.inputs:domainId", domain_id),
            ("ReadIMU.inputs:imuPrim", [imu_prim]),
            ("PublishIMU.inputs:topicName", topic_name),
        ]

        # 手冊明講 IMU prim 的型別通常顯示為 IsaacImuSensor——用這個當啟發式檢查,
        # 檢查不到相符字樣就先擋下,避免像之前踩過的坑(名字像感測器但其實只是外觀 Mesh)。
        # 這是啟發式(型別字串可能隨版本調整),不是 100% 保證,查不到時錯誤訊息會講清楚。
        guard = [
            "stage = omni.usd.get_context().get_stage()",
            f'_check_prim = stage.GetPrimAtPath("{imu_prim}")',
            "if not _check_prim.IsValid():",
            f'    result = {{"status": "error", "message": "imu_prim 路徑不存在: {imu_prim}"}}',
            "elif \"Imu\" not in _check_prim.GetTypeName():",
            f'    result = {{"status": "error", "message": f"imu_prim 的型別是 {{_check_prim.GetTypeName()}},'
            f' 沒有包含 Imu 字樣,可能不是真正的 IMU 感測器 prim(手冊§3.2/§7.10 提醒過,名字像感測器不代表有實際功能)"}}',
            "else:",
        ]
        main_script = _build_graph_script(
            graph_path, nodes, connects, values,
            verify_attrs=[("ReadIMU", "inputs:imuPrim", "imuPrim(不應為空)")],
        )
        code = "\n".join(guard) + "\n" + _indent(main_script)

        return "execute_script", {"code": code}


@register_tool
class CreateRos2DifferentialControlGraphTool(BaseTool):
    name = "create_ros2_differential_control_graph"
    description = (
        "建立標準的差速控制圖,訂閱 /cmd_vel 驅動差速輪機器人。robot_path 必須是帶 "
        "ArticulationRootAPI 的 prim,wheel_radius/wheel_distance 建議先用 measure_wheel_geometry "
        "實測,不要用猜的。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "圖的路徑,建議 /World/ROS2_control"},
            "robot_path": {"type": "string", "description": "Articulation Root 的 prim 路徑,絕不能是空字串"},
            "left_wheel_joint": {"type": "string", "description": "左輪 joint 名稱"},
            "right_wheel_joint": {"type": "string", "description": "右輪 joint 名稱,順序須與 velocityCommand 一致"},
            "wheel_radius": {"type": "number", "description": "輪子半徑,建議用 measure_wheel_geometry 實測"},
            "wheel_distance": {"type": "number", "description": "左右輪中心距,建議用 measure_wheel_geometry 實測"},
            "domain_id": {"type": "integer", "description": "DDS Domain ID,預設 0"},
        },
        "required": ["graph_path", "robot_path", "left_wheel_joint", "right_wheel_joint", "wheel_radius", "wheel_distance"],
    }

    def build_command(self, params):
        required = ["graph_path", "robot_path", "left_wheel_joint", "right_wheel_joint", "wheel_radius", "wheel_distance"]
        if not all(params.get(k) is not None for k in required):
            raise ValueError(f"create_ros2_differential_control_graph 缺少必要參數,實際參數: {params}")

        graph_path = params["graph_path"]
        domain_id = params.get("domain_id", 0)

        nodes = [
            ("OnTick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("QoS", "isaacsim.ros2.bridge.ROS2QoSProfile"),
            ("SubTwist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
            ("BreakAngular", "omni.graph.nodes.BreakVector3"),
            ("BreakLinear", "omni.graph.nodes.BreakVector3"),
            ("DiffController", "isaacsim.robot.wheeled_robots.DifferentialController"),
            ("ArtController", "isaacsim.core.nodes.IsaacArticulationController"),
        ]
        connects = [
            ("OnTick.outputs:tick", "SubTwist.inputs:execIn"),
            ("OnTick.outputs:tick", "ArtController.inputs:execIn"),
            ("SubTwist.outputs:execOut", "DiffController.inputs:execIn"),
            ("Context.outputs:context", "SubTwist.inputs:context"),
            ("QoS.outputs:qosProfile", "SubTwist.inputs:qosProfile"),
            # 照官方 Nova Carter 驗證過的真實接線:向量要先拆解成分量,
            # 不能把整個 vector3 直接接進 DiffController 的純量輸入
            # (今天實測過直接接會報型別不相容的錯誤)。
            ("SubTwist.outputs:angularVelocity", "BreakAngular.inputs:tuple"),
            ("SubTwist.outputs:linearVelocity", "BreakLinear.inputs:tuple"),
            ("BreakAngular.outputs:z", "DiffController.inputs:angularVelocity"),
            ("BreakLinear.outputs:x", "DiffController.inputs:linearVelocity"),
            ("DiffController.outputs:velocityCommand", "ArtController.inputs:velocityCommand"),
        ]
        values = [
            ("Context.inputs:domainId", domain_id),
            ("ArtController.inputs:robotPath", params["robot_path"]),
            ("ArtController.inputs:jointNames", [params["left_wheel_joint"], params["right_wheel_joint"]]),
            ("DiffController.inputs:wheelRadius", params["wheel_radius"]),
            ("DiffController.inputs:wheelDistance", params["wheel_distance"]),
        ]

        return "execute_script", {
            "code": _build_graph_script(
                graph_path, nodes, connects, values,
                verify_attrs=[
                    ("ArtController", "inputs:robotPath", "robotPath(絕不能是空字串,見手冊§7.7)"),
                    ("ArtController", "inputs:jointNames", "jointNames(順序須與輪子對應)"),
                ],
            )
        }


@register_tool
class ReferenceIsaacAssetTool(BaseTool):
    name = "reference_isaac_asset"
    description = (
        "把 Isaac Sim 資產庫(或任意 USD URL)裡完整的資產(含 mesh、感測器、關節等)"
        "參照進場景,取代 create_robot 只會建立空殼佔位符的問題。usd_url 建議直接從 "
        "Isaac Sim Assets 面板裡右鍵複製,不要憑印象猜路徑——不同版本的資產目錄結構可能不同。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "usd_url": {"type": "string", "description": "完整的 USD 檔案路徑或 URL,例如從 Isaac Sim Assets 面板複製到的連結"},
            "prim_path": {"type": "string", "description": "要放進場景的 USD path,例如 /World/NovaCarter"},
            "position": {"type": "array", "items": {"type": "number"}, "description": "[x, y, z] 位置,預設 [0,0,0]"},
        },
        "required": ["usd_url", "prim_path"],
    }

    def build_command(self, params):
        usd_url = params.get("usd_url")
        prim_path = params.get("prim_path")
        if not usd_url or not prim_path:
            raise ValueError(f"reference_isaac_asset 缺少必要參數,實際參數: {params}")

        position = params.get("position", [0, 0, 0])

        lines = [
            "from pxr import Gf",
            "stage = omni.usd.get_context().get_stage()",
            f'prim = stage.DefinePrim("{prim_path}", "Xform")',
            f'prim.GetReferences().AddReference("{usd_url}")',
            "import omni.kit.commands",
            f"omni.kit.commands.execute('TransformPrimSRT', path=\"{prim_path}\", new_translation=Gf.Vec3d{tuple(position)})",
            f'result = {{"status": "ok", "prim_path": "{prim_path}", "prim_valid": prim.IsValid()}}',
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class DeletePrimTool(BaseTool):
    name = "delete_prim"
    description = (
        "刪除場景裡指定路徑的物件(包含 Action Graph、方塊、機器人等任何 prim)。"
        "路徑衝突(例如要重建一張已存在的圖)時,先呼叫這個清掉舊的,再重新建立。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "prim_path": {"type": "string", "description": "要刪除的 prim 路徑"},
        },
        "required": ["prim_path"],
    }

    def build_command(self, params):
        prim_path = params.get("prim_path")
        if not prim_path:
            raise ValueError(f"delete_prim 缺少 prim_path,實際參數: {params}")

        lines = [
            "stage = omni.usd.get_context().get_stage()",
            f'_prim = stage.GetPrimAtPath("{prim_path}")',
            "if not _prim.IsValid():",
            f'    result = {{"status": "not_found", "message": "路徑本來就不存在: {prim_path}"}}',
            "else:",
            f'    success = stage.RemovePrim("{prim_path}")',
            f'    result = {{"status": "ok" if success else "error", "prim_path": "{prim_path}", "removed": success}}',
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class BuildActionGraphTool(BaseTool):
    name = "build_action_graph"
    description = (
        "用 og.Controller.edit() 建立/擴充一張『非標準』的 Action Graph——"
        "只有在 Clock/Odometry/Lidar/Camera/IMU/差速控制 這六張圖的專用工具都不適用時才用這個"
        "(例如全新的、手冊沒寫過的圖)。如果要建的是這六張標準圖的任何一張,"
        "一律使用對應的 create_ros2_xxx_graph 專用工具,絕對不要用這個自己編節點型別——"
        "節點型別字串記錯是這個工具最常見的失敗原因。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "圖的 USD path,例如 /World/ROS2_clock"},
            "nodes": {
                "type": "array",
                "description": "節點清單,每個元素是 {name, type},type 要用完整命名空間字串",
                "items": {
                    "type": "object",
                    "properties": {
                        "name": {"type": "string"},
                        "type": {"type": "string"},
                    },
                    "required": ["name", "type"],
                },
            },
            "connections": {
                "type": "array",
                "description": "連線清單,每個元素是 [來源.output, 目標.input] 的字串對,例如 ['OnTick.outputs:tick', 'PublishClock.inputs:execIn']",
                "items": {"type": "array", "items": {"type": "string"}},
            },
            "set_values": {
                "type": "array",
                "description": "設定節點參數值,每個元素是 [節點.輸入名稱, 值],例如 ['Context.inputs:domainId', 42]",
                "items": {"type": "array"},
            },
        },
        "required": ["graph_path", "nodes"],
    }

    def build_command(self, params):
        graph_path = params.get("graph_path")
        nodes = params.get("nodes")
        if not graph_path or not nodes:
            raise ValueError(f"build_action_graph 缺少必要參數,Qwen3 實際傳來的參數是: {params}")

        connections = params.get("connections", [])
        set_values = params.get("set_values", [])

        node_list = [(n["name"], n["type"]) for n in nodes]
        connect_list = [tuple(c) for c in connections]
        value_list = [tuple(v) for v in set_values]

        return "execute_script", {"code": _build_graph_script(graph_path, node_list, connect_list, value_list)}


@register_tool
class MeasureWheelGeometryTool(BaseTool):
    name = "measure_wheel_geometry"
    description = (
        "量測輪子的半徑與左右輪距,用於設定差速控制器(Differential Controller)的 Wheel Radius / "
        "Wheel Distance 參數。純讀取操作,依實際 bounding box 量測,不要用猜的或憑經驗填數字。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "left_wheel_path": {"type": "string", "description": "左輪的 USD path"},
            "right_wheel_path": {"type": "string", "description": "右輪的 USD path"},
        },
        "required": ["left_wheel_path", "right_wheel_path"],
    }

    def build_command(self, params):
        left = params.get("left_wheel_path")
        right = params.get("right_wheel_path")
        if not left or not right:
            raise ValueError(f"measure_wheel_geometry 缺少必要參數,Qwen3 實際傳來的參數是: {params}")

        lines = [
            "from pxr import UsdGeom",
            "stage = omni.usd.get_context().get_stage()",
            "bbox_cache = UsdGeom.BBoxCache(0, ['default'])",
            f'left_prim = stage.GetPrimAtPath("{left}")',
            f'right_prim = stage.GetPrimAtPath("{right}")',
            "left_range = bbox_cache.ComputeWorldBound(left_prim).GetRange()",
            "radius = (left_range.GetMax()[2] - left_range.GetMin()[2]) / 2",
            "left_center = left_range.GetMidpoint()",
            "right_center = bbox_cache.ComputeWorldBound(right_prim).GetRange().GetMidpoint()",
            "distance = (left_center - right_center).GetLength()",
            "result = {'wheel_radius': radius, 'wheel_distance': distance}",
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class InspectRobotStructureTool(BaseTool):
    name = "inspect_robot_structure"
    description = (
        "探索一個機器人資產的實際結構:找出 Articulation Root、所有 RigidBody、所有 Joint 及其連接關係。"
        "建任何 Control Graph 或 Joint 之前,先用這個確認真實路徑與型別,不要憑資產名稱或猜測。"
        "純讀取操作,不會修改場景。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "root_path": {"type": "string", "description": "要探索的根節點路徑,例如 /World/MyRobot"},
        },
        "required": ["root_path"],
    }

    def build_command(self, params):
        root_path = params.get("root_path")
        if not root_path:
            raise ValueError(f"inspect_robot_structure 缺少 root_path,Qwen3 實際傳來的參數是: {params}")

        lines = [
            "from pxr import UsdPhysics, Usd",
            "stage = omni.usd.get_context().get_stage()",
            f'root = stage.GetPrimAtPath("{root_path}")',
            "info = {'root_valid': root.IsValid()}",
            "if root.IsValid():",
            "    info['articulation_roots'] = [str(p.GetPath()) for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]",
            "    info['rigid_bodies'] = [str(p.GetPath()) for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)]",
            "    joints = []",
            "    for prim in Usd.PrimRange(root):",
            "        if prim.IsA(UsdPhysics.Joint):",
            "            joint = UsdPhysics.Joint(prim)",
            "            joints.append({'path': str(prim.GetPath()), "
            "'body0': [str(t) for t in joint.GetBody0Rel().GetTargets()], "
            "'body1': [str(t) for t in joint.GetBody1Rel().GetTargets()]})",
            "    info['joints'] = joints",
            "result = info",
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class InspectActionGraphTool(BaseTool):
    name = "inspect_action_graph"
    description = (
        "列出一張 Action Graph 底下所有節點的屬性即時值,以及節點之間的連線關係"
        "(誰的輸出接到誰的輸入)——比只看 GUI 畫面可靠,能直接讀到 Play 狀態下的真實數值跟真實接線。"
        "不給 graph_path 則列出所有現存的圖。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "graph_path": {"type": "string", "description": "要檢查的圖路徑,例如 /World/ActionGraph。不給則列出所有圖的路徑"},
        },
    }

    def build_command(self, params):
        graph_path = params.get("graph_path")

        if not graph_path:
            lines = [
                "import omni.graph.core as og",
                "result = [g.get_path_to_graph() for g in og.get_all_graphs()]",
            ]
        else:
            lines = [
                "import omni.graph.core as og",
                "from pxr import Usd",
                "stage = omni.usd.get_context().get_stage()",
                f'graph = og.Controller.graph("{graph_path}")',
                "info = {}",
                "if graph is None:",
                "    info['error'] = 'graph not found'",
                "else:",
                "    for node in graph.get_nodes():",
                "        path = node.get_prim_path()",
                "        attrs = {}",
                "        connections = []",
                "        for attr in node.get_attributes():",
                "            try:",
                "                attrs[attr.get_name()] = str(attr.get())",
                "            except Exception:",
                "                continue",
                # 連線關係:OmniGraph 底層是標準 USD,輸入屬性接到別的節點輸出時,
                # 用標準的 UsdAttribute.GetConnections() 就能讀出來(跟材質圖表接線是同一套機制),
                # 不依賴猜測的 omni.graph.core 專屬方法名稱。
                "        usd_prim = stage.GetPrimAtPath(path)",
                "        if usd_prim.IsValid():",
                "            for usd_attr in usd_prim.GetAttributes():",
                "                try:",
                "                    conns = usd_attr.GetConnections()",
                "                    if conns:",
                "                        connections.append({",
                "                            'target_input': usd_attr.GetName(),",
                "                            'source': [str(c) for c in conns],",
                "                        })",
                "                except Exception:",
                "                    continue",
                "        info[path] = {'attributes': attrs, 'connections': connections}",
                "result = info",
            ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class StartBackgroundProcessTool(BaseTool):
    name = "start_background_process"
    description = (
        "在主機上啟動一個長時間執行的背景行程(例如 ros2 launch rtabmap、"
        "ros2 launch nav2_bringup、rviz2、pointcloud_to_laserscan_node)。"
        "適用於不會自己結束、需要持續運行的指令。"
        "不適用於一次性的快速查詢(那個用 run_shell_command_blocking)。"
        "啟動 rviz2 時,建議帶上 -d 指定 Nav2 的預設 config 檔"
        "(通常在 /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz),"
        "這樣才會自動顯示地圖、costmap、機器人模型跟 2D Nav Goal 工具。"
        "回傳的 pid 要記住,之後用 check_background_process/stop_background_process 操作這個行程。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "command": {"type": "string", "description": "完整的 shell 指令,例如 'ros2 launch rtabmap_launch rtabmap.launch.py ...'"},
            "label": {"type": "string", "description": "給這個行程取一個好記的名字,例如 rtabmap_mapping、nav2、rviz2,用於log檔命名"},
        },
        "required": ["command", "label"],
    }

    def build_command(self, params):
        command = params.get("command")
        label = params.get("label")
        if not command or not label:
            raise ValueError(f"start_background_process 缺少必要參數,實際參數: {params}")

        # 每次都自動 source ROS2 環境,避免手冊 §2 提到的
        # 「每次開新 terminal 必做,這不是廢話」那個坑——不假設呼叫端記得做這件事。
        # 用 setsid 讓這個行程獨立成自己的 process group,
        # 之後才能用 os.killpg 一次連同它產生的所有子行程一起關掉,
        # 不會有子行程變成殭屍孤兒留下來繼續佔用資源。
        lines = [
            "import subprocess, os, shlex, json, time",
            "log_dir = '/tmp/agent_process_logs'",
            "os.makedirs(log_dir, exist_ok=True)",
            f'log_path = os.path.join(log_dir, "{label}.log")',
            "log_file = open(log_path, 'w')",
            "full_command = 'source /opt/ros/humble/setup.bash && " + command.replace("'", "'\\''") + "'",
            "proc = subprocess.Popen(",
            "    ['bash', '-c', full_command],",
            "    stdout=log_file, stderr=subprocess.STDOUT,",
            "    preexec_fn=os.setsid,",
            ")",
            "",
            "# 寫入持久化 registry 檔案——execute_script 每次呼叫都是全新的命名空間,",
            "# 任何 Python 物件都不會保留到下一次呼叫,只有寫進硬碟的檔案才能跨呼叫存取。",
            "registry_path = os.path.join(log_dir, 'registry.json')",
            "registry = {}",
            "if os.path.exists(registry_path):",
            "    try:",
            "        with open(registry_path, 'r') as f:",
            "            registry = json.load(f)",
            "    except Exception:",
            "        registry = {}",
            f'registry["{label}"] = {{"pid": proc.pid, "command": {command!r}, "started_at": time.time(), "log_path": log_path}}',
            "with open(registry_path, 'w') as f:",
            "    json.dump(registry, f, indent=2)",
            "",
            f'result = {{"status": "started", "label": "{label}", "pid": proc.pid, "log_path": log_path}}',
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class ListBackgroundProcessesTool(BaseTool):
    name = "list_background_processes"
    description = (
        "列出所有曾經用 start_background_process 啟動過的行程,及各自目前是否還活著。"
        "這是持久化在磁碟上的登記簿,即使重啟 agent 或忘記某個 pid,也能查回來——"
        "想確認「有沒有東西還在背景跑」或「有沒有忘記關掉的行程」時,先呼叫這個。"
    )
    parameters = {"type": "object", "properties": {}}

    def build_command(self, params):
        lines = [
            "import os, json",
            "registry_path = '/tmp/agent_process_logs/registry.json'",
            "registry = {}",
            "if os.path.exists(registry_path):",
            "    with open(registry_path, 'r') as f:",
            "        registry = json.load(f)",
            "",
            "status = {}",
            "for label, info in registry.items():",
            "    pid = info['pid']",
            "    try:",
            "        os.kill(pid, 0)",
            "        alive = True",
            "    except ProcessLookupError:",
            "        alive = False",
            "    except PermissionError:",
            "        alive = True",
            "    status[label] = {'pid': pid, 'alive': alive, 'command': info.get('command'), 'log_path': info.get('log_path')}",
            "result = status",
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class CheckBackgroundProcessTool(BaseTool):
    name = "check_background_process"
    description = (
        "檢查用 start_background_process 啟動的行程,現在還活著沒有,並讀取最近的 log 內容。"
        "任何一個階段完成後,都應該先用這個確認狀態(例如 Console 有沒有出現預期的訊息),"
        "不要假設啟動成功就等於運作正常。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "pid": {"type": "integer", "description": "start_background_process 回傳的 pid"},
            "label": {"type": "string", "description": "啟動時取的 label,用於讀取對應的 log 檔"},
            "log_lines": {"type": "integer", "description": "要讀取 log 檔最後幾行,預設 40"},
        },
        "required": ["pid", "label"],
    }

    def build_command(self, params):
        pid = params.get("pid")
        label = params.get("label")
        if pid is None or not label:
            raise ValueError(f"check_background_process 缺少必要參數,實際參數: {params}")

        log_lines = params.get("log_lines", 40)

        lines = [
            "import os",
            f"pid = {pid}",
            f'log_path = "/tmp/agent_process_logs/{label}.log"',
            "alive = False",
            "try:",
            "    os.kill(pid, 0)",  # signal 0 只檢查存不存在,不會真的送訊號
            "    alive = True",
            "except ProcessLookupError:",
            "    alive = False",
            "except PermissionError:",
            "    alive = True",  # 存在但沒權限送訊號,代表行程還在
            "recent_log = ''",
            "if os.path.exists(log_path):",
            "    with open(log_path, 'r', errors='replace') as f:",
            "        all_lines = f.readlines()",
            f"        recent_log = ''.join(all_lines[-{log_lines}:])",
            'result = {"alive": alive, "recent_log": recent_log}',
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class StopBackgroundProcessTool(BaseTool):
    name = "stop_background_process"
    description = (
        "優雅地停止一個用 start_background_process 啟動的行程(送 SIGINT,等同 Ctrl+C)。"
        "絕對不要用強制終止——手冊明確提到 RTAB-Map 被強制關閉(kill -9)不會正常寫入資料庫,"
        "資料庫損毀且無法修復。送出 SIGINT 後,建議稍等幾秒再用 check_background_process "
        "確認 log 裡有沒有出現正常關閉的訊息(例如 RTAB-Map 的 'Saving database... done!')。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "pid": {"type": "integer", "description": "要停止的行程 pid"},
        },
        "required": ["pid"],
    }

    def build_command(self, params):
        pid = params.get("pid")
        if pid is None:
            raise ValueError(f"stop_background_process 缺少 pid,實際參數: {params}")

        lines = [
            "import os, signal, json",
            f"pid = {pid}",
            "try:",
            "    os.killpg(os.getpgid(pid), signal.SIGINT)",  # 連同這個行程產生的所有子行程一起送 SIGINT
            '    result = {"status": "SIGINT 已送出,請稍等後用 check_background_process 確認是否已正常關閉"}',
            "except ProcessLookupError:",
            '    result = {"status": "行程已經不存在,可能早就結束了"}',
            "",
            "# 同步更新 registry,標記這個 pid 已經被主動要求停止",
            "registry_path = '/tmp/agent_process_logs/registry.json'",
            "if os.path.exists(registry_path):",
            "    with open(registry_path, 'r') as f:",
            "        registry = json.load(f)",
            "    for label, info in registry.items():",
            "        if info.get('pid') == pid:",
            "            info['stopped_requested'] = True",
            "    with open(registry_path, 'w') as f:",
            "        json.dump(registry, f, indent=2)",
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class RunShellCommandBlockingTool(BaseTool):
    name = "run_shell_command_blocking"
    description = (
        "執行一次性、會自己結束的快速指令(例如 ros2 topic list、ros2 topic echo --once、"
        "ros2 param get),同步等待結果並回傳完整輸出。"
        "絕對不要拿來執行不會自己結束的指令(ros2 launch、rviz2、node 常駐服務)——"
        "那些會卡住 Isaac Sim 整個介面直到逾時,請改用 start_background_process。"
        "timeout 上限強制 10 秒,避免長時間阻塞 Isaac Sim 的主執行緒。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "command": {"type": "string", "description": "完整的 shell 指令,例如 'ros2 topic list -t'"},
            "timeout": {"type": "number", "description": "逾時秒數,預設 8,強制上限 10"},
        },
        "required": ["command"],
    }

    def build_command(self, params):
        command = params.get("command")
        if not command:
            raise ValueError(f"run_shell_command_blocking 缺少 command,實際參數: {params}")

        timeout = min(params.get("timeout", 8), 10)

        lines = [
            "import subprocess",
            "full_command = 'source /opt/ros/humble/setup.bash && " + command.replace("'", "'\\''") + "'",
            "try:",
            "    proc = subprocess.run(",
            "        ['bash', '-c', full_command],",
            f"        capture_output=True, text=True, timeout={timeout},",
            "    )",
            '    result = {"returncode": proc.returncode, "stdout": proc.stdout, "stderr": proc.stderr}',
            "except subprocess.TimeoutExpired:",
            '    result = {"status": "error", "message": "逾時——這個指令可能不會自己結束,改用 start_background_process"}',
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class SaveStageTool(BaseTool):
    name = "save_stage"
    description = (
        "存檔目前的場景。save_path 不給的話,直接存回原本開啟的檔案(覆蓋);"
        "給的話另存新檔。任何一大段操作完成後,尤其是建立多張 Action Graph、"
        "接完關節驅動之後,建議主動存檔一次,避免 Isaac Sim 崩潰導致進度全部消失。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "save_path": {"type": "string", "description": "另存新檔的路徑,例如 /home/dododog/scenes/amr_v2.usd,不給則覆蓋原檔案"},
        },
    }

    def build_command(self, params):
        save_path = params.get("save_path")

        if save_path:
            lines = [
                "context = omni.usd.get_context()",
                f'success = context.save_as_stage("{save_path}")',
                f'result = {{"status": "ok" if success else "error", "saved_to": "{save_path}"}}',
            ]
        else:
            lines = [
                "context = omni.usd.get_context()",
                "current_url = context.get_stage_url()",
                "success = context.save_stage()",
                'result = {"status": "ok" if success else "error", "saved_to": current_url}',
            ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class LoadStageTool(BaseTool):
    name = "load_stage"
    description = "開啟一個既有的 USD 場景檔案,取代目前開啟的場景(未存檔的變更會遺失,呼叫前應先確認是否要先 save_stage)。"
    parameters = {
        "type": "object",
        "properties": {
            "usd_path": {"type": "string", "description": "要開啟的 USD 檔案完整路徑"},
        },
        "required": ["usd_path"],
    }

    def build_command(self, params):
        usd_path = params.get("usd_path")
        if not usd_path:
            raise ValueError(f"load_stage 缺少 usd_path,實際參數: {params}")

        lines = [
            "import asyncio",
            "context = omni.usd.get_context()",
            "",
            "async def _open():",
            f'    await context.open_stage_async("{usd_path}")',
            "",
            "asyncio.ensure_future(_open())",  # 比照今天 import_cad_asset 學到的教訓,不能用 run_until_complete
            f'result = {{"status": "已排程開啟,非同步不會立即完成,稍後用 query_scene_state 確認", "usd_path": "{usd_path}"}}',
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class FindOgnFilesTool(BaseTool):
    name = "find_ogn_node_definition"
    description = (
        "在本機 Isaac Sim 安裝目錄裡搜尋 .ogn 節點定義檔(JSON 格式,記載節點真正的"
        "輸入輸出欄位跟型別),這是比任何手冊都精確的來源,因為它就是你這個確切版本"
        "安裝的原始定義檔。用關鍵字(例如節點的短名稱)搜尋,不要用完整型別字串搜尋"
        "(因為手冊裡的型別字串可能本身就是錯的,例如今天踩過的 Ogn 前綴問題)。"
    )
    parameters = {
        "type": "object",
        "properties": {
            "keyword": {"type": "string", "description": "節點名稱關鍵字,例如 RunOneSimulation、PublishClock"},
        },
        "required": ["keyword"],
    }

    def build_command(self, params):
        keyword = params.get("keyword")
        if not keyword:
            raise ValueError(f"find_ogn_node_definition 缺少 keyword,實際參數: {params}")

        lines = [
            "import glob, os, json",
            "import sys",
            "search_roots = [p for p in sys.path if 'site-packages' in p or 'isaacsim' in p.lower()]",
            f'pattern_keyword = "{keyword}".replace(".ogn", "")',  # 防止呼叫端誤把 .ogn 加進 keyword,重複拼接導致搜尋樣式失效
            "found = []",
            "for root in search_roots:",
            "    try:",
            f"        matches = glob.glob(os.path.join(root, '**', f'*{{pattern_keyword}}*.ogn'), recursive=True)",
            "        found.extend(matches)",
            "    except Exception:",
            "        continue",
            "found = found[:10]",  # 避免結果過多
            "contents = {}",
            "for path in found:",
            "    try:",
            "        with open(path, 'r') as f:",
            "            contents[path] = json.load(f)",
            "    except Exception as e:",
            "        contents[path] = f'讀取失敗: {e}'",
            'result = {"found_files": found, "contents": contents} if found else {"found_files": [], "message": "沒找到,可能路徑不在標準 site-packages 底下,或這個節點名稱拼法不對"}',
        ]
        return "execute_script", {"code": "\n".join(lines)}


@register_tool
class QuerySceneStateTool(BaseTool):
    name = "query_scene_state"
    description = (
        "查詢目前場景裡所有物件的 USD path 跟型別(type name),用於確認場景現況、"
        "避免命名衝突,也用於判斷哪個物件是感測器/機器人——一律靠回傳的型別判斷,"
        "不要靠路徑名稱猜測(路徑名稱往往是原始資產名或使用者自訂名,不可靠)。"
    )
    parameters = {"type": "object", "properties": {}}

    def build_command(self, params):
        # 關鍵:extension.py 的 execute_script handler 是抓 local_ns 裡叫 "result" 的變數
        # 當回應內容傳回來(需要你已經把那行 result = None 的註解拿掉才會生效)
        lines = [
            "stage = omni.usd.get_context().get_stage()",
            "result = [{'path': str(p.GetPath()), 'type': p.GetTypeName()} for p in stage.Traverse()]",
        ]
        return "execute_script", {"code": "\n".join(lines)}
