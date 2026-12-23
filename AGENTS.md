# PrintLab · Codex 工作入口

本仓库面向 Mac / Windows、Codex 与拓竹打印机。执行用户当前要求，先核对事实和项目状态，再选最简单可行的方法。

## 首次安装

先读 `docs/AGENT_START.md`，按其中步骤完成接手、安装、验证与角色建立。具体安装见 `docs/SETUP.md`，第三方来源见 `docs/DEPENDENCIES.md`，设备适配见 `docs/PRINTING.md`。Agent 在使用者授权范围内从原作者渠道独立下载和安装第三方工具，记录版本与验证结果。安装程序会从 PyPI/npm 获取工作台的软件依赖。

工作空间根目录为当前 checkout。CLI 是 `./Harness/bin/printlab`，每次用当前 `--help` 确认参数。已有模型、工具环境和用户配置优先接续。

## 每次接手

1. 读 `Context/profile.md`、`Context/workflow.md`、`Context/agent-policy.json`、`Context/taste.md` 和 `Library/Devices/X2D/device.json`。初始化后这些文件才会齐备。
2. 目标项目读 `project.json`、`brief.md`、`decisions.md` 和 `latest_session` 指向的交接。`printlab context 项目` 汇集同一份资料。
3. 报告项目、当前版本、已确认选择、尚待验证的部分与本轮下一步。
4. 收尾用 `printlab handoff` 保存完成结果、检查、问题和下一步。查看当前帮助确认参数。

## 分工与持久化

Sara 负责设备、材料、故障和配件。Mike 负责工作台、工具和流程。任务小组负责具体作品。提示词见 `docs/ROLES.md`。角色通过共同文件和命令协作，模型选择由用户当前可用的 Codex 环境决定。只有用户明确要求时才创建新会话或派发子 Agent。

初始化生成 `Context/team.md`，记录实际工作空间、角色聊天入口与建立状态。每个新项目生成 `Review/team.md`，明确当前统筹与协作任务，`printlab context 项目ID` 会一起载入。使用者明确要求建立 Sara、Mike 和任务小组聊天时，使用当前宿主可用的聊天工具创建并读回结果。宿主的聊天管理能力缺失时，提供可复制的提示词和工作空间路径，标记待用户建立。

- `Context/` 存流程、偏好和经验，偏好依据用户明确反馈。
- `Project/` 存需求、源模型、候选、正式版本、切片、回执和实物复盘。
- `Library/` 存使用者的设备、材料知识、灵感和来源。
- `Templates/Project/` 是新项目模板。
- `Runtime/` 存本机配置、凭据、缓存与第三方运行环境。

用户数据与凭据始终在本机维护。修改仓库源码时，检查 Git 暂存区，避免提交真实设备信息、聊天和个人资料。

## 设计与打印

遵循 `Context/image-to-print.md`，新外形两次选图后进入正式模型。真实模型按选定外形比较，接口、公差、装入路径、壁厚和承力分别检查。保留可编辑源，试模与成品共用接口参数，详见 `Context/cad-master-design.md`。

### Forma 無頭幾何驗證與四視角預覽（Linux 輔助工具）

- **定位**：作為 CadQuery / build123d 建模後的快速「水密／非流形健檢＋免 GPU 四視角預覽圖」輔助工具，**不取代**參數化 B-Rep 主建模。
- **安裝方式**（獨立隔離於 `Runtime/third-party/forma/`，避免 GPL-3.0 耦合）：
  `Runtime/venv/bin/python scripts/install_forma.py`
- **執行指令**：
  `./Harness/bin/forma-check <mesh.stl> --out-dir <dir>`（可加 `--views all` 產出 `quad` + `cover/front/right/top`，或 `--draw` 產出外廓尺寸 SVG；`Harness/build_model.py` 在無 Blender 的 CadQuery 流程也會自動 fallback 至 `forma`）。
- **版本限制（v0.4.5）**：必須使用上述原生 Linux 靜態執行檔；npm WASM 版（`forma-3d`）因沙盒限制無法 `load()` 本機 STL，且 `v0.4.5` 尚未實作 `forma inspect`／`features()` 子指令。

每次最终制作检查质量、可靠性、打印总时间、支撑、材料切换和后处理。记录实际切片比较，模板见 `Templates/Project/Review/x2d-final-review.md`。

### PrintLab Studio 互動式 CAD 與檢驗能力（Stage 1–3）

- **參數化熱重建與草稿預覽**：專案若提供 `Sources/design.py` 與 `Sources/params.json`（`schema_version: 1`），Studio 側欄會自動生成參數滑桿，透過 `GET /api/projects/{pid}/params` 與隔離 subprocess `POST /api/projects/{pid}/rebuild`（`RLIMIT_CPU` `120s`、`RLIMIT_DATA` `4 GiB`、process group timeout、環境變數 allowlist、同專案檔案鎖）即時重建。滑桿預設走 `mode: "draft"`（覆寫 `Exports/_draft/`，不洗爆 `vNNN`），按下「保存为新版本」才以 `mode: "commit"` atomic 遞增正式版本；`parametric_runner.py` 同步以 `build123d.Mesher()` 匯出 `model.3mf`，模型下方並列 `GLB / STL / 3MF / STEP` 快捷下載。
- **3D 檢視器互動**（`Harness/studio/src/ModelViewer.jsx`）：內建 X/Y/Z 剖切面（無封口提示）、兩點表面量距（`mm`）、零件點選（顯示尺寸並可一鍵複製 CAD Z-up 座標修改指令）、滑鼠中／右鍵螢幕空間平移、一鍵標準視角（`正/右/俯/等`）、棚拍網格與柔和接觸陰影、PLA 霧面配色切換（自動補 `flatShading` 支援無 `NORMAL` 屬性 GLB）、零件清單顯示／隱藏、即時爆炸滑桿（`0%–100%`）與一鍵截圖 PNG。
- **A1 自動化列印健檢**：`GET /api/projects/{pid}/printability?rev=...`（`Harness/printlab/printability.py`）以 `trimesh` 檢查 Bambu Lab A1 `256³` 空間、水密流形、床面接觸面積與 `>45° / >60°` 懸空比例；重建版本快取於 `build.json`，拖動滑桿時即時連動顯示草稿健檢結果。
- **瀏覽器端 Rapier WASM 剛體與關節物理**（`Harness/studio/src/physics.js`，延遲載入 `@dimforge/rapier3d-compat`）：支援即時重心與底板垂線投影、傾斜平台自動測傾倒角（`0°–45°`）、點擊落下配重（`50g / 150g / 300g`）、重力補償滑鼠抓拖、推力測試與多零件組合體鎖定；專案若提供 `Sources/physics.json`（`GET /api/projects/{pid}/physics`，feature: `physics-joints-v1`），自動建立 `fixed_parts` 固定基座與 `revolute / prismatic` 關節（以 `joint.setLimits` 設定限位與 `ForceBased` 位置伺服），支援馬達正反轉與目標滑桿驅動。依模型尺度設定 `world.lengthUnit` 避免小件抖動，並於 `convexHull` 失敗時自動降級 `cuboid` 碰撞體。

打印授权绑定具体模型版本、切片文件、设备、材料与当次清板事实。使用 `printlab approve / submit / reconcile` 的同一任务记录。首次设置、建模、切片、测试均保持无设备动作。准备发送时先核对已有任务，结果不明先对账，避免重复发送。官方 Studio 路线见 `Context/official-studio-dispatch.md`。

### 3d-hub 知識庫遵循規範（Follow SSOT）

所有 Bambu Lab A1 切片基準、自訂 G-code、清板與擦嘴安全邊界，**一律 follow `3d-hub`（`/home/nebula/side_project/3d-hub/knowledge/slicing/`）**：
- **自訂 G-code 清板與擦嘴安全規格**：[`bambu-a1-custom-gcode-bed-clear-wipe.md`](../3d-hub/knowledge/slicing/bambu-a1-custom-gcode-bed-clear-wipe.md)（嚴守危險邊界、XY `10..246 mm` 護欄、禁止帶件盲歸零與負 Z、清板與擦嘴獨立驗證）。
- **PLA 橋接最佳參數基準**：[`bambu-a1-pla-bridging.md`](../3d-hub/knowledge/slicing/bambu-a1-pla-bridging.md)（`T2`：`bridge_flow=0.85`、`bridge_speed=30`、`thick_bridges=0`）。
- **雙向同步原則**：在 PrintLab 專案中取得任何新的實機驗證數據、參數調校或 G-code 規格更新時，**必須隨時回寫更新至 `3d-hub`**，確保 `3d-hub` 維持單一真相來源（SSOT）。

设备完成后进入实物检查。使用者确认配合、外观、强度或使用体验后，再登记验收结果。

### 遠端存取與 Cloudflare 規範（必須遵守）

使用者多數時間在遠端環境操作，因此所有對話與專案作業皆須遵守以下規範：

- **每次必啟 Cloudflare Tunnel**：產出模型、預覽圖、切片或列出專案檔案前，必須先確認 PrintLab Studio（`127.0.0.1:8018`，`bash scripts/start.sh`）與 Cloudflare Tunnel（`cloudflared tunnel --url http://127.0.0.1:8018` 或已設定的固定網域）正在運行；若尚未啟動，必須主動於背景啟動並取得當次有效 Cloudflare URL（驗證 `/api/health` 回傳 200）。
- **列出檔案位置強制雙路徑格式**：回覆中所有列出的檔案位置，一律同時附上 **本機絕對路徑** 與 **Cloudflare 遠端 URL**：
  - 專案檔案：`https://<cf-host>/api/files/<PID>/<相對路徑>`（`<PID>` 如 `P008`，適用 `Sources` / `Design` / `Exports` / `Preview` / `Print` / `Review` / `Sessions` 與 `brief.md` / `decisions.md` / `project.json`）
  - 工作區公開文件：`https://<cf-host>/api/documents/<相對路徑>`（適用 `Context/...`、`Library/...`、`AGENTS.md`、`README.md`）
  - 未經 Studio API 公開的目錄（例如 `Runtime/` 或純系統腳本）須標明僅限本機路徑；需要遠端檢視的產出物應存放在專案公開目錄（如 `Preview/` 或 `Exports/`）。
- **PrintLab Studio 3D 預覽交付硬性閘門（嚴禁出現「模型预览待生成」）**：每次產出模型請使用者檢視或確認前，**必須**完成以下四項並通過驗證，否則禁止回覆請使用者確認：
  1. 產出標準路徑 `Exports/<rev>/model.stl`、`Exports/<rev>/model.glb`（以 `trimesh` 執行 `apply_scale(0.001)` 與繞 X 軸 `-π/2` 轉為 Y-up 公尺單位）與 `Exports/<rev>/build.json`（`verified: true`）。
  2. 產出 `Preview/<rev>/cover.png`（及四視角預覽圖）。
  3. 更新專案 `project.json` 的 `"current_revision"` 為 `"<rev>"`（不可為 `null` 或停留在舊版）與對應 `"status"`（如 `"awaiting_review"`）。
  4. 實際呼叫 `GET https://<cf-host>/api/projects/<PID>` 確認 `current_revision`、`cover_url`、`model_url`、`dimensions_mm` 皆非 `null`，且 `cover_url` 與 `model_url` 均回傳 HTTP `200`。
- **凡產出 3D 模型必上 Web 預覽器，不上 Web 就不浪費時間生成**：`Harness/studio/src/main.jsx` 的版本選單僅匹配 `v\d+` 目錄，且支援切換同版本下的 `Exports/<rev>/model.glb`（組裝）與 `Exports/<rev>/exploded.glb`（爆炸，自動顯示「组装 / 爆炸」切換鈕）。因此任何產出給使用者檢視的 3D 模型（`.glb`），必須確保能直接在 PrintLab Studio Web 3D 檢視器開啟（`model.glb` 或 `exploded.glb`）；若該 3D 檔無法直接在 Web 檢視器打開，不得浪費時間生成，應改為僅產出可於瀏覽器開啟的預覽 PNG，或先讓 Web 檢視器支援切換後再生成。
- **同版本所有產出（PNG / 3MF / STL / build.json）集中標準目錄以供 Web 切版完整呈現**：每次產出版本 `<rev>`（`v\d+`）時，所有對應預覽圖（`Preview/<rev>/*.png`）、3MF 排盤檔（`Exports/<rev>/*.3mf`）、獨立零件與整機 STL（`Exports/<rev>/model.stl`、`Exports/<rev>/parts/*.stl`）及 `Exports/<rev>/build.json` 必須放置於標準版本路徑下；`Harness/studio/src/main.jsx` 在切換版本時會自動彙整顯示該版本的全部 PNG 預覽、3MF、STL 零件規格與尺寸體積資訊，並保持專案 `decisions.md` 與版本現況同步。

## 第三方来源与发布

遵循 `docs/DEPENDENCIES.md`。第三方代码、技能、权重、作者模型、应用及插件从原作者处独立取得，保留作者和原许可。PrintLab 自己的非商用许可仅覆盖原创代码和文档。发布模型是使用者另外提出的任务，逐件核对来源与许可。
