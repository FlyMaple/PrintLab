# 懸掛式衛生紙收納架 · 项目分工

| 事项 | 负责角色 | 当前任务与状态 | 证据或交接 |
| --- | --- | --- | --- |
| 项目统筹、需求与正式版本 | 任务小组当前 Agent（主對話） | 已建立 `P001` 並整理 `brief.md` 與 `decisions.md`，待使用者補充實測尺寸與選擇是否先出外觀概念圖 | `project.json.latest_session` |
| 设备、材料与配件 | Sara | 待核對：印表機機型與最大成型尺寸、本體與獨立卡扣的耗材建議（例如 PETG vs PLA 彈性與耐疲勞差異）；確認本案無需非列印配件 | `Library/Devices/`、`Library/Materials/`、`brief.md` |
| 安装、工具与流程故障 | Mike | 待核對：本機尚未安裝 CAD 建模引擎（`cad-server` / `build123d` / `CadQuery`）與 Linux 切片工具路徑；進入建模前需補齊並驗證匯出預覽 | `printlab doctor`、`docs/CAD_SETUP.md` |
| 建模、切片和实物反馈 | 任务小组 | 處於「需求交流」階段；待實測尺寸確認後進入外形選型（概念圖／三視圖）與參數化 CAD（優先製作單顆卡扣試模驗證公差） | `Design/`、`Print/`、`Review/` |

每次转交注明项目 ID、当前版本、具体问题、已确认条件、期望产出和相关路径。接手者读 `printlab context 项目ID`。实际执行后填写状态与证据。

项目统筹者负责正式文件与版本指针。并行候选使用独立目录，逐个核对后合入。会话结束运行 `printlab handoff 项目ID --note "交接内容"`。
