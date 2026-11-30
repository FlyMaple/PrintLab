# 倒掛架 · 项目分工

| 事项 | 负责角色 | 当前任务与状态 | 证据或交接 |
| --- | --- | --- | --- |
| 项目统筹、需求与正式版本 | 任务小组当前 Agent（主對話） | 已建立 `P002`、備份零件 A 手繪參考圖並整理 `brief.md` 與 `decisions.md`；待與使用者討論尺寸、掛載對象與 B/C 鎖定機構 | `project.json.latest_session` |
| 设备、材料与配件 | Sara | 待確認：沿用 Bambu Lab A1 與手邊耗材（PLA / PETG），評估 B/C 快拆卡扣所需的彈性與公差 | `brief.md`、`Library/Materials/` |
| 安装、工具与流程故障 | Mike | 本機 `build123d 0.13.0` + `trimesh 5.2.2` + `lib3mf 2.5.0` 已就緒，尺寸確認後可直接產出參數化 3MF／STL／GLB | `Runtime/venv` |
| 建模、切片和实物反馈 | 任务小组 | 處於「需求與尺寸討論」階段；尺寸定案後設計 `v001` 骨架組裝原型（可先印局部卡榫試模再印整組） | `Design/`、`Print/`、`Review/` |

每次转交注明项目 ID、当前版本、具体问题、已确认条件、期望产出和相关路径。接手者读 `printlab context 项目ID`。实际执行后填写状态与证据。

项目统筹者负责正式文件与版本指针。并行候选使用独立目录，逐个核对后合入。会话结束运行 `printlab handoff 项目ID --note "交接内容"`。
