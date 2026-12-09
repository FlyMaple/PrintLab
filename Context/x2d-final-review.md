# 最终制作 Review

模型完成后，在同一次 Review 中核对质量、可靠性和总成本，使用 `Templates/Project/Review/x2d-final-review.md`。

1. 对照已确认外形、接口、握感与表面要求。
2. 核对本机喷嘴、材料、AMS/外挂、板型和切片配置。
3. 比较摆放方向、按颜色/高度分件分盘、支撑接触层与同层换色次数。
4. 评估双喷嘴、异材支撑和局部层高对当前模型的收益。兼容性须有材料依据。
5. 候选实际切片，统计全套时间、主料、支撑、冲刷、换盘与后处理。等人换盘的时间未知时注明。
6. 保存选择理由、来源文件 hash、预计结果与仍需实物检查的部位。
7. **薄壁／高瘦件切片 Checklist（沿用使用者既有材料溫風調校）**：
   - **擺放與抓地**：`Z > 100 mm` 且貼板跨距 `< Z/3` 時，旋轉 `90°` 使最長底邊平行 Y 軸，設 `brim_type = outer_and_inner`、`brim_width = 8–10 mm`、`brim_object_gap = 0–0.05 mm`。
   - **高層防甩倒**：`travel_acceleration = 4000–5000 mm/s²`、`default_acceleration = 2500–3500 mm/s²`、`travel_speed = 350–450 mm/s`（或 `z > 120 mm` 降速至 `50–60%`）。
   - **消除 Gap infill 溢料與速差**：`wall_generator = arachne`、`outer_wall_line_width = 0.42–0.45 mm`、`inner_wall_speed = 120–150 mm/s`（貼近外牆 `75–90 mm/s`）；既定 PETG 溫度、風扇與乾燥設定預設保留不變。

以设备实际支持为准。单喷与双喷的收益需要针对具体任务比较。多喷嘴能力不代表每件作品都适合多材料。
