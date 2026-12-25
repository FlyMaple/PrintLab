# P017 v011 數位交接 Review（t1r）

- **結論**：**LGTM**（可供數位檢視交接；無阻擋項目，但有 2 項 Medium 幾何／列印風險建議於審閱時一併揭露，2 項 Low 交付紀錄缺口）
- **查證依據**：本機唯讀檔案與 `trimesh` 實測核對（未上網查證）；未修改專案檔、未提交、未部署、未接觸印表機。

## 已核對一致之交付證據
- 產出齊備且狀態一致：`project.json`（`current_revision: "v011"`, `status: "awaiting_review"`）、`Exports/v011/build.json`（`verified: true`）、`Exports/v011/model.3mf`、`Exports/v011/model.stl`、`Exports/v011/model.glb`、`Exports/v011/plate-4.gcode.3mf`、`Preview/v011/*`。
- 槽區與干涉核對吻合：`Sources/reuse_original_seats.py` 產出單一水密內托（`48,019.80 -> 19,770.54 mm³`），三槽在 `r <= 20.8 mm` 內與 `Sources/original.3mf` 零差異，中心距 `48.91 mm`、下槽深 `23.03 mm`；`Exports/v011/seat-check.json`（40×20 mm 量規置中零重疊、四向 ±1 mm 接觸槽壁、`base-insert` 與 `lid-insert` 零交疊）及 `Exports/v011/retention.json`（垂直提起於 `26 mm` 樣點首觸盒蓋）與 `decisions.md` 一致。
- 切片數據吻合：`Exports/v011/slice-result.json` 第 4 盤 Bambu A1 PETG 為 `102.42 g`（`102.4159 g`）、`4:36:07`（`16567.28 s`）、`warning_message: ""`、無支撐（`support_toolpath_time: 0`）、無換料（`filament_change_times: 0`）；高於原 `60.96 g` 目標已於 `decisions.md` 如實揭露。
- 預覽圖補充：`Preview/v011/cover.png` 與 `Preview/v011/seated-gauge.png` 槽底與槽緣的條紋／缺角屬 `Sources/render_assembly.py` 畫家演算法排序雜訊，非網格破面。

## 問題清單（依嚴重度）
- **[Medium] 原版上層階梯槽口被裁除**（`Sources/reuse_original_seats.py`、`Exports/v011/model.3mf`、`decisions.md`）
  - `retainers` 以 `r = 21.95 mm` 圓柱裁切，完整保留下層 Ø41 mm 槽壁與槽底（`Z = -13.09 .. +9.943 mm`），但裁掉了 `Sources/original.3mf` 在 `Z = +9.943 .. +14.584 mm`（高 `4.64 mm`）的上層 Ø50.6 mm（`r = 25.30 mm`）外圍階梯。若實際 CX 陀螺外圈仰賴該上層階梯承托，需於數位審閱確認是否接受。
- **[Medium] 左右外端槽壁最薄僅 `0.634 mm`**（`Sources/reuse_original_seats.py`、`Exports/v011/model.3mf`）
  - `fit = box([140, 44.55, 100], [0, -0.575, 0])` 截斷於 `X = ±70.00 mm`，外側槽心 `±48.91 mm`、內壁至 `69.366 mm`，使左右外端最薄壁僅 `0.634 mm`（0.4 mm 噴嘴 2 圈壁約 0.84 mm，局部會退化為單圈薄壁；`+Y` 側為 `1.20 mm`）。切片雖無警告，列印強度需留意。
- **[Low] `Exports/v011/seat-check.json` 缺少對應產出腳本**（`Sources/`、`Exports/v011/seat-check.json`）
  - `Sources/` 下無產生 `seat-check.json` 的腳本（僅 `Sources/check_payload.py` 產生 `retention.json`），可重現性略弱；本輪已獨立驗證關鍵數值一致。
- **[Low] `latest_session` 尚未更新至 v011**（`project.json`、`Sessions/20261223-205035-7460c63f.md`）
  - `project.json` 的 `latest_session` 仍指向 v010 檢討紀錄（「本輪無新版幾何」），建議正式交接前補寫 v011 session handoff。

## 未驗證項
- 實體 Beyblade CX 陀螺裝入配合、上層外圈承托與倒置／晃動保持力（無上壓墊，提起有間隙，僅以 40×20 mm 圓柱量規靜態抽樣）。
- 實際列印件之 `0.634 mm` 外端薄壁強度、PETG 收縮公差、鉸鏈銷與扣具裝配手感（`Exports/v011/motion.json` 仍存在 `0°` 閉合 `lid-base` 名義重疊 `4.098 mm³` 及扣具剛體旋轉行程最大 `14.67 mm³` 交疊，屬示意模型）。
- 其他盤面配置（僅驗證第 4 盤切片）與 PrintLab Studio / Cloudflare 遠端預覽 API 連線狀態。
