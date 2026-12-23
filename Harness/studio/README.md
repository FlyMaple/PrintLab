# PrintLab 网页工作台

React 19 + Vite 6 + Three.js，读取本机 FastAPI 数据。生产启动使用仓库根目录 `scripts/start.sh`。

```bash
pnpm install
pnpm run build
pnpm run dev
```

开发服务器将 `/api` 转发到本机 8018。新项目、库存与具体作品继续通过 Codex 和 PrintLab 共享命令保存，待打印页面提供绑定任务的确认流程。

## 三维检视与工程检查组件

- `src/ModelViewer.jsx`：支持左键旋转、中／右键平移、滚轮缩放、X/Y/Z 剖切面、两点表面量距（`mm`）、零件点选与热重载保留视角。
- `src/ParamPanel.jsx`：读取 `Sources/params.json` schema 自动生成滑杆，内建 debounce、`AbortController` 与 latest-wins 热重建。
- `src/PrintabilityCard.jsx`：显示 Bambu Lab A1 `256³` 空间、水密实体、床面接触与 `>45° / >60°` 悬空面积体检结果。
- `src/physics.js`：按需延迟加载 `@dimforge/rapier3d-compat`（WASM 刚体物理），提供重心与底面投影垂线、倾斜平台自动测倾倒角（`0°–45°`）、点击落下配重（`50g / 150g / 300g`）与退化凸包 `cuboid` 降级。
