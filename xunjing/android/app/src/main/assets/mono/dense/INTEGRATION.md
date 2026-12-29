# Android 集成 — Dense 语义着色 / 动态人物剔除（task-33，可选）

> 只读参考 `xunjing/android` 现有 v4.1 的 `DenseGLView.java` / `DenseMapStore.java` / `Dense3DViewActivity.java`；
> **semantic-dev 未修改 `xunjing/android`**。以下给出“零改渲染”的 drop-in 路径与“语义着色开关”的最小改法。
> 所有文件在 `dense_semantic/out/`，可直接复制版在 `dense_semantic/android_ready/`（含 `SHA256SUMS.txt`）。

> **⚠ 顶点序/几何兼容范围（重要，cpp-core 提醒）**：本目录的 `dense_semantic.xmesh` / `dense_semantic_overlay.xmesh` / `dense_semantic.xlabels` **只对 v4 内置 EuRoC 57KF 资产有效**：`dense_recon/out/dense.xmesh`（**42,025V / 70,735T**，SHA `aa3099cb…`）。`overlay.xmesh` 的“同几何 drop-in”仅对这份 42,025V 资产成立。
> **不要**把 overlay 或 `.xlabels` 直接套到 `dense_ondevice` 的 37KF on-device 结果（cpp-core 报 **26,422V / 45,503T**，新几何/新顶点序）或任何用户自采/重建 mesh 上——顶点序不同会错贴标签。对 on-device 结果需**另做投影/重映射**（本任务未提供，需先用其关键帧/位姿/深度重新投影或顶点匹配）。App 应只在内置 v4 demo 资产启用语义着色；其它 dense entry（on-device/导入）显示“无预计算语义标签”，不要假称自动语义。

## 0. 先看结论（真实覆盖，别把结构标签当物体语义）

- 检测器语义（COCO-320 conf .35 + OIV7-320 new_indoor conf .25，57 关键帧）：**只有 Person 类**，2,531 顶点 = **6.02%**（COCO 53 帧 person 框；OIV7 new 类 0 框；COCO bench×5 / boat×1 为整图误检，按几何策略剔除）。
- 结构启发式（相对高度+法向）：floor 2,365 (5.63%)、wall_vertical 11,997 (28.55%)、ceiling_overhead 9,746 (23.19%) = **57.37%**；未标注 **36.61%**。
- 动态剔除：Person 顶点 2,531 (6.02%)、三角 5,070 (7.17%) 被移除；静态 mesh **39,476 V / 65,665 T**；无 inpaint；边界边 11,563→11,563（净不变：纯人物碎片消失与人物区新边界抵消），连通分量 1,012→991。
- **没有语义 GT、不是逐像素分割**；结构标签只是高度/法向粗分区；不要宣称精度/召回。App 上请显示“仅 Person 为检测器语义；其余为几何粗标签；36.6% 未标注”。

## 1. 文件与集成方式

| `android_ready/` 文件 | 大小 | 作用 | 集成建议 |
|---|---:|---|---|
| **`dense_semantic_overlay.xmesh`** | 1,647,360 B | **推荐快速预览**：与原始 `dense.xmesh` **同 V/T/positions/normals/indices/vertex order/bounds**（已校验逐字节一致），仅颜色替换：有标签=语义色，未标注=原灰度 | **drop-in**：同名覆盖 demo `assets/mono/dense/dense.xmesh`（保留原名 `dense.xmesh` 或改成 `xmesh_file`）；`DenseGLView` 的逐顶点色 Lambert 不需改 shader |
| `dense_semantic.xmesh` | 1,647,360 B | 全语义色（未标注=中性深灰 `#4B5560`），同几何 | 与 overlay 二选一；或作为第二种“语义模式”几何 |
| `dense_dynamic_removed.xmesh` | 1,538,088 B | 去除 Person 后的静态 mesh：**39,476 V / 65,665 T**，compact 重编号，XMSH v1，语义色 | 作为独立 demo/“去人静态”模式加载（不要与原始 `.xlabels` 混用；保留原序映射见 `dense_dynamic_removed_labels.json`） |
| `dense_semantic.xlabels` | 168,132 B | 每顶点紧凑标签：uint16 class_id + uint8 dynamic + uint8 conf（原顶点序 42,025） | 可选：按类高亮/过滤、动态显示、图例计数；见 §2 |
| `dense_semantic_labels.json` | ~3 MB | 标签表/中文名/颜色/直方图/逐顶点数组（class_id、votes、confidence、dynamic…） | 可选：图例/调试；普通着色泽只读 xmesh 即可 |
| `dense_semantic_labels_compact.json` | 小 | 仅标签表+直方图+统计（见下，若提供） | App 图例常量可直接抄 |
| `metrics.json` | — | 全部实测统计/耗时/边界/连通分量 | 报告/证明 |
| `preview/*` | — | 语义多视角/直方图/关键帧投影/去人对照 | v4 报告截图可引用 |

> `android_ready/` 由 `out/` 复制；`SHA256SUMS.txt` 可核对。原始 `dense.xmesh` 在 `Xunjing/android/app/src/main/assets/mono/dense/` 或 `dense_recon/out/`，本目录不改。

### 1.1 最快路径（不改 Java 逻辑，约 5 分钟）
1. 把 `dense_semantic_overlay.xmesh` 复制为 `app/src/main/assets/mono/dense/dense_semantic_overlay.xmesh`（或备份原 `dense.xmesh` 后同名覆盖 demo）。
2. 让内置 demo 条目使用这个 xmesh（`DenseMapStore.Entry.xmeshPath` / `dense_meta` 的 `xmesh_file` 或 `ASSET_DIR` 读取处）；`DenseMapStore.Geometry` 解析 XMSH 的 colors → `DenseGLView` 原有 `aColor` 直接渲染。
3. 在 `Dense3DViewActivity` 顶部/说明文字加一句（truth text）：
   `语义着色：检测器仅 Person（6.0% 顶点）；floor/wall/ceiling 为几何启发式（57.4%）；36.6% 未标注；无 GT。`
4. （可选）把 `dense_dynamic_removed.xmesh` 作为另一个 demo entry/按钮加载，标题 `EuRoC dense · 静态去人（-2,531V/-5,070T）`。

### 1.2 带“语义着色”开关的最小改法（推荐但可选）
现有 `DenseMapStore.Geometry`（`pos,nrm,col,idx` float[] RGBA）与 `DenseGLView.rebuild()` 是现成的：
1. 增加第二套颜色：解析原始 `dense.xmesh`（灰度）与 `dense_semantic_overlay.xmesh`（或 `dense_semantic.xmesh`），只保留两套 RGBA；几何只保留一份（positions/normals/indices 相同）。可加 `Geometry.colOriginal/colSemantic` 或 `int colorMode`。
2. `DenseGLView` 加：
   ```java
   public static final int COLOR_ORIGINAL = 0, COLOR_SEMANTIC = 1; // 或 2=full semantic
   private volatile int colorMode = COLOR_ORIGINAL;
   public void setColorMode(int m) { colorMode = m; rebuild(); requestRender(); } // rebuild 里按 colorMode 选颜色数组
   ```
   （`rebuild()` 已从 `g.col` 组装 interleaved VBO；只需换成对应颜色的 `float[]`，不改 shader。）
3. `Dense3DViewActivity` 加按钮（与 `bSolid/bPoints/bWire` 一排或新一行）：
   `Button bSem = MonoUi.pill(this, "语义着色", false);` 点击切换 `gl.setColorMode(...)`，更新文案 `语义着色: 开/关`，并 `Toast`/信息行显示上面覆盖说明。
4. 图例（建议直接内嵌 5 项，见 §3）：`人 Person #EF7150`、`地面/地板 #C9B18A`、`墙面/竖直结构 #7FA3C4`、`顶棚/上部结构 #B2A1D6`、`未标注 #4B5560`。
5. 如果要在“已导入/本机重建”的 dense 地图也用语义：semantic 标签只针对内置 EuRoC 资产（`euroc_mh01_dense_vo01`）；用户自己采集/重建的 mesh 没有标签；`DenseMapStore` 检出 `dense_semantic.xlabels` 存在才显示开关（否则灰色禁用），不要假称自动语义。

### 1.3 动态剔除展示
- 最简：单独 demo entry 加载 `dense_dynamic_removed.xmesh`；统计文字：`Person 2,531V (6.0%) / 5,070T (7.2%) 已剔除；静态 39,476V/65,665T；无修补，边界边 11,563→11,563、连通分量 1,012→991`。
- 若在完整 mesh 上切换：读 `dense_semantic.xlabels` 的 `dynamic` 字节数组，重建索引时跳过 `dynamic[a]|dynamic[b]|dynamic[c]` 的三角形（等价于我们的 39,476V/65,665T；重编号可参考 `dense_dynamic_removed_labels.json.kept_original_index`）。
- 不要声称“已修复/补全动态区域”；我们不做 inpaint；人区域留下孔洞/碎片减少。

## 2. `dense_semantic.xlabels`（XLB1）格式

全部 little-endian；与原 `dense.xmesh` 相同顶点顺序（42,025）：

| 偏移 | 类型 | 字段 | 值/说明 |
|---:|---|---|---|
| 0 | char[4] | magic | `XLB1` (`58 4C 42 31`) |
| 4 | uint32 | version | `1` |
| 8 | uint32 | header_bytes | `32` |
| 12 | uint32 | vertex_count | `42025` |
| 16 | uint32 | label_offset | `32` |
| 20 | uint32 | dynamic_offset | `32 + 2*V = 84082` |
| 24 | uint32 | conf_offset | `32 + 3*V = 126107` |
| 28 | uint32 | flags | `1`（bit0: 存在 dynamic 字节数组） |
| 32 | uint16[V] | class_id | OIV7 0..600（当前仅 381 Person）；结构自定义 `65001` floor / `65002` wall_vertical / `65003` ceiling_overhead；`65535` unlabeled |
| dynamic_offset | uint8[V] | dynamic | 1 = Person（动态，建议剔除）；其余 0 |
| conf_offset | uint8[V] | confidence | 检测器：`vote_share*(1-exp(-votes/2))*255`（~0.5–1.0）；结构：固定 128（0.5 启发式分数，非概率）；未标注 0 |

总大小 = `32 + 4*V = 168,132` 字节。Java 解析示例：

```java
byte[] b = readAsset("mono/dense/dense_semantic.xlabels");
ByteBuffer bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
byte[] magic = new byte[4]; bb.get(magic);            // "XLB1"
int version = bb.getInt(), headerBytes = bb.getInt();
int V = bb.getInt();
int labelOff = bb.getInt(), dynOff = bb.getInt(), confOff = bb.getInt(), flags = bb.getInt();
ShortBuffer lab = bb.duplicate().order(ByteOrder.LITTLE_ENDIAN).position(labelOff).slice().asShortBuffer(); // unsigned: lab.get(i) & 0xFFFF
int dynIdx = dynOff;      // b[dynIdx + i] == 1 -> dynamic Person
int confIdx = confOff;    // b[confIdx + i] & 0xFF
for (int i = 0; i < V; i++) {
    int id = lab.get(i) & 0xFFFF;
    boolean dyn = b[dynIdx + i] != 0;
    // color = LABELS[id].color  (see §3 / labels json)
}
```

> 注意：`dense_dynamic_removed.xmesh` 是 compact 重编号后的 39,476 顶点，**不要**直接拿原 42,025 的 `.xlabels` 按新下标读；原序→新序见 `dense_dynamic_removed_labels.json.kept_original_index`；该 JSON 也给了 `class_id` 列表。

## 3. 标签表与固定色（`dense_semantic_labels.json → labels`）

| class_id | en | zh | hex | RGB | 顶点 | 占比 | 来源 |
|---:|---|---|---|---|---:|---:|---|
| 381 | Person | 人 | `#EF7150` | 239,113,80 | 2,531 | 6.02% | 检测器（COCO-320 person → OIV7 Person 381；固定色同 semantic_mvp_v3） |
| 65001 | floor | 地面/地板 | `#C9B18A` | 201,177,138 | 2,365 | 5.63% | 结构启发式（relative height ≤ -4.5 & normal.up > -0.15） |
| 65002 | wall_vertical | 墙面/竖直结构 | `#7FA3C4` | 127,163,196 | 11,997 | 28.55% | 结构启发式（\|n·up\|<0.35 & 中高度；含机架/管道） |
| 65003 | ceiling_overhead | 顶棚/上部结构 | `#B2A1D6` | 178,161,214 | 9,746 | 23.19% | 结构启发式（relative height ≥ 9.5 & normal.up < 0.35；含顶部管道） |
| 65535 | unlabeled | 未标注 | `#4B5560` | 75,85,96 | 15,386 | 36.61% | 无检测票且不满足结构规则（多为主观上表面/托盘/模糊区） |

- 检测器类映射规则（general）：COCO-80 → `class_colors.json.coco80_fallback.classes[cid].oiv7_class_id` → OIV7 `canonical_id`；OIV7 → `canonical_id`；颜色 = OIV7 canonical class 的固定 `color`/`argb`。**本资产实际只出现 Person(381)**（完整 601 类表在 `semantic_mvp_v3/class_colors.json`；结构 id 65001–65003 为本任务自定义，需单独表）。
- 结构色是为了与 OIV7 601 色区分；`dense_semantic_labels.json` 的 `labels` 数组即 App 可直接嵌入的 label table（含 `rgb`）。
- overlay xmesh 的未标注顶点保留 `dense_recon` 原灰度（R=G=B）；full semantic xmesh 的未标注 = `#4B5560`。

## 4. 验证要点（android-build 可复核）

- `dense_semantic.xmesh` / `dense_semantic_overlay.xmesh` 与 `dense_recon/out/dense.xmesh`：V=42,025、T=70,735、positions/normals/indices **逐字节相同**，仅 colors 不同；bounds 相同；文件均 1,647,360 B。
- `.xlabels`: magic `XLB1`, V=42,025, total 168,132 B; `sum(dynamic)==2531`; unique class ids = {381:2531, 65001:2365, 65002:11997, 65003:9746, 65535:15386}；`conf>0` 顶点数 = 26,639 (= 2531+24108)。
- `dense_dynamic_removed.xmesh`: V=39,476, T=65,665, 1,538,088 B; 无 dynamic 顶点（按 `removed_triangles` 重建结果）。
- 原始 `dense.xmesh`/`dense_mesh.ply` 未改（SHA 见 `benchmark.json` / `dense_recon`）。
- 建议实测：`Dense3DViewActivity` 加载语义/overlay xmesh 的 GL 帧率、PSS、切换耗时；v4.1 已有加载/auto-rotate/点云/线框路径，语义仅是颜色变化；**未在 Android 设备上验证 semantic**（semantic-dev 未改 Android；android-build 实测为准）。

## 5. 给 App 的文案（诚实边界，建议原样/精简显示）

> **语义着色（实验）**：基于 COCO-320/OIV7-320 对 57 个 EuRoC 关键帧的真实检测 → 多视图顶点投票 + 深度一致性；EuRoC 灰度场景只检出 **Person**（2,531 顶点/6.0%）；**地面/墙面/顶棚为高度+法向几何启发式粗标签（57.4%）**，36.6% 未标注；无语义 GT、非逐像素分割、2D 框反投影有边界噪声。动态剔除仅移除 Person 顶点/三角（2,531V/5,070T），**未修补孔洞**；不是精确动态物体跟踪。
