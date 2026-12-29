# mono_vo API 1.2.0 — 动态物体框/mask + reset segment 诊断（Android v5 集成说明）

> 面向 android-build / task-18 v5；对应 task-30。**只改 `mono_vo/`，未改 android 主源码**；下面是可直接复制的接口与参考补丁。
> 头文件：`include/mono_vo_engine.h`；实现：`src/mono_vo_engine.cpp`（仍只需复制这 2 个文件）。
> **无 mask 的旧调用 `process(gray, ts)` 行为逐位不变**：已用同一二进制重跑 EuRoC 600 帧 no-mask，`trajectory_tum.txt` SHA-256 与旧 task-15 结果完全一致（`b44ccde…`）；旧 `results/` 未动，新结果在 `results_robust/`。

## 1. 新增 API（API 1.2.0，向后兼容 1.1.0）

```cpp
// 1) 每帧可选动态框（YOLO person/animal 等）。engine 会 mask 传入的【所有】框；
//    调用方负责只传动态类（可用 helper 或自己按 label 过滤）。
struct MonoVoDynamicBox {
  float x1 = 0, y1 = 0, x2 = 0, y2 = 0;  // xyxy；默认=输入 gray 的像素坐标（与 process 的 gray 同帧）
  int class_id = -1;                      // COCO-80 id（仅记录；engine 不按 class 过滤）
  float score = 0;                        // 仅记录
  bool normalized = false;                // true: [0,1] 归一化到 gray 宽高
};
bool monoVoIsDynamicCocoClass(int class_id); // 默认建议：person(0) + 动物(14..23)；不含车辆（见 §4 误检说明）
MonoVoConfig cfg = monoVoPresetEuroc();      // 或 presetIsaac；preset 不变
cfg.dynamic_box_pad_px = 8;                  // 可选：框外扩像素（默认 0；建议 4–12 抗 YOLO 抖动/边缘）

// 2) process 三个重载（同步、单线程、不抛异常）：
MonoVoOutput process(const cv::Mat& gray, int64_t ts_ns);                        // 旧路径，无 mask
MonoVoOutput process(const cv::Mat& gray, int64_t ts_ns,
                     const std::vector<MonoVoDynamicBox>& dynamic_boxes);         // 动态框
MonoVoOutput process(const cv::Mat& gray, int64_t ts_ns,
                     const cv::Mat& dynamic_mask);                               // 自定义 mask：CV_8UC1 同尺寸，非0=动态
// 空 vector / 空 Mat 等价于无 mask（逐位同旧行为）；错误 mask 尺寸/类型 → state=ERROR+message，不崩溃。
```
**mask 作用**（对 boxes 或 mask 一样）：
1. 新特征检测 `goodFeaturesToTrack` 的 mask 置 0（初始化参考帧、补点、init 重启都不在动态区选点）；
2. KLT 跟踪：当前帧位置落在动态区（去畸变后）的轨迹直接丢弃（`klt_rejected_dynamic` 计数）；
3. 被丢弃的轨迹不参与 PnP / 锚帧三角化 / 两视图初始化。
4. 已有 3D 路标不会主动删除（其轨迹被丢弃后自然不再参与）；动态区已有地图点不会被 PnP 使用（无对应轨迹）。
5. 坐标：boxes/mask 在 **原始输入图像** 像素系；若 `dist_coeffs` 非空，engine 会把 mask 重采样到内部去畸变帧再应用（`cv::remap` nearest）。
6. 不依赖 class：调用方过滤（person/animal/车辆按场景）；engine 只认几何框。

**新增输出/统计字段**（向后兼容，新增字段默认 0）：
- `MonoVoFrameStats`：`dynamic_mask_applied`、`dynamic_boxes_used`、`dynamic_mask_px`（原始图像素面积）、`klt_rejected_dynamic`、`dynamic_mask_ms`。
- `MonoVoOutput`（segment 诊断）：`segment_id`（0 起；每次自动 reset +1；手动 `reset()` 归 0）、`segment_start_frame`（当前段初始化参考帧；init 重启会更新）、`approx_anchor_valid`、`R_old_new[9]`/`t_old_new[3]`（见 §3）。
- `MonoVoPoint3D`：新增 `segment_id`。
- `MonoVoResetAnchor` 与 `std::vector<MonoVoResetAnchor> resetAnchors() const`：每次自动 reset 的历史记录。
- `monoVoVersion()` → `xunjing_mono_vo 1.2.0 ...`；`kMonoVoApiVersionMinor=2`。

## 2. Android/JNI 参考补丁（v5）

当前 Android 的 `MonoYolo.Detection`（`MonoYolo.java`）字段：`x1,y1,x2,y2, score, classId(canonical OIV7 空间), provider(0=COCO/1=OIV7), providerClassId(raw), labelEn, labelZh`。
**不要直接把 `Detection.classId` 传给 `monoVoIsDynamicCocoClass`**（它是重映射后的 canonical id）。两种过滤方式二选一：
- 推荐：按 `labelEn` 判断 —— dynamic if `labelEn` ∈ {`person`, `bird`, `cat`, `dog`, `horse`, `sheep`, `cow`, `elephant`, `bear`, `zebra`, `giraffe`}；或
- 若 `provider == 0`：`monoVoIsDynamicCocoClass(providerClassId)`（COCO 0 / 14..23）；`provider == 1` 的 OIV7 类按 `labelEn/labelZh` 自行判断。
**默认不把 vehicle 类加入动态**：host 在 EuRoC 上实测 YOLOv8n-320 把静态蓝色门误检为 `train`（score 0.34, 框 302..728×8..172）；把车辆类也 mask 会伤跟踪（见 §4：all_dynamic 变体 TRACKING 84.2%、6 resets vs 92.7%/2）。若你的场景真有叉车/车辆，请用专门类别或更高置信度/连续多帧确认。

### 2.1 C++ JNI（加到 `mono_slam_jni.cpp`）

建议新增一个带框的 process，保留旧 `nativeProcess` 作为无 mask 回退：

```cpp
extern "C" JNIEXPORT jint JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeProcessWithBoxes(
    JNIEnv* env, jclass, jlong handle, jbyteArray jgray, jlong timestampNs,
    jfloatArray jboxes, jfloatArray jout) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (h == nullptr || !h->engine || jgray == nullptr || jout == nullptr) return 4;
  if (env->GetArrayLength(jout) < kCapacity) { /* 同旧 nativeProcess 错误处理 */ return 4; }
  std::vector<xunjing::mono_vo::MonoVoDynamicBox> boxes;
  if (jboxes != nullptr && env->GetArrayLength(jboxes) >= 1) {
    const jsize n = env->GetArrayLength(jboxes);
    std::vector<float> b(n);
    env->GetFloatArrayRegion(jboxes, 0, n, b.data());
    int count = static_cast<int>(b[0]);               // pack: [count, (x1,y1,x2,y2,score,classId) * count]
    if (count > 0 && 1 + count * 7 <= n) {
      boxes.reserve(count);
      for (int i = 0; i < count; ++i) {
        const float* p = &b[1 + i * 7];
        xunjing::mono_vo::MonoVoDynamicBox d;
        d.x1 = p[0]; d.y1 = p[1]; d.x2 = p[2]; d.y2 = p[3]; d.score = p[4]; d.class_id = (int)p[5];
        boxes.push_back(d);                            // 像素坐标，与 gray 同帧
      }
    }
  }
  // ...复制 gray 到 cv::Mat（同旧 nativeProcess）...
  auto o = boxes.empty() ? h->engine->process(gray, (int64_t)timestampNs)
                         : h->engine->process(gray, (int64_t)timestampNs, boxes);
  // ...用与旧 nativeProcess 相同的打包代码写 out（见 2.2 的 HDR=48 扩展）...
}
```
> 若不想复制大段打包代码，可先把旧 `nativeProcess` 的实现提取为内部函数 `packOutput(o, out)`；带框版本只替换 `engine->process(...)` 一行。

### 2.2 建议的 v5 输出 header 扩展（`HDR 40 → 48`）

为不破坏旧字段次序，在旧 header（0..39）后追加 8 个 float；`OFF2D/OFF3D/CAPACITY` 相应后移 8：

| out 下标 | 字段 | 说明 |
|---:|---|---|
| 40 | `segment_id` | 当前 map/world 段；自动 reset +1；手动 reset 归0 |
| 41 | `segment_start_frame` | 当前段初始化参考帧（世界原点；init 重启会更新） |
| 42 | `approx_anchor_valid` | 0/1；段 0 为 0，reset 后为 1（近似锚点可用，仅诊断） |
| 43 | `dynamic_mask_applied` | 0/1 |
| 44 | `dynamic_boxes_used` | 本帧实际生效框数 |
| 45 | `dynamic_mask_px` | mask 原始图像素面积 |
| 46 | `klt_rejected_dynamic` | 被 mask 丢弃的 KLT 幸存轨迹数 |
| 47 | `dynamic_mask_ms` | 构 mask 耗时 ms |

- `kHdr=48`, `kOff2d=48`, `kOff3d=48 + 600*5 = 3048`, `kCapacity = 3048 + 12000*6 = 75048`；Java `HDR=48, OFF2D=HDR, OFF3D=HDR+MAX2D*STRIDE2D, CAPACITY=OFF3D+MAX3D*STRIDE3D`；`Rwc`/`twc` 仍在 `28..36`/`37..39` 不变；2D/3D payload 偏移改为新常量。旧 `nativeProcess` 与 `nativeProcessWithBoxes` 共用同一打包函数。
- `map3d` stride 可保持 6（x,y,z,id,obs,createdFrame）；点所属段 = 该帧 `segment_id`（或改 stride 7 加 segmentId）。
- 另加一个低成本 JNI 读取 reset 诊断历史（字符串，仅诊断/日志/存盘用）：
```cpp
extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeResetAnchorsJson(JNIEnv* env, jclass, jlong handle) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (!h || !h->engine) return env->NewStringUTF("[]");
  std::vector<xunjing::mono_vo::MonoVoResetAnchor> as = h->engine->resetAnchors();
  // 自行拼 JSON（from_segment,to_segment,reset_frame,origin_frame,last_good_frame,gap_frames,R_old_new,t_old_new,approximate）
}
```
（或只把 `segment_id` 等在 UI/日志中记录；`resetAnchors()` 保存的 `origin_frame/gap_frames` 见 §3。）

### 2.3 Java 侧（`MonoSlamEngine.java` + `MonoSlamActivity`）

```java
// MonoSlamEngine.java
public static final int HDR = 48;               // v5
// public static final int OFF2D = HDR, OFF3D = HDR + MAX2D * STRIDE2D, CAPACITY = OFF3D + MAX3D * STRIDE3D;
public static final class Frame {
  // ...旧字段...
  public int segmentId = 0, segmentStartFrame = 0;
  public boolean approxAnchorValid = false, dynamicMaskApplied = false;
  public int dynamicBoxesUsed = 0, dynamicMaskPx = 0, kltRejectedDynamic = 0;
  public float dynamicMaskMs = 0;
}
// 旧 process(gray, tsNs) 保持无 mask；新增：
public Frame process(byte[] gray, long tsNs, float[] boxesPacked) {
  if (boxesPacked == null || boxesPacked.length < 1 || boxesPacked[0] <= 0f) return process(gray, tsNs);
  int st = nativeProcessWithBoxes(handle, gray, tsNs, boxesPacked, out);
  return decode(st);
}
private static native int nativeProcessWithBoxes(long h, byte[] gray, long tsNs, float[] boxesPacked, float[] out);
```
`decode(st)` 即把旧 `process` 里 `System.arraycopy(out,...)` 部分抽出来，并读 `hdr[40..47]`。
`MonoSlamActivity` 里在调用 `eng.process(gray, tsNs)` 处改为按开关/检测框调用带框版本：
```java
float[] dyn = null;
if (mDynamicMaskEnabled && mYoloEnabled && !mReplayModeIsPureOld) {
  List<MonoYolo.Detection> dets = mLastBoxes;            // 异步 YOLO 最近结果
  long ageMs = SystemClock.elapsedRealtime() - mLastBoxesAtMs;
  if (dets != null && !dets.isEmpty() && ageMs <= 300 && mLastBoxesW > 0 && mLastBoxesH > 0) {
    dyn = packDynamicBoxes(dets, mLastBoxesW, mLastBoxesH, eng.getWidth(), eng.getHeight());
  }
}
f = (dyn != null) ? eng.process(gray, tsNs, dyn) : eng.process(gray, tsNs);
```
`packDynamicBoxes`：过滤 `labelEn`∈person/动物（或 provider==0 && COCO dynamic id）；坐标缩放 `x * dstW/srcW, y * dstH/srcH`（若 YOLO 图与引擎帧尺寸不同；当前分析流通常相同）；打包 `[count, x1,y1,x2,y2,score,providerClassId]`；建议 `cfg.dynamic_box_pad_px = 8`。**YOLO 未就绪/框为空/过期 → 传 null → 旧无 mask 路径**；绝不让 VO 等待 YOLO。
- UI 建议新增开关「动态物体屏蔽（YOLO person/animal）」+ 统计行显示 `dynamicBoxesUsed / kltRejectedDynamic / segmentId`；默认值由产品决定（host 证据不足以强烈建议默认 ON，见 §4）。
- 若 `mLastBoxesW/H` 与引擎帧尺寸一致（同一 640×480 分析流 / 同一 EuRoC 回放分辨率），无需缩放；仍建议保留缩放保护。

## 3. reset / segment 一致性（诊断，不是闭环）

问题：自动 reset 会**新世界 + 新任意尺度**；旧轨迹/稠密图跨段融合会错。API 1.2.0 提供：
- **每帧 `segment_id`、`segment_start_frame`**；`map3d[*].segment_id`；`resetAnchors()` 历史（每次自动 reset 一条）：
  `from_segment, to_segment, reset_frame, origin_frame, last_good_frame, gap_frames, R_old_new[9], t_old_new[3], approximate=true`。
- **近似跨 reset 锚点**：`T_old_new := (R_old_new,t_old_new)` 等于旧段 `last_good_frame` 时最后一次有效 `T_wc`；含义：把**新段当前世界原点（`origin_frame` 相机）**近似当作旧段 `last_good_frame` 相机（假设相机在 gap 内静止）。用于 `p_old ≈ R_old_new p_new + t_old_new`（新段相机坐标 → 旧段世界）。**仅诊断/粗略示意**，不是回环、不是重定位、不保证准确、**不用于精度评估/回填轨迹**。
- 为什么不可靠（host EuRoC 600 实测，`analysis_euroc600.json` / §4）：
  * gap（last_good→origin）实测 **5–25 帧**（0.25–1.25 s）；期间 GT 相机实际移动 **0.14–0.43 m**、旋转 **3.4–24.8°**（例：基线 reset1 origin=289 vs last_good=282，gap 7 帧，GT 运动 0.190 m / 15.8°；reset2 origin=326 vs 304，gap 22 帧，0.255 m / 7.3°）。锚点假设“相机不动”在这些 gap 下误差是分米级/十几度级。
  * 新段尺度独立：各段 Sim3 尺度（GT m / 世界 unit）实测 0.07–0.20，**new/old 比值 0.37–1.38**；刚性锚点不做尺度对齐 → 合并后点云距离会系统性缩放。
  * 一些 reset 时旧段只跟踪了几帧→旧段尺度都不可靠（anchor 里缺 old_scale）。
  * 结论：**跨 reset 不能用该锚点做“精度级”拼接**；它只能给 dense pipeline 一个“大致方向/位置”提示，并必须标注为近似。需要真正跨段一致性，应做重定位（描述子/PnP 对旧地图）或回环/位姿图（当前未实现）。
- **稠密/地图管线建议（v5）**：按 `segment_id` 分 submap；每段从首个 TRACKING 关键帧开始独立融合（TSDF/点云/占用）；`segment_id` 变化时 **flush 并开新 submap**；不要在段间共享体素/地图点；保存每个 keyframe 的 `(segment_id, segment_start_frame)`；若 UI 要连成一条轨迹，可把近似 `T_old_new` 仅作**显示用**并标注“近似、非闭环”，同时显示段边界。当前 Android 的 dense/keyframe 保存逻辑建议加 `segmentId` 字段并在切换时新建文件/目录；`resetAnchors()` 可存进会话 JSON 供诊断，不要当位姿真值。

## 4. Host 证据摘要（完整见 `../REPORT_ROBUSTNESS.md`）

- **EuRoC MH01 前 600 帧**（`monoVoPresetEuroc`，YOLOv8n-320 host，conf=0.25 person+animals，pad 8；`results_robust/`）：
  * 检测：person/animal boxes 210/600 帧（220 框；conf≥0.35: 129 帧/130 框）；`all_dynamic`（含 vehicles，误检 train）359 帧/436 框。Isaac P0 100 帧：**0 个动态类框**（只有 bench/suitcase 等静态类 → 过滤后无 mask）。
  * 有/无 mask（fair common-window 对比；`common_windows_euroc600.json`）：
    - **person25_pad8**：TRACKING 542/600（90.3%，基线 556/92.7%）；moving 帧跟踪率 84.2%（基线 88.3%）；resets 3（基线 2）；KLT 剔除共 1765 点（均值 8.4/被 mask 帧；平均 mask 24.4k px=6.8% 图像）。**移动段精度部分改善**：W1 31..212 ATE **8.8 mm**（基线 32.8 mm）、W8 56..192 **6.9 mm**（20.4 mm）、W5 4..221 8.8 mm（36.0 mm）、W3 4..282 35.2 mm（45.2 mm，coverage 0.89 vs 0.94）；但 W2 214..280 49.5 mm（39.2 mm）更差，且早期（frame25）多一次 reset/丢跟——**改善与“更早重初始化/新地图”混淆，不能全归因于 mask**。整段跨 reset Sim3 ATE 100.8 mm vs 146.9 mm、RPE1s 54.1 mm vs 84.1 mm（仅参考；跨 reset）。
    - **person35_pad8**（129 帧 mask）：TRACKING 555/600（92.5%）、moving 88.0%、resets 2 ——与基线几乎相同；但 W3 ATE 65.6 mm（基线 45.2）、W4 62.8 mm（41.8）、W1 62.5 mm（32.8）→ **保守阈值没有精度收益，略变差**；整段 RPE1s 86.3 mm（84.1）。
    - **all_dynamic25_pad8**（含车辆/误检 train）：TRACKING 505/600（84.2%）、moving 74.3%、resets 6、lost 25、init_restarts 21 → **明显伤跟踪**（mask 74.4k px=20.6% 图像，KLT 剔除 4118 点）；不应默认把车辆类/低置信误检当动态。
    - 静态段（GT 约 395..896 静止；600 帧内 395..599）所有变体跟踪率 ~98.5%，ATE 被静止主导，不能当移动精度。
  * **EuRoC MH01 全序列 3682 帧（182 s，person25_pad8）**：TRACKING 3600/3682（97.8%，基线 98.4%）、resets 4（基线 3）、moving 97.9%（基线 98.5%）；mask 571 帧、655 框、KLT 剔除 7090 点、mask 均值 27.4k px（7.6% 画面）/0.27 ms。**长移动段有实质收益**：整段 RPE1s **0.229 m/1.84° → 0.169 m/1.50°**、whole rotOA 27.6→16.4°；最长连续段 918..2775（1858 帧/92.8 s/54.9 m）ATE **0.670 m**（基线最长段 1083..2855 为 0.927 m）；**同窗公平对比** F5 1083..2775（1693 帧, 51.5 m）：基线 ATE 0.939→**0.611 m（−35%）**、terminal 0.610→**0.110 m**、rotOA 15.1→**4.7°**、RPE1s 0.175→**0.122 m**；F4 995..1081 88.6→**14.7 mm**；F3 666..993 67.7→**9.8 mm**；F1 45.2→35.2 mm；F7/F8 持平；F2 略差（4.8→5.7 mm）。**代价**：TRACKING −0.65 pp、resets +1、lost +16；长时无 BA 漂移仍巨大（0.6–0.7 m 级，远差于 VINS-Fusion 0.25 m）。更详细的表见 `../REPORT_ROBUSTNESS.md` §4。
  * **结论（诚实）**：动态 mask 接口已真实生效（会剔除特征/KLT/PnP/三角化）。**600 帧短序列不是稳定净收益**（person25 部分移动段/RPE 改善但覆盖−2.4 pp、多 1 次早期 reset 且与重初始化混淆；person35 无收益；含车辆误检伤跟踪）。**全序列 182 s 上 person/animal mask（conf≥0.25, pad 8）在长移动段/整段 RPE 上有实质收益（ATE −35%、RPE1s −26%），代价是小幅覆盖下降与 +1 reset**；这更接近 v5 的长时间使用场景。**建议 v5 作为可选开关，仅传高置信 person/animal（conf≥0.25；不要 vehicle 低置信误检）、pad 8、YOLO 异步过期即回退空框；默认 ON/OFF 由产品按场景决定（host 证据不足以对短序列作无条件默认 ON）。**
- **Isaac P0 100 帧**：YOLO 动态类 0 框 → 有/无 mask 完全相同（无真实动态可测）。**受控合成压力**（把 EuRoC 人物裁剪放大 2.2×≈22.6% 画面，横向移动 5 px/帧覆盖 Isaac 帧；oracle 框；`results_robust/isaac_dynstress*`）：无 mask 时 ATE 4.2 mm→**49.9 mm**（12× 退化，rotOA 4.43°，RPE1s 107 mm）、TRACKING 72/100；加 mask 后 ATE **31.5 mm**（−37%）、terminal 43.8→**17.4 mm**、rotOA 4.43→**2.32°**、RPE1s 107→64 mm；但 TRACKING 64/100（少 8 帧，init 36 vs 28）、仍差于干净 Isaac 4.2 mm（遮挡太大，mask 只缓解不能恢复）。**说明：真实动态物会显著伤 VO；mask 有效但仅缓解，且会牺牲覆盖**。此压力为合成、oracle 框、非真实 YOLO/非真实 Isaac 动态，必须如实标注。
- **reset 锚点**：见 §3；**仅诊断**。host 已写入 `results_robust/*/reset_anchors.json` 与 `analysis_euroc600.json` 的 `anchors`；600 帧基线 2 次锚点 gap 7/22 帧、GT motion 0.19 m/15.8° 与 0.25 m/7.3°、new/old scale 1.19/1.38。
- **未做/限制**：未做重定位/回环/BA（仍无，故跨 reset 只能近似诊断）；未在 Android 端实测动态框路径（由 android-build 集成后实测）；未跑全 EuRoC 的动态 mask（见 REPORT 是否补）；YOLO host 结果 conf/阈值/类别过滤依赖模型；合成压力非真实动态；anchor 不能用于精度。

## 5. 验证清单（android-build 集成后建议）

1. 编译：`mono_vo_engine.cpp` 用本仓库最新（API 1.2.0）；`grep monoVoVersion` 应含 1.2.0；`process(gray, ts)` 旧路径回归：Isaac/EuRoC 无框轨迹应与 v4.1/上游一致（host 已验证 600 帧 SHA 相同）。
2. `nativeProcessWithBoxes` 打包/解析正确：用一组已知框（如整幅图像 1 框）应看到 `dynamic_boxes_used=1`、`klt_rejected_dynamic>0`、features 不在框内。
3. `segment_id`：自动 reset 帧开始新段；dense 保存按段分目录；`resetAnchors()` 仅日志/诊断，不进定位评估。
4. 实时：`dynamic_mask_ms` 应 <1 ms（host 均值 0.28 ms）；YOLO 不阻塞；空框回退旧路径。
5. 实测指标对比：有/无 mask 的 TRACKING 帧数、moving tracking、resets、ATE/RPE（与 host 类似指标）；不要只看 ATE 不看覆盖。

---
相关文件：`include/mono_vo_engine.h`、`src/mono_vo_engine.cpp`、`REPORT_ROBUSTNESS.md`、`results_robust/`、`scripts/run_dynamic_euroc600.sh`、`scripts/compare_common_windows.py`、`scripts/analyze_dynamic_and_anchors.py`、`scripts/make_isaac_dynamic_stress.py`、`scripts/run_isaac_dynamic_stress.sh`、`scripts/gen_dynamic_boxes.py`。
