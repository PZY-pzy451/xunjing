# XMSH v1 — 紧凑稠密网格二进制格式（Android GLES 推荐）

`dense.xmesh` 是给 Android GLES 直接加载的紧凑二进制网格（positions + quantized normals + RGBA vertex colors + uint32 indices）。全文件 **little-endian**；无外部依赖；一次读入 `byte[]` / `ByteBuffer` 后可直接解析或映射成 VBO 数据。全部顶点坐标为 **VO world relative_unit（非米制）**。

文件大小：`index_offset + triangle_count * 12` 字节（含 64 字节头与可能的对齐 padding）。

## 1. 文件头（64 字节固定）

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0 | char[4] | magic | `"XMSH"` = `58 4D 53 48` |
| 4 | uint32 | version | `1` |
| 8 | uint32 | header_bytes | `64` |
| 12 | uint32 | vertex_count (V) | 顶点数 |
| 16 | uint32 | triangle_count (T) | 三角形数 |
| 20 | float32[3] | bounds_min | 顶点 AABB min (x,y,z) |
| 32 | float32[3] | bounds_max | 顶点 AABB max (x,y,z) |
| 44 | uint32 | pos_offset | 恒为 64 |
| 48 | uint32 | normal_offset | `64 + V*12` |
| 52 | uint32 | color_offset | `align4(normal_offset + V*3)`（4 字节对齐） |
| 56 | uint32 | index_offset | `color_offset + V*4` |
| 60 | uint32 | flags | `0xF`：bit0 float32 positions, bit1 int8 normals, bit2 RGBA8 colors, bit3 uint32 indices |

## 2. 数据数组（按 offset 顺序）

### positions — `float32[V][3]`，`pos_offset`
`x, y, z` 直接为世界坐标（与 PLY/OBJ 相同），little-endian float32；总共 `V*12` 字节。

### normals — `int8[V][3]`，`normal_offset`
量化单位法向：`int8 = clamp(round(n * 127), -127, 127)`；解码 `n ≈ int8 / 127.0`（长度约 1）。三角形绕序与法向一致、朝外（TSDF 梯度方向）；可背面剔除或双面渲染。总共 `V*3` 字节，后面零填充到 `color_offset`（4 字节对齐）。

### colors — `uint8[V][4]`，`color_offset`
`R, G, B, A`（sRGB 0..255，A=255）。EuRoC cam0 为灰度图，所以本真实资产的 `R=G=B`；RGB 管线支持彩色图。总计 `V*4` 字节。

### indices — `uint32[T*3]`，`index_offset`
每个三角形 3 个 0-based 顶点索引（uint32 little-endian），绕序为逆时针（法向侧看）。可能为 0..V-1；若你的 GLES 设备不支持 `GL_UNSIGNED_INT` 索引，请先检查 `OES_element_index_uint`；支持则直接 `glDrawElements(GL_TRIANGLES, T*3, GL_UNSIGNED_INT, ...)`。本资产 V/T 通常为几万级，V 超过 65535 时不能用 `GL_UNSIGNED_SHORT`（除非重映射/拆分）。总计 `T*12` 字节。

## 3. Java / Android 解析示例

```java
byte[] bytes = readAsset("mono/dense/dense.xmesh"); // e.g. assets or dense_maps/<id>/
ByteBuffer b = ByteBuffer.wrap(bytes).order(ByteOrder.LITTLE_ENDIAN);
byte[] magic = new byte[4]; b.get(magic); // "XMSH"
int version = b.getInt(); int headerBytes = b.getInt();
int V = b.getInt(); int T = b.getInt();
float[] bmin = {b.getFloat(), b.getFloat(), b.getFloat()};
float[] bmax = {b.getFloat(), b.getFloat(), b.getFloat()};
int posOff = b.getInt(), nrmOff = b.getInt(), colOff = b.getInt(), idxOff = b.getInt(), flags = b.getInt();
// read arrays via absolute offsets (after b.position(posOff) etc.) or duplicate slices.
// positions: FloatBuffer fb = b.duplicate().position(posOff).slice().order(LITTLE_ENDIAN).asFloatBuffer();
// normals:   ByteBuffer nb = b.duplicate().position(nrmOff).slice(); // signed bytes / 127f
// colors:    ByteBuffer cb = b.duplicate().position(colOff).slice(); // RGBA8; GL_UNSIGNED_BYTE normalized
// indices:   IntBuffer ib = ...position(idxOff).slice().order(LITTLE_ENDIAN).asIntBuffer();
```
GLES：positions 直接 `GL_FLOAT` VBO；normals 可 `GL_BYTE` normalized（或 CPU 解成 float）；colors `GL_UNSIGNED_BYTE` normalized；indices `GL_UNSIGNED_INT`。绘制调用：`glDrawElements(GL_TRIANGLES, T*3, GL_UNSIGNED_INT, 0)`。光照建议：`ambient 0.30 + 0.70*abs(dot(N, L))`，`L = normalize(camPos - worldPos)`（双面光，避免法向/绕序导致黑面）。

## 4. 伴随格式

- `dense_mesh.ply`：`binary_little_endian 1.0`；`element vertex V`，属性 `float x y z, float nx ny nz, uchar red green blue`；`element face T`，`property list uchar int vertex_indices`（每面 3 项，int32 0-based）。PLY 颜色/法向都是直接可读的 float/uchar。
- `dense_points.ply`：`binary_little_endian 1.0`；`element vertex V`，属性 `float x y z, uchar red green blue`；无面。点云与 mesh 顶点同源（每个 mesh 顶点一个点），便于点云/实体模式切换。
- `dense_mesh.obj`：`v x y z`、`vn nx ny nz`、`f a//a b//b c//c`（1-based）；不含顶点色（OBJ 颜色不通用；需要颜色用 PLY/xmesh）。
- `dense_meta.json`：`counts.vertices/triangles/point_cloud_points`、`bounds_min/max`、`xmesh` 各 offset、`files_detail`（size + sha256）、`verification`、`depth_alignment`、限制说明。**以 `dense_meta.json` 的 `xmesh` 字段为机器可读权威；本文件为布局说明。**
- `SHA256SUMS.txt`：所有交付文件（含 meta）SHA256。

## 5. 约束与诚实说明

- V/T 以 `dense_meta.json` 为准（当前真实 EuRoC 资产见 meta；目标数万三角/数万点）；文件头 bounds 与 positions min/max 一致（finalize 已用 numpy 核验）。
- 坐标为 VO 相对尺度（单目任意单位），**不是米**；无重力/米制真值；不要用于测量/导航安全。
- 法向为 int8 量化（误差 ≤ 1/127 ≈ 0.008/轴）；如需要全精度法向用 `dense_mesh.ply` 的 float32 normals。
- 本资产来自 EuRoC 灰度帧，颜色 R=G=B；不是伪彩/深度着色。
- 本格式不包含 UV/纹理/材质/骨骼；静态三角形网格。
- 若修改本格式需升 `version`；Android 端请校验 magic/version/header_bytes 后按 offset 解析。
