# 寻径 Android 原生壳｜`xunjing/android` v0.1.0

> **状态（2026-12-27）：已实际完成构建与验证。** 本目录是最小 Android 工程（Java 薄壳 + JNI + C++17 `libxunjing_slam.so`），用于先打通「Android 工具链 → NDK/C++ → JNI → release APK」全链路。**它不是完整 SLAM App**：只有 `nativeInfo()` 等构建元数据接口，尚未接入任何 SLAM 算法、相机、IMU、建图或定位功能（`slamCoreAvailable()` 明确返回 `false`）。

## 1. 最终产物

| 产物 | 大小 | SHA-256 |
|---|---:|---|
| [`artifacts/xunjing-slam-0.1.0-release.apk`](artifacts/xunjing-slam-0.1.0-release.apk) | 245,666 B | `70127cdd96f64dd154ef07eed2ed859b0447c2b38f2afb5e82e70f335de6e17e` |
| [`artifacts/libxunjing_slam.so`](artifacts/libxunjing_slam.so)（从该 APK 内原样提取，arm64-v8a release） | 213,904 B | `5ef76b2328ed106706e9bbb1bd4ab605c80333db6ca5ff7d054115f906c179c4` |

哈希同时记录在 [`artifacts/SHA256SUMS.txt`](artifacts/SHA256SUMS.txt)，机读构建事实见 [`artifacts/BUILD_INFO.json`](artifacts/BUILD_INFO.json)，57 项逐条校验结果见 [`artifacts/verification.json`](artifacts/verification.json)（完整验证输出 [`build-logs/verify-release.log`](build-logs/verify-release.log)）。

- APK：`applicationId com.xunjing.slam`，`versionName 0.1.0`（`versionCode 1`），`minSdk 26`，`targetSdk 35`，`compileSdk 35`。
- 启动入口：`com.xunjing.slam.MainActivity`（单 Activity、无 AndroidX/Compose 依赖，仅平台 View）。
- 原生库：APK 内仅 `lib/arm64-v8a/libxunjing_slam.so` 一个 ABI；**未压缩存储、16 KB 页对齐**（`zipalign -c -P 16` 通过，`extractNativeLibs=false`）。
- 签名：APK Signature Scheme **v2 + v3** 验证通过（v1/v3.1/v4 未使用；minSdk 26 无 v1 需求）。证书 `CN=Xunjing Dev, OU=Android, O=Xunjing Project, L=Local, ST=Local, C=CN`，证书 SHA-256 `6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707`。
- **签名密钥是本地开发用自签名密钥**（`.toolchains/keys/xunjing-release.jks`，别名 `xunjing`，口令 `<local-password>`，仅用于内测/验证），**不可用于正式发布**；正式发布请通过 `keystore.properties` 换成受管密钥。

## 2. 已实现 / 未实现（如实声明）

| 项 | 状态 |
|---|---|
| Java 单 Activity 薄壳，展示应用版本、设备 ABI/API、`nativeInfo()` 原始返回与范围声明 | ✅ 已实现 |
| `NativeBridge` 三个 `native` 方法 + 静态 JNI 注册（`Java_com_xunjing_slam_NativeBridge_*`） | ✅ 已实现 |
| C++17 库 `libxunjing_slam.so`：编译期 ABI、版本、目标 API、C++ 标准、构建类型、JNI 版本、`slamCore=not-integrated` | ✅ 已实现 |
| arm64-v8a **release** `.so`、release APK 实际构建、签名与产物校验 | ✅ 已实际完成（见 §5） |
| 纯 C++ 主机单测（14/14）与真实 JVM→JNI→C++ 主机冒烟（9/9） | ✅ 已实际完成（x86_64 Linux 测试构建，见 §6） |
| 在 arm64 真机/模拟器上安装、启动、截图、采集 Android 运行时 `nativeInfo()` 输出 | ❌ **未做**：`adb devices` 为空，未安装/启动模拟器；无 arm64 运行环境 |
| SLAM core（双目+IMU、估计器、地图、定位）接入与 JNI 算法接口 | ❌ 未做，`slamCoreAvailable()==false`；库名是给后续集成预留 |
| 相机/IMU 权限、相机预览、离线存储、网络同步、业务页面 | ❌ 未做 |
| 生产级签名、上架、R8/混淆 | ❌ 未做（`minifyEnabled false`，仅 dev 签名） |

> **未在设备上运行，是本任务唯一实质性缺口。** 所有关于 arm64 行为/输出的结论均来自：编译期宏与 CMake/Gradle 构建参数、ELF/符号/字符串静态校验、以及同一份 C++/JNI 源码在主机 x86_64 Linux 上的真实执行。请不要把本 APK 当作已完成真机验收的 SLAM 应用。

## 3. 工程结构

```
xunjing/android/
├── settings.gradle / build.gradle / gradle.properties
├── gradlew / gradlew.bat / gradle/wrapper/        # Gradle 8.7 wrapper（已实测可下载并运行）
├── keystore.properties.example                    # 正式签名配置模板（真实配置被 git 忽略）
├── app/
│   ├── build.gradle                               # AGP 8.6.1，Java 17，NDK 26.2.11394342，仅 arm64-v8a
│   └── src/main/
│       ├── AndroidManifest.xml                    # 单 launcher Activity；零权限
│       ├── java/com/xunjing/slam/
│       │   ├── MainActivity.java                  # 程序化 UI，展示 nativeInfo() 与范围声明
│       │   └── NativeBridge.java                  # System.loadLibrary("xunjing_slam") + 3 个 native 方法
│       ├── res/                                   # 应用名「寻径 SLAM」、主题、配色、自适应图标
│       └── cpp/
│           ├── CMakeLists.txt                     # C++17；-O2/-fno-exceptions/-fno-rtti；隐藏非 JNI 符号
│           ├── include/xunjing/slam/native_info.h # 平台无关 C++ API
│           ├── src/native_info.cpp                # 元数据实现（无 iostream/locale）
│           ├── src/jni_bridge.cpp                 # JNI 胶水
│           └── tests/host_native_info_test.cpp    # 主机单测（C++17，无 Android 依赖）
├── tests/host-jni/HostJniSmoke.java               # 主机真实 JVM→JNI 冒烟
├── scripts/
│   ├── build-release.ps1                          # 一键本地 release 构建（封装 env + Gradle）
│   ├── create-dev-keystore.ps1                    # 重建 dev-only 自签名密钥
│   ├── verify-release.py                          # 57 项校验 + 复制/提取产物 + 写 SHA256/BUILD_INFO
│   ├── host-native-test.sh                        # WSL g++ 主机单测
│   └── host-jni-smoke.sh                          # WSL + Linux JDK 主机 JNI 冒烟
├── artifacts/                                     # 最终交付（APK、.so、SHA256SUMS、BUILD_INFO、verification）
├── build-logs/                                    # 实际构建与验证日志（见 §7）
├── BUILD_LOG.md                                   # 按时间顺序的命令 / 结果 / 失败与修复
└── README.md
```

> `.toolchains/`（位于工作区根 `D:\视觉仓储\.toolchains`）是本地工具链，不在交付源码内；`local.properties`、`keystore.properties`、`build/`、`.cxx/` 等已由 `.gitignore` 排除。

## 4. JNI 接口与 `nativeInfo()`

`NativeBridge`（`com.xunjing.slam.NativeBridge`）：

| Java 方法 | C++ 实现 | 返回值 |
|---|---|---|
| `static native String nativeInfo()` | `jni_bridge.cpp` → `xunjing::slam::nativeInfo()` | 一行构建元数据 |
| `static native int nativeTargetApi()` | → `targetApiLevel()` | 编译期目标 API（arm64 构建为 `26`；主机测试为 `0`） |
| `static native boolean slamCoreAvailable()` | → `slamCoreAvailable()` | **恒为 `false`**（当前未接入 SLAM core） |

`nativeInfo()` 格式：

```
xunjing_slam <version> | abi=<abi> | api=<targetApi> | cxx=<__cplusplus> | build=<buildType> | jni=<jniVersion> | slamCore=<integrated|not-integrated>
```

- **实际采集到的主机真实 JVM 输出**（x86_64 Linux 测试构建，非交付 APK 的运行结果）：
  `xunjing_slam 0.1.0 | abi=host-x86_64 | api=0 | cxx=201703 | build=host-jni | jni=1 | slamCore=not-integrated`
  （日志：[`build-logs/host-jni-smoke.log`](build-logs/host-jni-smoke.log)）
- **arm64 交付 `.so` 的期望输出（按编译期宏推导，未在真机采集）**：
  `xunjing_slam 0.1.0 | abi=arm64-v8a | api=26 | cxx=201703 | build=release | jni=1 | slamCore=not-integrated`
  依据：`native-compile-flags.txt` 中 `DEFINES = -DXUNJING_BUILD_TYPE=\"release\" -DXUNJING_VERSION=\"0.1.0\"`、`ANDROID_ABI=arm64-v8a`、`ANDROID_PLATFORM=android-26`、`-std=c++17`；以及 ELF 为 AArch64、`.so` 内字符串与 3 个 JNI 导出符号校验通过。

真机返回字符串尚未采集；若后续拿到 arm64 设备，安装后即可在界面上直接看到并截图/`adb logcat` 取证。

## 5. 构建环境与复现

### 5.1 本次实际使用的工具链（均已下载/安装并校验）

| 组件 | 版本 / 路径 | 说明 |
|---|---|---|
| JDK（构建 JVM） | Temurin **21.0.12.1** LTS，`C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot` | `JAVA_HOME` 已设置；AGP 8.6 + Gradle 8.7 实测可用 |
| Android SDK | `D:\视觉仓储\.toolchains\sdk` | `platforms;android-35`（rev 2）、`build-tools;35.0.1`、`cmake;3.22.1`；`sdkmanager --licenses` 已接受 |
| NDK | `D:\视觉仓储\.toolchains\sdk\ndk\26.2.11394342` | 下载官方 `android-ndk-r26c-windows.zip`（660,158,794 B，SHA-1 `f8c8aa…13ee7` 与 Google 仓库清单一致）；解压后 `source.properties` 的 `Pkg.Revision=26.2.11394342`，clang **17.0.2**；故 Gradle 中 `ndkVersion '26.2.11394342'` |
| Gradle | `D:\视觉仓储\.toolchains\extract-gradle\gradle-8.7` | 官方 `gradle-8.7-bin.zip`，SHA-256 `544c35d6…9b961d` 校验通过；`gradlew.bat --version` 也已实测成功（日志 `gradle-wrapper-version.log`） |
| AGP | 8.6.1（Google Maven） | 依赖缓存于 `.toolchains/gradle-home`（`GRADLE_USER_HOME`） |
| 主机编译/测试 | WSL2 `Codex-Calib-Noetic-20261109`（Ubuntu 20.04，g++ 9.4.0）+ Linux Temurin JDK 21.0.13.1 | 仅用于主机单测/JNI 冒烟；不是 APK 构建依赖 |
| 原有 SDK | `C:\Users\Admin\AppData\Local\Android\Sdk` | 最初只有 build-tools（35.0.1/36.0.0）与 platform-tools，无 platform/NDK/Gradle；未改动它（`adb devices` 为空） |

完整下载文件大小/SHA-256/SHA-1 见 `.toolchains/logs/toolchain-manifest.txt`；下载日志 `.toolchains/logs/download.log`、`.toolchains/logs/fetch-linux-jdk.log`。

### 5.2 一键构建（推荐）

```powershell
$env:JAVA_HOME = 'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot'
powershell -ExecutionPolicy Bypass -File 'D:\视觉仓储\xunjing\android\scripts\build-release.ps1'
```

脚本会：设置 `ANDROID_HOME`/`ANDROID_SDK_ROOT`/`GRADLE_USER_HOME` → 调用 `.toolchains` 里的 Gradle 8.7（不存在则用 `gradlew.bat`）执行 `:app:assembleRelease` → 写完整日志到 `build-logs/gradle-assemble-release.log` → 打印 APK 路径、大小、SHA-256。

### 5.3 手动构建（本次实际执行的等价命令）

```powershell
$env:ANDROID_HOME      = 'D:\视觉仓储\.toolchains\sdk'
$env:ANDROID_SDK_ROOT  = $env:ANDROID_HOME
$env:GRADLE_USER_HOME  = 'D:\视觉仓储\.toolchains\gradle-home'
Set-Location 'D:\视觉仓储\xunjing\android'

# 可复现的从零构建（本次最终产物即由该命令生成）
& 'D:\视觉仓储\.toolchains\extract-gradle\gradle-8.7\bin\gradle.bat' --no-daemon --console=plain clean :app:assembleRelease
# 或使用 wrapper（已验证可下载 Gradle 8.7 并运行）：
# .\gradlew.bat --no-daemon --console=plain clean :app:assembleRelease
```

产物位于 `app/build/outputs/apk/release/app-release.apk`；随后运行校验/打包脚本：

```powershell
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' `
    'D:\视觉仓储\xunjing\android\scripts\verify-release.py'
```

说明：

- 工作区路径含中文，AGP 默认会拒绝并报 *“Your project path contains non-ASCII characters”*；`gradle.properties` 已设 `android.overridePathCheck=true`（实验开关）后实测构建/签名/校验全部通过。AAPT2 日志会有一条非致命 warning *“Failed to stat file …android.jar: No such file or directory”*（AAPT2 daemon 对中文路径的提示，资源链接仍成功，APK 校验通过）；如希望日志完全干净，可在纯 ASCII 路径（如 `subst` 映射盘）下构建。
- 签名：`app/build.gradle` 依次读取 `keystore.properties` → 环境变量 `XUNJING_KEYSTORE`/`XUNJING_STORE_PASSWORD`/`XUNJING_KEY_ALIAS`/`XUNJING_KEY_PASSWORD` → 本地 dev 密钥（`.toolchains/keys/xunjing-release.jks`）。`keystore.properties.example` 是模板；`keystore.properties` 被 git 忽略。可用 `scripts/create-dev-keystore.ps1` 重建 dev 密钥（勿用于正式包）。
- SDK 路径同时写入本地 `local.properties`（使用 `\u` 转义避免 Java Properties 编码问题；该文件被 git 忽略；换机器时按实际路径修改或仅依赖 `ANDROID_HOME`）。
- 本次未运行 `lint`/`test` Gradle 任务（无 Android 设备；Java 单元测试非本里程碑范围）；`lint.checkReleaseBuilds=false`，`assembleRelease` 不依赖 lint。

## 6. 验证与证据（全部为实际执行结果）

### 6.1 自动校验：57/57 通过

`verify-release.py` 输出 `== SUMMARY: 57 checks, 57 passed, 0 failed ==`（[`build-logs/verify-release.log`](build-logs/verify-release.log)）。要点：

| 检查 | 实际结果 | 日志 |
|---|---|---|
| APK ZIP | CRC 正常；恰含 `lib/arm64-v8a/libxunjing_slam.so`；该 `.so` 为 **STORED** 未压缩；大小与提取文件一致 | `verify-release.log` |
| `apksigner verify --verbose --print-certs` | 退出 0；**v2=true、v3=true**；v1/v3.1/v4=false；1 个签名者，证书 DN/指纹见上 | [`verify-apksigner.txt`](build-logs/verify-apksigner.txt) |
| `zipalign -c -P 16 -v 4` | 退出 0；`16384 lib/arm64-v8a/libxunjing_slam.so (OK)`；无 BAD 项 | [`verify-zipalign.txt`](build-logs/verify-zipalign.txt) |
| `aapt2 dump badging` | `package: name='com.xunjing.slam' versionCode='1' versionName='0.1.0'`；minSdk 26、targetSdk 35；`native-code: 'arm64-v8a'`；label `寻径 SLAM`；launchable activity `com.xunjing.slam.MainActivity` | [`verify-aapt2-badging.txt`](build-logs/verify-aapt2-badging.txt) |
| `apkanalyzer manifest print` | package/version/sdk 一致；`android:extractNativeLibs="false"`；`MainActivity` 为 exported launcher；无权限声明 | [`verify-manifest.txt`](build-logs/verify-manifest.txt) |
| `apkanalyzer dex packages --defined-only` | 含 `com.xunjing.slam.MainActivity`、`com.xunjing.slam.NativeBridge`；3 个 native 方法与 `NativeBridge.<clinit>()` 均在 DEX | [`verify-dex-packages.txt`](build-logs/verify-dex-packages.txt) |
| ELF 头/段 | **ELF64 little-endian、ET_DYN、EM_AARCH64**；3 个 `PT_LOAD` 的 `p_align` 均为 `0x4000`（16 KB 页兼容）；RX+RW 段，无 W+X；`GNU_STACK` 非可执行 | [`verify-elf-headers.txt`](build-logs/verify-elf-headers.txt) |
| 导出符号 | 仅 3 个：`Java_com_xunjing_slam_NativeBridge_nativeInfo` / `_nativeTargetApi` / `_slamCoreAvailable`；无 libc++ 符号导出 | [`verify-exported-symbols.txt`](build-logs/verify-exported-symbols.txt) |
| 依赖/符号表 | SONAME `libxunjing_slam.so`；NEEDED 仅 `libm.so`、`libdl.so`、`libc.so`；无 `.symtab`、无 `.debug*`（已 strip）；静态 libc++ 被 `--exclude-libs,ALL` 隐藏 | [`verify-elf-sections.txt`](build-logs/verify-elf-sections.txt)、`verify-elf-headers.txt` |
| 元数据字符串 | `.so` 内含 `xunjing_slam `、`0.1.0`、`abi=`、`cxx=`、`slamCore=`、`not-integrated` | `verify-elf-*` / 脚本断言 |

### 6.2 主机真实执行测试

| 测试 | 命令 | 结果 | 日志 |
|---|---|---|---|
| 纯 C++ `nativeInfo` 单测 | WSL `bash scripts/host-native-test.sh`（g++ 9.4.0，`-std=c++17 -Wall -Wextra -Wpedantic -Werror`） | **14/14 PASS**；`HOST_NATIVE_INFO_TESTS_PASSED=14 FAILED=0` | [`host-native-info-test.log`](build-logs/host-native-info-test.log) |
| 真实 JVM→JNI→C++ 冒烟 | WSL `bash scripts/host-jni-smoke.sh /tmp/xunjing-linux-jdk`（Linux Temurin 21.0.13.1 + 同一份 `NativeBridge.java`/`jni_bridge.cpp`/`native_info.cpp`，主机 x86_64 构建） | **9/9 PASS**；`HOST_JNI_SMOKE_PASSED=9 FAILED=0`；输出 `... abi=host-x86_64 | api=0 | cxx=201703 | build=host-jni | jni=1 | slamCore=not-integrated` | [`host-jni-smoke.log`](build-logs/host-jni-smoke.log) |

> 主机 JNI 测试只证明 Java native 声明、JNI 符号名、`JNIEnv` 调用与 C++ 返回逻辑相互匹配；**不等于** arm64 真机运行验证（ABI、Android API、APK 加载路径在真机上未实测）。Linux JDK 仅作测试宿主，不进入 APK/交付依赖（位于 `.toolchains/downloads/OpenJDK21U-jdk_x64_linux_hotspot_21.0.13.1_2.tar.gz`，解压于 WSL `/tmp/xunjing-linux-jdk`）。

### 6.3 未做的验证

- **未在真机/模拟器安装运行**：`adb devices` 为空；未安装 emulator 或系统镜像。因此没有「点击按钮后 nativeInfo() 在 Android 上显示成功」的截图/logcat。
- 未做 Android instrumentation test、UI 自动化、低端机兼容性、性能/启动耗时测试。
- 未做生产签名/上架/防篡改/安全加固。

## 7. 日志索引（`build-logs/`）

| 文件 | 内容 |
|---|---|
| `gradle-clean-assemble-release.log` | **最终一次从零构建**（`clean :app:assembleRelease`，45 tasks / 43 executed，BUILD SUCCESSFUL） |
| `gradle-assemble-release.log` | 优化后增量构建成功记录（`build-release.ps1` 同款命令；最终一次运行） |
| `gradle-wrapper.log` | 生成 wrapper 成功；`gradle-wrapper-version.log` 为 wrapper 下载/运行验证 |
| `native-compile-flags.txt` | 从 `app/.cxx/.../build.ninja` 与 `CMakeCache.txt` 提取的 `DEFINES`/`FLAGS`/`LINK_FLAGS`、`ANDROID_ABI`/`ANDROID_PLATFORM`/`CMAKE_BUILD_TYPE` |
| `host-native-info-test.log` / `host-jni-smoke.log` | 主机单测 14/14、主机 JNI 冒烟 9/9 原始输出 |
| `verify-*.txt` / `verify-release.log` | apksigner、zipalign、aapt2、manifest、DEX、ELF 头/段/符号表/导出符号、57 项汇总 |
| `BUILD_LOG.md`（上一级） | 时间顺序记录：下载/安装/构建/失败/修复/最终哈希 |

## 8. 已知边界与后续建议

1. **接入 SLAM core（后续任务）**：将 C++ 核心（例如 `xunjing/slam-research/stereo-inertial-iekf` 的算法/库）纳入 `app/src/main/cpp/CMakeLists.txt` 的 `xunjing_slam` 目标（或 `target_link_libraries` 链接静态库）；在 `jni_bridge.cpp` + `NativeBridge.java` 增加如 `startSession/stopSession/...` 的 JNI 接口；将 `slamCoreAvailable()` 改为真实能力判断并提升 `kJniVersion`/版本号。当前库只含元数据，不要误当作 SLAM 引擎。
2. **真机验收**：准备 arm64-v8a Android 8.0+ 设备（`adb install -r artifacts/xunjing-slam-0.1.0-release.apk` → `adb shell am start -n com.xunjing.slam/.MainActivity`），检查界面 `JNI 库已加载，nativeInfo() 调用成功`、`nativeInfo()` 字符串与 `SLAM core 未接入（仅 nativeInfo）`，并保留截图/logcat。若要在非 arm64 模拟器上调试，需要临时加 `x86_64` ABI 或另建 debug 变体。
3. **正式发布**：替换 dev 签名密钥（`keystore.properties` 或环境变量），再启用 R8/资源收缩与安全审计；本交付的 dev 签名证书/口令仅为内测示例。
4. **APK 重编哈希**：本次 clean 重编后 `.so` 的 SHA-256 与首次完整构建完全一致（`5ef76b…`），APK 大小一致但 SHA-256 随重编变化（`f81b34…` → `70127cdd…`）；最终交付以 `artifacts/SHA256SUMS.txt` 与 `BUILD_INFO.json` 为准。

## 9. 关键命令速查

```powershell
# 构建 + 校验（PowerShell）
$env:JAVA_HOME = 'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot'
powershell -ExecutionPolicy Bypass -File 'D:\视觉仓储\xunjing\android\scripts\build-release.ps1'
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' `
  'D:\视觉仓储\xunjing\android\scripts\verify-release.py'

# 主机测试（WSL）
wsl.exe -d Codex-Calib-Noetic-20261109 --cd 'D:\视觉仓储\xunjing\android' -e bash scripts/host-native-test.sh
wsl.exe -d Codex-Calib-Noetic-20261109 --cd 'D:\视觉仓储\xunjing\android' -e bash scripts/host-jni-smoke.sh /tmp/xunjing-linux-jdk
```
