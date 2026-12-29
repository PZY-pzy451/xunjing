# BUILD_LOG｜xunjing/android v0.1.0（2026-12-27，Asia/Shanghai）

本文件按时间顺序记录**实际执行的命令、结果、失败与修复**。最终交付哈希以
[`artifacts/SHA256SUMS.txt`](artifacts/SHA256SUMS.txt) 为准。未在真机/模拟器运行（见 §7）。

## 0. 结论摘要

- ✅ 工具链从零补齐：Android command-line tools 12.0、platform 35、build-tools 35.0.1、CMake 3.22.1、NDK r26c（`26.2.11394342`）、Gradle 8.7（另验证 wrapper）。
- ✅ 实际构建出 **arm64-v8a release `libxunjing_slam.so`**（213,904 B）与 **已签名 release APK**（245,666 B）；`clean :app:assembleRelease` 从零构建 **BUILD SUCCESSFUL**（45 tasks / 43 executed，12.9 s wall）。
- ✅ 自动校验 **57/57 PASS**（apksigner v2/v3、zipalign 16 KB 页对齐、aapt2 badging、manifest、DEX、ELF AArch64、仅 3 个 JNI 导出符号、strip、元数据字符串、主机测试结果摘要等）。
- ✅ 主机真实执行：C++ `nativeInfo` 单测 **14/14 PASS**；真实 JVM→JNI→C++ 冒烟 **9/9 PASS**（x86_64 Linux 测试构建）。
- ❌ **未在 arm64 真机/模拟器上安装运行**（`adb devices` 为空，未装 emulator/system image）；无 Android 运行时 `nativeInfo()` 采集。
- ❌ SLAM core 未接入（`slamCoreAvailable()==false`）；本库仅 `nativeInfo` 元数据接口 + JNI/构建链路验证。

最终产物（绝对路径）：

| 文件 | 字节 | SHA-256 |
|---|---:|---|
| `D:\视觉仓储\xunjing\android\artifacts\xunjing-slam-0.1.0-release.apk` | 245,666 | `70127cdd96f64dd154ef07eed2ed859b0447c2b38f2afb5e82e70f335de6e17e` |
| `D:\视觉仓储\xunjing\android\artifacts\libxunjing_slam.so` | 213,904 | `5ef76b2328ed106706e9bbb1bd4ab605c80333db6ca5ff7d054115f906c179c4` |

签名证书（dev-only）：`CN=Xunjing Dev, OU=Android, O=Xunjing Project, L=Local, ST=Local, C=CN`，
SHA-256 `6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707`。

## 1. 初始环境（22:18 左右检查）

| 检查 | 实际结果 |
|---|---|
| 工作区 | `D:\视觉仓储`；`xunjing/` 仅有 algorithm-core、calibration、slam-research，无 android 目录 |
| JDK | Temurin `21.0.12.1` LTS，`JAVA_HOME=C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\`，`javac 21.0.12.1` |
| 原有 Android SDK | `C:\Users\Admin\AppData\Local\Android\Sdk` 仅有 `build-tools`（35.0.1、36.0.0）与 `platform-tools`；**无 platform、无 NDK、无 cmdline-tools、无 cmake** |
| Gradle | `Get-Command gradle` 无；`~/.gradle` 无 wrapper 分布（仅有旧缓存 AGP 7.4.2），无 `gradlew` |
| CMake / make / unzip / 7z | 无（`tar.exe` 可用，可解 zip） |
| 网络 | Google/Gradle HEAD 均可访问（cmdline-tools 153 MB、Gradle 134 MB、NDK 660 MB 均 200） |
| WSL | 默认 `docker-desktop` 无 bash；显式 `-d Codex-Calib-Noetic-20261109` 有 g++ 9.4.0，可访问 `/mnt/d/视觉仓储` |
| 设备 | `adb devices` 无设备（沿用原有 platform-tools；`ANDROID_USER_HOME` 指到 `.toolchains/android-home`） |
| 磁盘 | C: 34.4 GB 空闲；D: 111.6 GB 空闲 |

## 2. 工具链下载与安装（22:19–22:21）

下载脚本：`.toolchains/scripts/fetch_toolchains.py`（urllib，3 线程，断点续传，写入 `.toolchains/downloads` + `.toolchains/logs/download.log`）。

实际命令（PowerShell）：

```powershell
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' `
  '.toolchains\scripts\fetch_toolchains.py'
```

结果日志：

| 文件 | 字节 | 校验 |
|---|---:|---|
| `commandlinetools-win-11076708_latest.zip` | 153,583,359 | SHA-256 `4d6931209eebb1bfb7c7e8b240a6a3cb3ab24479ea294f3539429574b1eec862`；SHA-1 `3d2917302740f476999a091bc5558837c7a863c5` |
| `gradle-8.7-bin.zip` | 134,184,980 | SHA-256 `544c35d6bd849ae8a5ed0bcea39ba677dc40f49df7d1835561582da2009b961d`，与官方 `.sha256` 一致 |
| `android-ndk-r26c-windows.zip` | 660,158,794 | SHA-1 `f8c8aa6135241954461b2e3629cada4722e13ee7`，与 `repository2-1.xml` 中 windows 归档一致；SHA-256 `67d0c7e4ba853e9168584e8640a562af431dcf086c08efef3ec23ee827139303` |

> 注：`repository2-3.xml` 的 checksum 类型为 SHA-1（不是 SHA-256）；`fetch_toolchains.py` 打印 expected=None 对 NDK/cmdline-tools 不做错误比对，另用 SHA-1 对照官方清单人工/脚本复核（见 `.toolchains/logs/toolchain-manifest.txt`）。`commandlinetools-win-11076708_latest.zip` 不受当时最新 repo 归档哈希覆盖，但被 sdkmanager 12.0 正常接受并成功安装组件。

解压/安装（实际命令与结果）：

```powershell
tar.exe -xf '.toolchains\downloads\commandlinetools-win-11076708_latest.zip' -C '.toolchains\sdk\cmdline-tools'
Rename-Item '.toolchains\sdk\cmdline-tools\cmdline-tools' 'latest'
tar.exe -xf '.toolchains\downloads\gradle-8.7-bin.zip' -C '.toolchains\extract-gradle'
$env:ANDROID_HOME='D:\视觉仓储\.toolchains\sdk'; $env:ANDROID_SDK_ROOT=$env:ANDROID_HOME
1..30 | ForEach-Object { 'y' } | & "$env:ANDROID_HOME\cmdline-tools\latest\bin\sdkmanager.bat" --sdk_root=$env:ANDROID_HOME --licenses
1..20 | ForEach-Object { 'y' } | & "$env:ANDROID_HOME\cmdline-tools\latest\bin\sdkmanager.bat" --sdk_root=$env:ANDROID_HOME 'platforms;android-35' 'build-tools;35.0.1' 'cmake;3.22.1'
```

- `sdkmanager --version` → `12.0`；licenses → `All SDK package licenses accepted`。
- 安装结果（`sdkmanager --list_installed` 存 `.toolchains/logs/sdkmanager-installed.txt`）：
  `build-tools;35.0.1`、`cmake;3.22.1`、`platforms;android-35`（rev 2，`android.jar` 27,092,450 B）。
- NDK 解压：`tar.exe -xf ... -C .toolchains/extract-ndk` → 重命名/移动到 `.toolchains/sdk/ndk/26.2.11394342`。
  **注意**：官方下载文件名是 `android-ndk-r26c-windows.zip`，但解压后 `source.properties`：`Pkg.Revision = 26.2.11394342`（r26c 归档的包内版本号），clang：`Android (11349228, based on r487747e) clang version 17.0.2`。因此 `app/build.gradle` 使用 `ndkVersion '26.2.11394342'`。
- Linux JDK（仅主机 JNI 测试用）：`python .toolchains/scripts/fetch_linux_jdk.py` → `OpenJDK21U-jdk_x64_linux_hotspot_21.0.13.1_2.tar.gz`（207,869,899 B，SHA-256 `bb8a93f9…6222e`，与 Adoptium API 校验一致）；在 WSL 解压到 `/tmp/xunjing-linux-jdk`，`java -version` → `21.0.13.1`。

工具链清单：`.toolchains/logs/toolchain-manifest.txt`。

## 3. 工程创建与首次构建（22:21–22:25）

创建（详见 README §3）：Gradle 根工程 + `app` 模块；Java 17 源（`MainActivity`、`NativeBridge`）；C++17（`native_info.h/.cpp`、`jni_bridge.cpp`、`CMakeLists.txt`、主机单测）；资源（应用名、主题、图标）；签名配置；dev keystore。

生成 dev keystore（`.toolchains/keys/xunjing-release.jks`，PKCS12，RSA 3072，别名 `xunjing`，口令 `<local-password>`，有效期 10000 天）：

```powershell
& "$env:JAVA_HOME\bin\keytool.exe" -genkeypair -v -keystore 'D:\视觉仓储\.toolchains\keys\xunjing-release.jks' `
  -storetype PKCS12 -storepass '<local-password>' -keypass '<local-password>' `
  -alias xunjing -keyalg RSA -keysize 3072 -validity 10000 `
  -dname 'CN=Xunjing Dev, OU=Android, O=Xunjing Project, L=Local, ST=Local, C=CN'
```

### 迭代 A（失败 → 修复）：AGP 中文路径保护

- 命令：`gradle -p D:\视觉仓储\xunjing\android --no-daemon --console=plain wrapper --gradle-version 8.7 --distribution-type bin`
- 结果：**BUILD FAILED in 51s**；`app/build.gradle` 第 2 行应用插件失败：
  `Your project path contains non-ASCII characters. This will most likely cause the build to fail on Windows. ... adding 'android.overridePathCheck=true' to gradle.properties`.
- 修复：`gradle.properties` 增加 `android.overridePathCheck=true`（并保留注释说明中文路径）。重跑 wrapper → **BUILD SUCCESSFUL in 13s**（生成 `gradlew`、`gradlew.bat`、`gradle-wrapper.jar`、`gradle-wrapper.properties`；URL 为官方 `gradle-8.7-bin.zip`）。

### 迭代 B（失败 → 修复）：Java 编译错误

- 首次 `:app:assembleRelease`：CMake/NDK 编译与资源处理均通过；在 `compileReleaseJavaWithJavac` **FAILED**：
  - `MainActivity.java:109: 不兼容的类型: Typeface 无法转换为 int`（把 `Typeface.MONOSPACE` 传给了 `int style` 形参）。
  - 另：`setStatusBarColor(int)` / `setNavigationBarColor(int)` 在 API 35 的 deprecation 警告（`-Xlint:all`）。
- 修复：`text(...)` 参数改为 `Typeface`（调用点改用 `Typeface.DEFAULT` / `Typeface.DEFAULT_BOLD` / `Typeface.MONOSPACE`）；删除两处已由主题设置的状态栏/导航栏冗余调用。
- 重跑 `:app:assembleRelease` → **BUILD SUCCESSFUL in 14s**；首次产出 `app-release.apk` **946,435 B**。

### 迭代 C：精简 release `.so` 体积与符号导出

- 首次 `.so` 为 **914,664 B**，`llvm-nm -D` 导出大量 libc++/libc++abi 符号（`std::ostringstream`/iostream + 静态 libc++ 默认导出）。
- 修改：
  - `native_info.cpp` 不再用 `<sstream>`/`ostringstream`，改为 `std::string` 拼接 + `std::to_string`；
  - CMake 增加 `-ffunction-sections -fdata-sections -fno-exceptions -fno-rtti`；
  - 链接增加 `-Wl,--exclude-libs,ALL`（配合 `CXX_VISIBILITY_PRESET hidden` 隐藏静态 STL 符号），并保留 `-Wl,--strip-all`、`-Wl,--gc-sections`、`-Wl,-z,max-page-size=16384`、`-Wl,--build-id=sha1`。
- 重编结果：`.so` **213,904 B**，APK **245,666 B**；`llvm-nm -D --defined-only` 仅 3 个 `Java_com_xunjing_slam_NativeBridge_*` 符号；`.symtab`/`.debug*` 不存在。

## 4. 主机测试（22:27–22:28）

下载 Linux JDK 并在 WSL 解压后：

```powershell
wsl.exe -d Codex-Calib-Noetic-20261109 --cd 'D:\视觉仓储\xunjing\android' -e bash -lc 'bash scripts/host-native-test.sh 2>&1'
wsl.exe -d Codex-Calib-Noetic-20261109 --cd 'D:\视觉仓储\xunjing\android' -e bash -lc 'bash scripts/host-jni-smoke.sh /tmp/xunjing-linux-jdk 2>&1'
```

- 首轮主机单测编译失败（g++ 9.4 `-Werror`）：
  - 测试文件头注释的行尾 `\` 导致 `-Werror=comment`（multi-line comment）；
  - `native_info.cpp` 在 `#endif` 后多了一个 `;`，`-Werror=pedantic` 报 `extra ';'`。
  - 修复后重跑 → **`HOST_NATIVE_INFO_TESTS_PASSED=14 FAILED=0`**（日志 `build-logs/host-native-info-test.log`）。
- 主机 JNI 冒烟（同一 `NativeBridge.java`、`jni_bridge.cpp`、`native_info.cpp` 编译为 Linux x86_64 `.so`，真实 JVM 调用）→ **`HOST_JNI_SMOKE_PASSED=9 FAILED=0`**，输出：
  `HOST_JNI_NATIVE_INFO=xunjing_slam 0.1.0 | abi=host-x86_64 | api=0 | cxx=201703 | build=host-jni | jni=1 | slamCore=not-integrated`
  （日志 `build-logs/host-jni-smoke.log`）。

## 5. 产物校验与打包（22:28–22:31）

命令：

```powershell
& 'C:\Users\Admin\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe' `
  'D:\视觉仓储\xunjing\android\scripts\verify-release.py'
```

- 验证脚本本身的三次修正（均不改变产物）：
  1. 控制台 GBK 无法编码 apksigner 输出中的 U+FFFD → 将 stdout 重配为 UTF-8/replace；
  2. ELF `PT_LOAD` 解析格式 `<IIQQQQQ` 写错（应为 `<IQQQQQQ`），误报 p_align；修正后 3 个 LOAD 均为 `0x4000`（与 `llvm-readelf -l` 原始输出一致）；
  3. 断言 `.so` 含连续字符串 `slamCore=not-integrated`，而实现中该串由 `"slamCore="` + 三元表达式 `"not-integrated"` 拼成 → 改为分别断言两个字面量。
- 最终：**`== SUMMARY: 57 checks, 57 passed, 0 failed ==`**，退出码 0；日志 `build-logs/verify-release.log`、`artifacts/verification.json`。
- 关键校验原始证据：`verify-apksigner.txt`（v2/v3 true）、`verify-zipalign.txt`（`.so` @16384 `(OK)`，无 BAD）、`verify-aapt2-badging.txt`、`verify-manifest.txt`、`verify-dex-packages.txt`、`verify-elf-headers.txt`、`verify-elf-sections.txt`、`verify-exported-symbols.txt`。
- `build-logs/native-compile-flags.txt` 从 `app/.cxx/.../arm64-v8a/build.ninja` 与 `CMakeCache.txt` 摘录：`DEFINES=-DXUNJING_BUILD_TYPE=\"release\" -DXUNJING_VERSION=\"0.1.0\"`、`-std=c++17 -O2 -g -DNDEBUG`、`LINK_FLAGS=... -Wl,-z,max-page-size=16384 ... --exclude-libs,ALL -Wl,--strip-all`、`ANDROID_ABI=arm64-v8a`、`ANDROID_PLATFORM=android-26`、`CMAKE_BUILD_TYPE=RelWithDebInfo`。

## 6. 最终从零构建与最终哈希（22:30）

为验证可复现性，执行 clean 构建（日志 `build-logs/gradle-clean-assemble-release.log`）：

```powershell
& 'D:\视觉仓储\.toolchains\extract-gradle\gradle-8.7\bin\gradle.bat' -p 'D:\视觉仓储\xunjing\android' `
  --no-daemon --console=plain clean :app:assembleRelease
```

- 结果：`BUILD SUCCESSFUL in 12s`（wall 12.9 s），`45 actionable tasks: 43 executed, 2 up-to-date`，退出码 0。
- 之后再次运行 `verify-release.py` → **57/57 PASS**，更新 `artifacts/`：
  - APK：245,666 B；SHA-256 `70127cdd96f64dd154ef07eed2ed859b0447c2b38f2afb5e82e70f335de6e17e`
  - `.so`：213,904 B；SHA-256 `5ef76b2328ed106706e9bbb1bd4ab605c80333db6ca5ff7d054115f906c179c4`
- 可复现性观察：clean 重编前后 `.so` SHA-256 相同（`5ef76b…`）、APK 字节数相同；APK SHA-256 由 `f81b349d…` 变为 `70127cdd…`（签名/打包字节差异），以最终 `SHA256SUMS.txt` 为准。未进一步调查该差异来源。
- 非致命 warning（每次构建均出现）：AAPT2 daemon 日志 `Failed to stat file 'D:\视觉仓储\.toolchains\sdk\platforms\android-35\android.jar': No such file or directory`（路径被 AAPT2 以本地代码页输出为 mojibake）；同一构建中 `processReleaseResources`、`aapt2 dump badging` 和 `apkanalyzer` 均正常，资源链接/APK 校验全部通过，判断为中文路径下 AAPT2 资源提供器的非致命路径提示。未在 ASCII 路径下复测。
- `gradlew.bat --version` 在 WSL 之外的 Windows PowerShell 中实测成功（Gradle 8.7，下载 25.1 s），日志 `build-logs/gradle-wrapper-version.log`。

## 7. 未完成项 / 风险

1. **未在真机/模拟器运行**：`adb devices` 为空；未安装 emulator 与 system image。无 Android 运行时 `nativeInfo()` 输出、界面截图、安装/启动日志；arm64 期望输出是根据编译期宏推导，不是采集结果。
2. **SLAM core 未接入**：库名 `libxunjing_slam.so` 为后续集成预留；库内只有 `nativeInfo`/`nativeTargetApi`/`slamCoreAvailable`；未链接 `xunjing/slam-research` 或 `algorithm-core`；无相机/IMU/定位能力。`slamCoreAvailable()==false` 已在代码、UI、测试和文档中一致声明。
3. **签名是 dev-only**：自签名密钥位于 `.toolchains/keys`（不进仓库），不可用于正式发布；正式发布需替换密钥并启用生产签名流程。
4. **单 ABI**：仅 arm64-v8a；x86_64 模拟器或 32 位设备无法加载 JNI（UI 会捕获 `UnsatisfiedLinkError` 显示错误，不崩溃）。若需模拟器验证，另加 ABI/debug 变体。
5. **未跑 Gradle lint / instrumentation / 性能测试**：非本里程碑验收项；`lint.checkReleaseBuilds=false`。
6. **中文路径**：依赖 `android.overridePathCheck=true` 与 AAPT2 非致命告警；在纯 ASCII 路径构建最稳妥。
7. 主机 JNI 冒烟为 x86_64 Linux 构建（`abi=host-x86_64`、`api=0`、`build=host-jni`），仅验证代码/JNI 接线，不等于 Android arm64 真机结果。

## 8. 相关日志/证据清单

- `.toolchains/logs/`：`download.log`、`fetch-linux-jdk.log`、`sdkmanager-installed.txt`、`toolchain-manifest.txt`
- `build-logs/`：`gradle-wrapper.log`、`gradle-wrapper-version.log`、`gradle-assemble-release.log`、`gradle-clean-assemble-release.log`、`native-compile-flags.txt`、`host-native-info-test.log`、`host-jni-smoke.log`、`verify-*.txt`、`verify-release.log`
- `artifacts/`：`xunjing-slam-0.1.0-release.apk`、`libxunjing_slam.so`、`SHA256SUMS.txt`、`BUILD_INFO.json`、`verification.json`
