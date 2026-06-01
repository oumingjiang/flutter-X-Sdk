# flutter-k2-sdk

这是一个基于 Flutter Module 的 Android SDK 仓库。

- `lib/main.dart` 是 SDK 的入口。
- 其余 `lib/*.dart` 主要承载算法和数据处理逻辑。
- 对外发布形态是 Flutter 预构建 `AAR`，通过 JitPack 供 Android 开发者集成。

## 产物说明

当前仓库不让 JitPack 现场编译 Flutter，而是直接发布仓库内已经生成好的 `AAR` 产物：

- 预构建 Maven 目录：`maven-release/`
- 主产物来源：`maven-release/com/example/flutter_module/flutter_release/...`
- 根目录 `build.gradle` 会读取这里的 `aar`、`sources.jar`、`javadoc.jar` 和原始 `pom`，再发布为 JitPack 坐标

这样做的好处是：

- JitPack 构建更稳定
- 不依赖 JitPack 机器上的 Flutter 环境
- 可以保留 Flutter AAR 的原始依赖信息

## JitPack 发布

1. 确认 `maven-release/` 中已经是你要发布的最新 `flutter_release` 产物。
2. 提交代码并推送到 GitHub 仓库。
3. 创建 Git tag，例如 `v1.0.0`。
4. 在 JitPack 页面触发构建，或直接让其他项目通过依赖坐标拉取。

当前仓库对应的目标坐标为：

```gradle
implementation "com.github.oumingjiang:flutter-k2-sdk:v1.0.0"
```

其中：

- `com.github.oumingjiang` 来自 GitHub 用户名
- `flutter-k2-sdk` 来自仓库名和根级发布配置
- `v1.0.0` 替换为你的 Git tag

## 给其他开发者的接入方式

### 1. 添加仓库

在宿主 Android 项目的 `settings.gradle` 或 `settings.gradle.kts` 中添加：

```gradle
dependencyResolutionManagement {
    repositoriesMode.set(RepositoriesMode.FAIL_ON_PROJECT_REPOS)
    repositories {
        google()
        mavenCentral()
        maven { url 'https://jitpack.io' }
        maven { url 'https://storage.googleapis.com/download.flutter.io' }
    }
}
```

说明：

- `jitpack.io` 用来拉取你的 SDK
- `download.flutter.io` 用来解析 Flutter engine 相关依赖

### 2. 添加依赖

```gradle
dependencies {
    implementation "com.github.oumingjiang:flutter-k2-sdk:v1.0.0"
}
```

### 3. 配置 ABI

Flutter AAR 仅包含以下 ABI，宿主项目建议限制为：

```gradle
android {
    defaultConfig {
        ndk {
            abiFilters "armeabi-v7a", "arm64-v8a", "x86_64"
        }
    }
}
```

## SDK 入口说明

`lib/main.dart` 中对外入口通过 `MethodChannel('ski_sdk')` 提供能力。

当前暴露的方法包括：

- `initializeStreamer`
- `processHexLine`
- `getStatus`
- `getCurrentSides`
- `initStreamerSkating`
- `processHexLine_Skating`
- `initStreamerSkating_J_turn`
- `processHexLine_Skating_J_turn`
- `initStreamerSideSlip`
- `processHexLine_SideSlip`
- `initStreamerLeafFall`
- `processHexLine_LeafFall`
- `initStreamerDoubleBoard`
- `processHexLine_DoubleBoard`
- `initStreamerPizza`
- `processHexLine_Pizza`

## 更新发布产物

当算法更新后，建议先重新生成 Flutter AAR，再打 Git tag 发布。

常见流程：

1. 在仓库根目录执行 Flutter AAR 构建
2. 将生成的 release Maven 产物同步到 `maven-release/`
3. 提交代码
4. 创建并推送新 tag

示例命令：

```bash
flutter pub get
flutter build aar --release
```

默认情况下，Flutter 会在 `build/host/outputs/repo/` 下生成 Maven 仓库内容。发布前请把对应的 `flutter_release` 产物同步到仓库中的 `maven-release/`。
