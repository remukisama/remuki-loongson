# tools/ 目录说明（不入库）

本目录存放**交叉编译工具链**与**目标平台依赖库**，体积大且与平台绑定，已由 `.gitignore` 排除。新机器 clone 后必须自行放置，否则 `main/build.sh` 会直接报错退出。

## 一、必须有的两样东西

```text
tools/
├── loongson-gnu-toolchain-8.3-x86_64-loongarch64-linux-gnu-rc1.6/
└── LQ_Dep_libs/
    ├── opencv_install/
    ├── ncnn_install/
    └── ffmpeg_install/
```

### 1. 交叉工具链

- 目录名必须与 `main/build.sh` 中的 `TOOLCHAIN_DIR_NAME` 完全一致：
  `loongson-gnu-toolchain-8.3-x86_64-loongarch64-linux-gnu-rc1.6`
- 也可以只放压缩包 `loongson-gnu-toolchain-8.3-x86_64-loongarch64-linux-gnu-rc1.6.tar.xz`，`build.sh` 首次运行会自动解压。
- 验证：`tools/<工具链目录>/bin/loongarch64-linux-gnu-g++ --version` 能输出版本号。

### 2. 依赖库（LQ_Dep_libs）

每个库都需要带 `lib/pkgconfig/`，`build.sh` 靠 `pkg-config` 定位：

| 目录 | pkg-config 名 | 用途 |
| --- | --- | --- |
| `opencv_install` | `opencv4` | 图像处理、HSV 分离、扫线 |
| `ncnn_install` | `ncnn` | 端侧 CNN 推理（tiny_classifier） |
| `ffmpeg_install` | `libavformat` / `libavcodec` / `libavdevice` / `libavutil` | 摄像头取流 |

- 同样是“目录或 `.tar.xz` 压缩包”二选一，`build.sh` 会自动解压。
- 验证：`ls tools/LQ_Dep_libs/opencv_install/lib/pkgconfig/` 下应存在 `opencv4.pc`。

## 二、为什么这些不提交

- 工具链约 500 MB+，依赖库约 1 GB+，且只对 Linux x86_64 主机有效；
- 团队内换机器时用同一份压缩包即可，不需要 Git 传输。

## 三、常见报错对照

| 报错 | 原因 |
| --- | --- |
| `❌ tools 目录不存在` | 没建 `tools/` 或路径不在仓库根下 |
| `❌ 交叉编译工具链和压缩包都不存在` | 目录名拼错（少 rc1.6 之类）|
| `❌ opencv_install 的 pkgconfig 目录不存在` | 库里缺 `lib/pkgconfig/`，或解压到了子目录 |
| `pkg-config 未找到 opencv4` | 主机没装 `pkg-config`，或 `PKG_CONFIG_PATH` 被覆盖 |

## 四、VSCode IntelliSense

`.vscode/c_cpp_properties.json` 里的 `compilerPath` 指向本目录下的工具链。**没有工具链时跳转/补全仍可用**（头文件路径来自 `includePath`），但会提示找不到编译器，属预期现象。
