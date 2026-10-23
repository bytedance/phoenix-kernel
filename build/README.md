# Phoenix Kernel Build

本目录提供完整的 Phoenix 内核构建入口。一次执行会生成内核、设备树、
主内核模块、Audio、WLAN 和 RMNET 模块，不依赖 Android 整编环境。

## 工具链

构建使用以下公开 AOSP 工具链：

| 用途 | 版本要求 |
| --- | --- |
| Clang | `clang-r365631c`，Android Clang `9.0.8` |
| AArch64 GCC | `aarch64-linux-android-4.9` |
| ARM GCC | `arm-linux-androideabi-4.9` |

官方下载地址：

```text
https://android.googlesource.com/platform/prebuilts/clang/host/linux-x86/+archive/4d3731f193390a521b189113ee03ce725e043379/clang-r365631c.tar.gz
https://android.googlesource.com/platform/prebuilts/gcc/linux-x86/aarch64/aarch64-linux-android-4.9/+archive/f5be2190d5f8250ba248ab812ded4813f6196c1e.tar.gz
https://android.googlesource.com/platform/prebuilts/gcc/linux-x86/arm/arm-linux-androideabi-4.9/+archive/28ef1de19e00b15177089cc59818aa7fcc582f2e.tar.gz
```

`download_toolchains.sh` 会校验固定的文件清单和文件内容 SHA256，然后下载并解压
工具链。压缩包和解压目录保存在同一位置，默认位置是本`build/` 目录：

```bash
./build/download_toolchains.sh
```

指定其它目录：

```bash
./build/download_toolchains.sh --directory /opt/phoenix-toolchains
```

## 宿主机依赖

需要常规 Linux 内核编译工具：

```text
bash make gcc g++ binutils
python2 python3 perl
bc bison flex
openssl libssl development headers
libelf development headers
awk curl mktemp tar sha256sum
```

`scripts/gcc-wrapper.py` 依赖 Python 2。

## 完整构建

工具链位于默认的 `build/` 目录时：

```bash
./build/build.sh
```

不指定任何参数时，脚本按以下方式处理：

| 配置 | 默认值 |
| --- | --- |
| 工具链目录 | `build/`，即 `build.sh` 所在目录 |
| 内核输出目录 | 仓库根目录下的 `out/` |
| 模块收集目录 | `$KERNEL_OUT/dist/` |
| 并行任务数 | `nproc` 返回的 CPU 数量 |
| defconfig | `vendor/kona-perf_defconfig` |
| Host CFLAGS | `-fcommon` |
| WLAN 芯片 | `qca6490 qca6390` |

工具链目录中默认查找：

```text
clang-r365631c/bin/clang
aarch64-linux-android-4.9/bin/aarch64-linux-android-gcc
arm-linux-androideabi-4.9/bin/arm-linux-androideabi-gcc
```

指定工具链、输出目录和并行数：

```bash
./build/build.sh \
  --toolchains /opt/phoenix-toolchains \
  --out /absolute/path/to/kernel-out \
  --jobs 32
```

也可以使用环境变量覆盖：

```bash
TOOLCHAINS=/opt/phoenix-toolchains \
KERNEL_OUT=/absolute/path/to/kernel-out \
JOBS=32 \
./build/build.sh
```

仍支持分别指定编译器：

```bash
CLANG=/path/to/clang \
CROSS_COMPILE=/path/to/aarch64-linux-android- \
CROSS_COMPILE_COMPAT=/path/to/arm-linux-androideabi- \
./build/build.sh
```

取值优先级如下：

```text
--toolchains > TOOLCHAINS > build/
--out        > KERNEL_OUT > OUT_DIR > 仓库根目录/out/
--jobs       > JOBS > nproc
DIST_DIR     > $KERNEL_OUT/dist/
```

`CLANG`、`CROSS_COMPILE` 和 `CROSS_COMPILE_COMPAT` 如果单独设置，会覆盖从
`TOOLCHAINS` 推导出的对应编译器路径。`DEFCONFIG`、`KERNEL_HOSTCFLAGS` 和
`WLAN_CHIPS` 只通过同名环境变量覆盖。

## 构建产物

主要内核产物：

```text
$KERNEL_OUT/arch/arm64/boot/Image
$KERNEL_OUT/arch/arm64/boot/dts/
$KERNEL_OUT/vmlinux
```

统一收集的模块位于：

```text
$KERNEL_OUT/dist/kernel/
$KERNEL_OUT/dist/audio/
$KERNEL_OUT/dist/wlan/
$KERNEL_OUT/dist/rmnet/
```
