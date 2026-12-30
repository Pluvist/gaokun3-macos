# Gaokun3 视频硬解

SC8280XP 的 Iris VPU2 已在 macOS 27.3（26C62）通过 H.264、HEVC Main 和 Main10 真机验收。VP9 Profile 0 和 Profile 2 需要额外开启[启动参数](#vp9-硬解)。使用 `--iris-vt` 构建，在目标启动项追加 `gk-vfw=1 gk-vt=1` 即可由内核自动注册 VideoToolbox 服务。默认内核保留诊断接口。编码关闭，ARP 域保持原状。

## 真机结果

`82ca9e6f` 的 3840×2160 VP9 8 位和 10 位各跑 10 次，每次 30 帧。600 帧的 VT 硬件属性、VPU 计数、时间戳与可见像素校验全部通过。第一版 8 位同片 7 次里有 5 次像素不一致，错误计数仍为零。XNU 在此机对至少 8 MiB 的整块请求会换用整核缓存操作，Iris 改用最多 1 MiB 一段的 IOKit 范围同步。短片结果不代表持续 4K60。同步失败时立即结束受影响的会话，归还尚未交付的表面并解除映射，避免将失效缓冲重新入队。

10 位 VP9 的 1080p 播放检查原本在主线程等待 GPU 读回和两次校验，四轮中两轮只取到 89/90 帧。改用最多保留四帧的串行校验队列，溢出判失败。相同样片随后连续五轮 90/90，未发现旧帧。单独的 VT 强制硬解仍需核对硬件标记和会话计数。

自动版 `872e766c` 两次重启都自动注册成功。第二次在应用使用前读到 `st=6 pos=23/23 sessions=2 rel=1 off=1`，此时 `runs=0 maps=0 bytes=0`。第一次锁屏期间观察到 `WallpaperAerials` 打开 VT 服务，驱动收到并交付 480 帧。随后 H.264、HEVC Main、Main10 的 1080p 强制硬解各 90 帧通过软解对照。回收后 `in=out=pic=750 sessions=7/7 maps=0 bytes=0`。锁屏计数不包含逐帧视觉检查。

内置 NVMe，8 核、A690 M9、120 Hz、DPU 旋转。以下多轮验收来自内核 SHA-256 前缀 `59d43d7b` 的三次启动。每轮阶段 13–15 都单独给 VPU 上下电，连续打开三个会话，每个会话核对四张图和时间戳。

| 格式 | 多会话 | 强制 VideoToolbox 硬解 | AVPlayer 可见播放及 Metal 回读 |
| --- | --- | --- | --- |
| H.264 → NV12 | 13 通过 15/15 | 968 帧 | 168 帧、168 帧和 90 帧 |
| HEVC Main → NV12 | 14 通过 10/10 | 598 帧 | 144 帧和 90 帧 |
| HEVC Main10 → P010 | 15 通过 10/10 | 598 帧 | 144 帧和 90 帧 |

- 强制硬解只统计独立工具报告 `hardware=1` 且 `in/out/pic` 增量与帧数相等的会话。2,164 帧的 PTS 和可见像素 SHA-256 与 FFmpeg 软解一致，包括 1080p 和 B 帧。
- 播放器读取窗口可见状态以及 AVPlayer 的输出。独立回读 A690 的两张纹理，894 帧均与 CPU 读取的同一像素缓冲和软件参考相符。无重复或旧帧。这个检查不能覆盖面板扫描时的瞬态闪烁。
- 三种格式交替及重复播放的一次启动中，`in=out=pic=1752`，会话 `34/34`，`maps=bytes=0`，错误和丢帧计数均为零。播放器可能额外开预读会话，不能用全局计数代替独立工具逐帧验收。Safari/WebKit、系统壁纸、4K 实时播放和长时间连续播放仍需单测。

## 构建和启用

先按[构建指南](../../REPRODUCE.md)准备锁定版本依赖、固件及匹配的 Shared.raw。下面的命令在仓库根目录执行。构建机需要 FFmpeg 和 ffprobe。

```sh
make fetch
make mesa
make local-nm-rotate
python3 tools/fetch.py --video-planes
make check-candidates
python3 -B tests/check_iris.py
python3 -B tests/iris_vt_suite.py --tsan
python3 tests/verify_iris_samples.py
export GK3_NM_BUNDLE_DIR="$PWD/.build/nm_a690_plugin/m9-$(date +%Y%m%d-%H%M%S)"
python3 tools/_lib/build_nm_a690_plugin.py --ws-gmem --ws-capture-fix \
    --sync-video-planes --work-dir "$GK3_NM_BUNDLE_DIR"
python3 tools/build_kernel.py --iris-vt
```

已有匹配的 Wi-Fi 产物可加 `--skip-wifi`。显卡插件、内核与信任缓存保持同一包。测试槽保留独立恢复入口。对照仓库日用参数，测试配置将 `gkh` 改为 8 并追加下列选项。若已有同名参数只保留一份。

```sh
flags="$(sed 's/gkh=7/gkh=8/g' board/gaokun3/configs/rework-daily.args) gk-dpu-rot=1 gk-vfw=1 gk-vt=1"
python3 tools/esp_export.py --efi-dir .build/efi/pair --tcblaunch /path/to/tcblaunch.exe \
    --output .build/esp-video --boot-args "$flags"
```

`gk-vfw=1` 选择独立固件域，`gk-vt=1` 开启内核自动注册。首次启用前把固件传到目标系统并安装。目录须由 root 拥有。使用[板级固件清单](https://github.com/gaokun3/firmware/blob/922f5fb76687908e2971b4c8880ee4becad9c03e/firmware/SHA256SUMS)的 `qcvss8280.mbn`，2,035,748 字节，SHA-256 为 `06f9ff1fb6f547055bf25b5591feb62b024dff7c9022ac4cd1c628e57f6dbd3f`。内核校验实际读入的固件、ELF32 段和样本。

```sh
sudo install -d -o root -g wheel -m 0755 /private/var/db/gaokun-video
sudo install -o root -g wheel -m 0444 firmware/qcvss8280.mbn /private/var/db/gaokun-video/
```

重启后无需用户态任务或测试片。内核采用 [TB710FU 的一次性工作线程](https://github.com/limingerf/UniXNU-tb710fu/blob/4c507c15b5932aa0f6319bbe3704688d684a1dbd/package/Tb710fuIris/Tb710fuIrisVideo.cpp#L752-L765)和[一加 Pad 2 Pro 的启动参数开关](https://github.com/yzddmr6/onepluspad-2pro-macos/blob/190aa67ffd3069f0e4b33e0123f2e9b8c246e615/drivers/soc/video/Sm8750Video.cpp#L1786-L1789)。Data 已挂载、WindowServer 开始输出且 A690 就绪后，通过上电前检查后只执行一次阶段 6。它包含时钟、SMMU、固件校验和 HFI 握手，开关 H.264、HEVC 空会话后释放映射和电源，再发布解码服务。应用首次解码时按需唤醒 VPU。

```sh
sysctl -n kern.gaokun_vt_boot
sysctl -n kern.gaokun_vt_info
```

- `kern.gaokun_vt_boot` 为 0 表示尚未启动或未开启，1 表示初始化中，2 表示注册成功，负数为失败码。此节点只存在于支持自动初始化的 VT 内核。失败后不会反复上电，先读 `sysctl -n kern.gaokun_video_info`。
- `up=1 mask=7 pv=2` 表示三种格式已开放。这里的 `mask` 是公开的格式集合，自动初始化不生成帧验证记录。播放前 `runs=0` 是正常状态。有些进程会缓存首次查询结果，必要时重新启动播放器。
- 要关闭自动注册，移除 `gk-vt=1` 后重启。要跑完整回归，保留 `gk-vfw=1`，按下文准备样本，在手动模式执行[启用脚本](../../tools/iris_vt_start.sh)。服务注册后独占设备到下次重启。

### VP9 硬解

在现有 `gk-vfw=1 gk-vt=1` 后追加 `gk-vp9=1`，重启后应看到 `up=1 mask=1f pv=2`。去掉 `gk-vp9=1` 重启即可恢复三种原有格式。开机自检与手动诊断的范围不变。核对结果时单独排除其他播放器或系统预览同时开启会话的测试。

复用 QcomIris 的 VP9 原始帧和超帧传递、[一加平板采用的 vpcC 校验](https://github.com/lenzhang/UniXNU-xiaomipad8pro/tree/3365412ecd7bfe63fd7a7c83e309a25c8bec6119)和同机 Linux 的 Gen1 缓冲计算。测试范围为 MP4 中带 `vpcC` 的 4:2:0 Profile 0（8 位 NV12）与 Profile 2（10 位 P010）。应用需在查询能力前调用 `VTRegisterSupplementalVideoDecoderIfAvailable(kCMVideoCodecType_VP9)`。实测跳过注册会返回 `-12906`。注册可能额外产生一帧探测，检查工具在注册完成后才取计数基线。

复测时将下方 FFmpeg 命令的 `-c:v libx265 -tag:v hvc1` 换成 `-c:v libvpx-vp9 -tag:v vp09 -speed 5` 并删除 `-bf 3`。8 位另改用 `yuv420p`，检查和播放时均去掉 `--p010`。浏览器能否选用这一路径需要单独核实。

### 上电前返回 `-102`

先读 `kern.gaokun_video_info` 和 `kern.gaokun_vt_info`。旧版阶段 17 遇到温度拒绝会锁定 `up=0 fault=66`，其中 `66` 是十六进制的 102。旧日志没有保存当时的温度和通道有效位，仅凭稍后读到的温度无法排除采样不完整。

- `tsens=有效位/峰值` 记录本次 GPUSS 采样，`vpu_dC` 是 TSENS2 第 8 路视频温度，温度单位为 0.1°C。`mtpl` 通常是系统热压力。有效位必须为 `ff`，GPUSS 峰值必须为正。
- 手动诊断仍要求 GPUSS 不超过 55°C。自动注册和应用开流要求 GPU、视频单元均低于板级 SoC 首档升温阈值 75°C，热压力低于 3。`gk-therm=0` 时单独对传感器快照套用同一组阈值，`mtpl` 显示本次即时档位，不发布系统热压力。缺视频温度、缺压力或快照不全时，GPU 和已知的视频温度均不得超过 55°C。已知高压档位仍会拦截。频率上限仍为 444 MHz。
- 只有尚未上电、没有活跃会话和 DMA 资源的温度拒绝允许重试。开机阶段由桌面任务在至少 5 秒后重查。运行时服务保持注册，至少 1 秒后由下一次打开重查。已经退到软件解码的播放器可能需要重新开流。固件、映射和时钟故障仍按原策略停止。
- 复测应在温度允许后重新打开同一短片，确认 `runs` 增加、`in/out/pic` 同步增长、`fault=0`，停止播放后 `maps=0 bytes=0`。不要将软件回落或单独的 `up=1` 计作成功。

## 复测应用层

构建机编译下列两个工具，复制到平板。用无音频、逐帧变化的短片，避免其他播放任务干扰计数。示例为 HEVC Main10。Main 改用 `yuv420p` 并去掉两个 `--p010`。H.264 另将 `libx265 -tag:v hvc1` 换为 `libx264`。

```sh
ffmpeg -f lavfi -i testsrc2=s=1920x1080:r=30 -frames:v 90 -c:v libx265 -tag:v hvc1 \
    -pix_fmt yuv420p10le -g 48 -bf 3 -movflags +faststart clip.mp4
xcrun clang -arch arm64 -O2 -fobjc-arc -fblocks tests/gaokun_vt_check.m \
    -framework Foundation -framework AVFoundation -framework VideoToolbox \
    -framework CoreMedia -framework CoreVideo -o gaokun-vt-check
xcrun clang -arch arm64 -O2 -fobjc-arc -fblocks tests/gaokun_vt_play.m \
    -framework Metal -framework Cocoa -framework AVKit -framework QuartzCore -framework IOSurface \
    -framework AVFoundation -framework VideoToolbox -framework CoreMedia -framework CoreVideo -o gaokun-vt-play
```

VP9 4K 强制硬解复测使用如下无音频短片。10 位时将 `yuv420p` 换为 `yuv420p10le`，测试命令加 `--p010`。

```sh
ffmpeg -f lavfi -i testsrc2=s=3840x2160:r=30 -frames:v 30 -an -pix_fmt yuv420p \
    -c:v libvpx-vp9 -threads 6 -row-mt 1 -tile-columns 2 -speed 6 -auto-alt-ref 0 \
    -lag-in-frames 0 -b:v 0 -crf 34 -tag:v vp09 -movflags +faststart clip.mp4
```

在平板已登录桌面执行。先用[强制硬解检查](../../tests/gaokun_vt_check.m)核对 VT 硬件属性、回调和计数，再用[播放检查](../../tests/gaokun_vt_play.m)核对纹理复用。保持窗口可见。播放检查适用于短于 20 秒的动态测试图，静止或重复画面会被标成旧帧。

```sh
./gaokun-vt-check --gaokun --p010 clip.mp4 > decode.log
./gaokun-vt-play clip.mp4 --p010 > playback.log
sysctl -n kern.gaokun_vt_info
```

将两份日志传回构建机，用同一文件进行软件解码对照。播放工具不公开 VT 硬件属性，所以两项验收缺一不可。

```sh
python3 tests/verify_vt_output.py --gaokun clip.mp4 decode.log
python3 tests/verify_vt_output.py --playback clip.mp4 playback.log
```

## 分阶段诊断

仅在没有 `gk-vt=1` 的手动模式下执行。将样本和脚本复制到平板。下面的完整回归依次运行阶段 1–6，阶段 13–15 各三轮，全部通过才执行阶段 16。只测 H.264 时把 `all` 换成 `h264`，期望 `mask=1`。

```sh
sudo install -o root -g wheel -m 0444 tests/fixtures/iris/*.au /private/var/db/gaokun-video/
sudo sh tools/iris_vt_start.sh all
```

若要逐项定位，改为在同一次启动中按下表执行，每步检查 `kern.gaokun_video_info`。任一步失败就停止。遇到 `pin=1`、`live=1`、`hold=1` 或已上电但 `off=0`，正常重启后排查。

| 阶段 | 命令 | 核心检查 |
| --- | --- | --- |
| 1 | `sudo sysctl -w kern.gaokun_video_probe=1` | 只读，固件路由保留，DMA、ARP 与 CB101 空闲。未上电时 `iris=0` 正常。 |
| 2 | `sudo sysctl -w kern.gaokun_video_power=2` | 时钟开关后 `result=0 off=1`。 |
| 3 | `sudo sysctl -w kern.gaokun_video_power=3` | `ver=60100608 pwr=2`，CB102 未使用。 |
| 4 | `sudo sysctl -w kern.gaokun_video_power=4` | `wc=256/6 wr=6 reset=1`，六个窗口初值为零，`api=39f/0`。 |
| 5 | `sudo sysctl -w kern.gaokun_video_power=5` | 固件握手，`pos=7/7 rx=2`，`image` 非空。 |
| 6 | `sudo sysctl -w kern.gaokun_video_power=6` | 两次 INIT、END 都收到匹配确认，`pos=23/23 rx=6 sessions=2 err=0`。 |

阶段 5、6 均需 `result=0 off=1 gf=0 res=1 rel=1 pin=0 live=0 noc=0 back=1 hold=0`。测试内核 `09d22854` 读到 `14:video-firmware.1.1-e736ad69a1da5570e3e99dd81cc5f55075111fe9`。在 gkh=8、120 Hz 下，面板翻页持续增加，`uerr=0`。不满足实测交接条件的固件会被拒绝。

阶段 6 通过后，用 `sudo sysctl -w kern.gaokun_video_power=N` 选择一个测试。7、8、9 分别是 H.264、HEVC Main、Main10 单帧，10、11、12 是对应的四帧序列。开始帧测试后，直到下次开机，都不能再用没有数据域的阶段 3 唤醒硬件。

- 检查 `int206` 中断数及唤醒数，核对 `in/out/pic` 均为 1 或均为 4。成功还需 `exact=1`，`matches` 单帧为 1、四帧为 f。对每张画面按时间戳选择对应的完整 SHA-256 比较。`sum` 仅展示最后一张摘要的前 32 位。释放条件与阶段 5、6 相同。
- `-225` 表示等待回复超时。记录 `boot`、`msg`、`copy`、`missed`、`q` 和 `end`。本机失败时 `copy=2`，CPU 读回的压缩数据保持原样，消息队列读写位置相同，没有积压回复。它不能证明设备侧读到了相同内容。
- 首版完成 H.264 后再次上电出现 `GFSR=0x80000002`、`GFSYNR1=0x2a00`。现在先建立 CB101、绑定两个别名并映射队列与所需工作区，再给 VPU 上电。两路 GDSC、PLL 及相关时钟确认关闭后才拆映射。在后续测试内核上未再观察到该故障。

帧诊断额外复用 [Linux Venus 的调试队列](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/drivers/media/platform/qcom/venus/hfi_cmds.c)请求 ERROR 和 FATAL 级消息。超时时也会检查 SFR。仅保留 `fwdiag=请求已发/消息类型/队列关键词/SFR关键词/无效包数`，不打印固件原文。两个关键词字段是十六进制位图，从低到高依次是 hung、BSE WD、VSP 1、VPP 1、CCE 1、timeout、assert、memory、buffer、corrupt、parse、unsupported、fatal、watchdog、slice、page fault。匹配到词只提供线索，零值也不能证明固件正常。常规 VT 播放不开调试队列。

阶段 13–15 按 H.264、Main、Main10 顺序，检查 `sessions=3 verified=12 exact=1 matches=f rebind=2 hwmode=f`。资格位依次为 1、2、4，同一格式后续失败会被撤销。每种格式重复三次通过后才手动执行 `sudo sysctl -w kern.gaokun_video_power=16`。H.264 是必选项。HEVC 要求两个位深都通过。

## 编码准备

**当前仍仅注册解码器**。不要仅打开 `QCOM_IRIS_ENABLE_ENCODER`。同机 [Linux Iris](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/drivers/media/platform/qcom/iris/iris_buffer.c) 的编码器把 ARP 单独映射至 [CP non-pixel 域](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/drivers/iommu/arm/arm-smmu/arm-smmu-qcom.c)，和普通图像缓冲分开。阶段 1 在 SMMU 巡检通过时额外查询 `mpassign`。1 表示固件声明支持内存归属切换，0 表示未声明，-1 表示查询失败。查询不转移页面，不证明实际转移可行。

- `python3 -B tests/check_iris.py` 包含[编码回归](../../tests/video_encode_host.c)。[适配脚本](../../tools/_lib/iris_encode.py)在独立临时目录提取锁定版本的 Gen1 报文、缓冲大小计算和 Linux ARP 回收逻辑。SCM、地址翻译和槽分配由主机模拟。覆盖可见尺寸与对齐尺寸、NV12 两个平面、时间戳、单会话与 8 个槽、映射失败及页面归还失败。单独运行可用 `python3 -B tools/_lib/iris_encode.py`。
- 下一步先验证页表和 ARP 的归属、独立映射与回收。归还失败的页面不能重新分配。确认安全后，才进行单帧 H.264、短序列及编码后回解，再接入 QcomIris 的 VideoToolbox 编码宿主。主机报文校验不计入硬编通过数。

应用侧复用 [PianoVideo 的 vtenc-probe](https://github.com/lenzhang/UniXNU-xiaomipad8pro/blob/db63836ae7da5cd70731462f93905010d8fcd364/tooling/native/vtenc-probe.c)。在 Mac 上从该版本检出源码，执行以下命令。

```sh
xcrun clang -arch arm64 -O2 -fblocks -framework CoreFoundation -framework CoreMedia \
    -framework CoreVideo -framework VideoToolbox -framework IOSurface \
    tooling/native/vtenc-probe.c -o vtenc-probe
codesign -fs - vtenc-probe
```

复制到平板后在其所在目录执行。它使用合成图像，不采集桌面。

```sh
./vtenc-probe --list
./vtenc-probe --codec avc --size 1280x720 --fps 30 --frames 12 --format 420v --props none --require-hw
./vtenc-probe --codec avc --size 1280x720 --fps 30 --frames 12 --format 420v --props none --no-hw
```

将 `avc` 换成 `hevc` 可复测 HEVC。旧版 26C62 实测两种编码在强制硬件时都返回 `-12908`，软件模式各输出 12 帧并成功回解。探针的 `PASS` 只说明该次往返通过。硬件验收还须核对 `hw=1`、Iris 编码计数、码流和回收情况，不能把回解计数算作编码。

## 关键差异与踩坑

- Ubuntu 运行时设备树有 [video-firmware 子设备](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/arch/arm64/boot/dts/qcom/sc8280xp-huawei-gaokun3-el2-board.dtso)。默认 PAS 流程缺少 MP_VIDEO_VAR 时返回 `-159`。显式选择子设备后，按 [iris_firmware.c](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/drivers/media/platform/qcom/iris/iris_firmware.c) 加载同一固件，拒绝在两条路径间自动重试。
- [固件域](native/GaokunVideoDomain.h)只映射保留区 0x86700000 起的 5 MiB 到 IOVA 0。保持 Xtensa 复位，确认独占后切换现有两条固件别名共用的 S2CR。SMR、CB120 和原有页表保持原样。退出时恢复原路由并禁用 CB102。CB101 单独映射 4 MiB 非一致性队列。Gen1 的 SFR 地址不加 1。实测 `fwfsr=400` 不在 ArmSmmu4K 的故障掩码范围内。
- 首两轮能拿到版本，但 VPU3 通用关机流程等待 0xb0060 超时，`noc=2`。先关 MVS0 也未解决。按 `qcom,sm8250-venus` 的 [IRIS2 venus_halt_axi](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/drivers/media/platform/qcom/venus/hfi_venus.c#L565-L608) 在复位后检查 AON，调试桥写 7 再清零并等确认。两处等待均有超时和异常读检查，再依次关闭 MVS0、MVS0C。
- [适配工具](../../tools/_lib/iris.py)从固定提交复用 QcomIris、SM8550 时钟、UniXNU-sheng 和 Linux Gen1 协议。入口依次是[电源](native/GaokunVideo.cpp)、[队列](native/GaokunVideoDma.cpp)、[加载](native/GaokunVideoBoot.cpp)、[会话](native/GaokunVideoHfi.h)。当前核心频率 240 MHz，后续保持在 444 MHz 以内。

[报文适配](../../tools/_lib/iris_decode.py)使用同机 Linux 的 Gen1 命令、缓冲区表及 QcomIris 兼容层。内部缓冲为 PERSIST、BIN、SCRATCH_1，后者合并 COMV、NON_COMV、LINE。参考图走压缩 DPB，显示图走 NV12 或 P010。[帧诊断](native/GaokunVideoDecode.h)经 SPI 174 / INTID 206 唤醒等待线程排空 HFI。

[板级会话和中断处理](native/iris)只接 Gen1 解码，[宿主适配](../../tools/_lib/iris_vt.py)复用 [QcomIris](https://github.com/UniXNU/QcomIris) 的 IrisMedia、VtHost、VtParavirt 和 UniXNU-sheng 的内存接口。`python3 -B tests/iris_vt_suite.py` 通过实际的会话、HFI 队列和中断处理代码向模拟固件发送请求，检查格式限制、分辨率切换、排空、拖动进度、并发关闭和 DMA 回收。加 `--tsan` 可单独复测线程竞争。模拟结果不能替代真实帧校验。

- 旧版 H.264 单帧仅 9/14，四帧 2/5，首次输入偶发 `0x100b`。按同机 Linux 在固件启动后复位 AHB 桥、交接 MVS0 硬件控制、开启帧间门控。首个序列变化等待 BIN 和 SCRATCH_1 释放确认后重绑。组合改动后四个版本共 36 轮阶段 13 未再复现，未对单一改动做归因。核心保持 240 MHz，上限 444 MHz。Main10 先用 NV12，收到 10 位通知再换为 TP10 UBWC 参考图和 P010 输出。
- 第一版 VT 能出四帧，关闭时却报 `fault=30006 mmu=8`，滞留 15 个映射。大块测试区走整 ASID 失效，512 页以内的释放会调用 ArmSmmu4K 的 TLBIVAL。只允许 CB101 对本域 ASID 和 IOVA 执行这条 64 位写入。CB102 仍不能走此路径。
- AVPlayer 在首个序列事件之前就可能要求排空，曾出现 `hoststage=55/22`。复用 [TB710FU 的双队列检查](https://github.com/limingerf/UniXNU-tb710fu/blob/4c507c15b5932aa0f6319bbe3704688d684a1dbd/package/Tb710fuIris/qcom-iris/kernel/VtHost.cpp)，沿用原有截止时间。申请输出面时采用 [PianoVideo 的锁内停止检查](https://github.com/lenzhang/UniXNU-xiaomipad8pro/blob/db63836ae7da5cd70731462f93905010d8fcd364/package/PianoVideo/vt/PianoVideoVTHost.cpp)。`dbufcancel` 单列已关闭会话的请求。超时、缺少表面、发送失败仍记错。
- 插件复用 [TB710FU 补丁 0008](https://github.com/limingerf/UniXNU-tb710fu/blob/4c507c15b5932aa0f6319bbe3704688d684a1dbd/patches/native-metal/0008-refresh-recycled-video-surfaces.patch)，在命中缓存的非一致性双平面 IOSurface 上重新通知后端，避免复用旧内容。
