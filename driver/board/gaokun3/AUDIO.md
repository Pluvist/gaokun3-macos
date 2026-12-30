# Gaokun3 双扬声器输出

SC8280XP / macOS 27.3（26C62），内置盘。系统输出设备为 **Gaokun3 Speakers**，48 kHz、双声道。CoreAudio 经 Pipa HAL 写入共享环，内核按 480 帧分段，AudioReach 将 PCM 送到 SWR0 上的两颗 WSA883x。设备树节点名为 WSA8830，本机两颗芯片 `var=5/5 rev=1/1`，按 [Linux 的变体表](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/sound/soc/codecs/wsa883x.c) 为 WSA8835 V2。[板载麦克风](#内置麦克风)使用单独的输入插件。耳机和蓝牙未启用。

## 构建与安装

1. 按[复现指南](../../REPRODUCE.md)准备内核、Shared.raw、EFI 配对和固件。已验证组合使用[视频硬解版](VIDEO.md)的 M9 插件和参数。先保留已验证的独立恢复槽。使用[锁定版本的同机 ADSP 固件](https://github.com/gaokun3/firmware/blob/922f5fb76687908e2971b4c8880ee4becad9c03e/firmware/qcom/sc8280xp/HUAWEI/gaokun3/qcadsp8280.mbn)。构建会检查长度 12,950,508 字节和 SHA-256。
2. 在构建机仓库根目录执行以下命令。已有与当前布局匹配的 Wi-Fi 产物时可给内核构建加 `--skip-wifi`。

```sh
make fetch
make efi-pair
make mesa
make local-nm-rotate
python3 tools/fetch.py --video-planes
export GK3_NM_BUNDLE_DIR="$PWD/.build/nm_a690_plugin/m9-$(date +%Y%m%d-%H%M%S)"
python3 tools/build_plugin.py --ws-gmem --ws-capture-fix --sync-video-planes --work-dir "$GK3_NM_BUNDLE_DIR"
python3 tools/fetch.py --audio-hal
make check-candidates
python3 -B tests/check_adsp.py
python3 -B tests/check_iris.py
python3 tools/build_audio_hal.py
python3 tools/build_adsp_efi.py --firmware /path/to/qcadsp8280.mbn
python3 tools/build_kernel.py --iris-vt

flags="$(sed 's/gkh=7/gkh=8/g' board/gaokun3/configs/rework-daily.args) gk-dpu-rot=1 gk-vfw=1 gk-vt=1"
python3 tools/esp_export.py --efi-dir .build/efi/pair --tcblaunch /path/to/tcblaunch.exe \
    --speaker-efi .build/efi/adsp/AdspTrial.efi \
    --boot-args "$flags" --output .build/esp-speakers
```

3. 核对生成的 `SHA256SUMS`，按指南安装到内置 ESP。导出器生成一个 EFI 启动项，将该包的内核及配套文件命名为 `kernel-rw2.macho*`。应用位于同卷 `EFI/UniXNU/Payloads/AdspTrial.efi`，只由这个入口加载。不要改动共享驱动表。若已有其他系统，保留它们的启动文件。
4. 复制构建工具输出的整个 `GaokunAudio.driver` 到平板。首次安装时在该目录的上级运行以下命令。避免覆盖其他插件。更新已有版本时请先单独备份。重启平板进入新入口。

```sh
codesign --verify --strict GaokunAudio.driver
hal=/Library/Audio/Plug-Ins/HAL/GaokunAudio.driver
test ! -e "$hal" && sudo ditto GaokunAudio.driver "$hal" &&
    sudo chown -R root:wheel "$hal" && sudo chmod -R u=rwX,go=rX "$hal"
```

## 验收

- 内核自动初始化需要菜单提供 `gk-spk=1` 且 EFI 实际写入 `gk-adsp-pre=0`。不能手填后者。普通 XNU 启动项不发布此服务。启用板载输入需另加 `--microphone`，步骤见[下文](#内置麦克风)。要回退，切到保存的普通入口并重启。若还要移除插件，只移动上面的 `GaokunAudio.driver`，保留其他 HAL。
- 进入桌面后检查 `sysctl -n kern.gaokun_adsp_info` 和 `ioreg -r -c GaokunAudio`。空闲时应有 `stage=16 err=0 pre=0 up=1 spf=1/1/1`、`dev=2/1` 或 `1/2`、`svc=1/...`。初次建图前 `amp` 和 `pcm` 均为零，开机没有提示音。系统设置中先选中扬声器并把音量调低。
- 用 `afplay` 播放已知的左右声道测试文件。等结束约两秒后再次读取状态，播放中设备独占可能返回忙。`pcm` 前两项是发出和完成的周期数，必须相等，后两项在途和错误数均为零。`out` 为完成周期、非静音周期、峰值、欠载。`work` 为启动、停止、错误码。`amp=3/3/3/...` 表示两颗芯片都已检查、启用、关闭。`prm=3f/3f/0`、`graph=7f/3/3/0`、`map=6/<槽>/8/3/0/0/1` 分别表示时钟、图和 DMA 已释放。
- 回包计数不能证明声音已送到扬声器。要实际核对左、右和双声道，并检查音量调零时 `svc` 请求数增加、`work` 保持不变。应用播放过程中保留常规的听音距离。若出现异常发热、破音、明显直流冲击或映射未回收，立即停止播放并关机，检查保护与路由，不要绕过故障锁定。

## 26C62 验收记录

- 外放验收版内核 SHA-256 前缀 `a237a889`，系统自动识别并选中 **Gaokun3 Speakers**。35%、60%、80%、100% 四档短音和一次满音量左右扫频，共 2,309 个周期全部回收，欠载为零。实机听音确认左右正常且音量够用。测试后恢复 55%。没有进行声压、失真或长时热负载标定。
- 两颗芯片通过保护检查后先发送全零周期，三次各收齐 16 个 WRITE_DONE，关图、解除映射并静音。随后在平板实际听到左右两边出声。早期测试音量偏低，保留了原 PA 模拟增益和保护设置，只调整数字余量。
- 自动注册版内核 `3e05b3aa` 分别先开音频和先开 HEVC Main10。音频每轮完成 365 个周期，129 个含有效采样，欠载为零。视频每轮 144 帧通过参考对照，音视频映射均已回收。另测音量调零，系统发出起停请求，功放工作次数未增加。
- 判断效果时分开记录实际听感、数字峰值和 DSP 回包。峰值增加不等于声压级按同样的分贝数增加。

## 实现与排障

- **预加载**。同机 Linux 使用 [qebspil](https://github.com/stephan-gh/qebspil/tree/8e4d9e676a3b3afe136cda9b953a2139ff1a32d0)。普通入口曾只得到 `items=30c`，缺少接收队列。[EFI 应用](../../efi/adsp/AdspTrial.c)检查 32 MiB 保留区和已有 FDT，按原协议提交认证和启动。内核只挂接。保留已入队的 GLINK 消息，不重置 DSP。原因区的 `SFR Init` 字样可能是固件初始化文本，结合 SMP2P 状态判断。
- **时钟与枚举**。[板级适配](../../tools/_lib/adsp.py)复用 sheng 传输层、[Gaokun3 R35](https://github.com/grayawa/Gaokun3-UniXNU/tree/691328224104a897131ad26764e4edf09c563a2d/UniXNU-gaokun3/drivers/GaokunR3Support) 的 GPR、AudioReach、SWR 寄存器和 FIFO。VA 版本 0x0201。WSA 的 0x88 开钟前后可能都读零，实际时钟使能和控制器版本、参数需单独检查。清 VA 帧计数器后，在时钟开启时处理 CGCR 复位。实测 `swr=1060000/1684066/7f/1`。按 [Linux qcom_swrm_enumerate](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/drivers/soundwire/qcom.c) 解析总线字节序，匹配 0217:0202、类别 0 及唯一编号 1/2。此次左侧是设备 2，右侧是设备 1。
- **功放**。仅使用 GPIO 178/179 和 LPI 10/11。基于 [WSA883x 驱动](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/sound/soc/codecs/wsa883x.c) 和 R35 初始化，检查保护状态、过流和限流、TAGC、VAGC、时钟及 PDM 看门狗。保持数字静音，先送零，按顺序开启 DRE 和 PA，再将增益交回 DRE。退出先静音、关闭 PA 和看门狗，最后将 SD_N 拉低。PCM 限定在半幅以内，起声用 20 ms 淡入。WSA 的 RX0、RX1 为 −3 dB，PA 启动控制值为 15，开启 COMP 后切回 DRE。保留限流与热保护，未做扬声器专用声学校准。
- **并发**。Q6APM 的 SID 0x0c01 使用 CB103，八个 4 KiB 槽仅允许 DSP 读取。仅在分配和拆除时与 CB101/102 串行，运行期间各管自己的 DMA。早期视频活动时音频报 `-16`，因为两个精确的视频 SID 被误判为冲突。现在只认可视频当前持有的精确槽对。未知路由、错误上下文及重叠别名仍被拒绝。
- **手动诊断**。保留 EFI 入口但去掉 `gk-spk=1`，在独立测试启动中按序执行 `sudo sysctl -w kern.gaokun_adsp_probe=N`，每步核查状态。1–4 是 SMEM、SPF、Q6PRM 和宏版本，5–8 是数字时钟、建图关图、只读路由核查及 32 KiB 映射闭环。9 枚举并复位，10 静音配置两颗芯片，11 发送 16 段全零 PCM。12 会实际播放左右短音，确认安全后再执行。13 仅在上述诊断通过后发布服务。自动启动不执行 12。

## 内置麦克风

板载输入使用独立的 **Gaokun3 Microphone** 设备，默认关闭。外放仍用原来的 Gaokun3 Speakers。录音应用需获 macOS 麦克风授权。进入系统设置的声音输入页也会请求采集，退出页面并关闭最后一个输入客户端才能观察停机。

### 构建和测试

完成上面的扬声器构建并使用含麦克风支持的内核。以下命令只在构建机上准备插件和测试工具。

```sh
python3 tools/fetch.py --audio-mic
python3 -B tests/check_mic.py
python3 tools/build_audio_hal.py --microphone
python3 tools/build_audio_hal.py --mic-check
```

1. 在上面的内置盘 `tools/esp_export.py` 命令中增加 `--microphone`，使用新的导出目录。它在扬声器入口追加 `gk-mic=1`。保留原有的恢复入口、匹配的加载器和设备身份。
2. 在平板上核对 `codesign --verify --strict GaokunMic.driver`。按外放插件的安装步骤单独复制 `GaokunMic.driver` 到 `/Library/Audio/Plug-Ins/HAL/`，保留 `GaokunAudio.driver`。重启后在系统设置的声音输入页检查设备和电平。回退时移走输入插件并去掉 `--microphone` 重导出。
3. 将构建产物 `GK3 Mic Check.app` 复制到平板，退出系统设置输入页，在其上级目录运行下列命令。第一条只检查设备 UID 和采样率，第二条经过系统授权后测约两秒。程序仅打印统计，无录音文件。

```sh
"./GK3 Mic Check.app/Contents/MacOS/MicCheck" --list
logfile="$(mktemp)"
open -n -W --stdout "$logfile" "GK3 Mic Check.app"
cat "$logfile"
sysctl -n kern.gaokun_adsp_info
```

### 通路和排障

- 复用[同机 R35](https://github.com/grayawa/Gaokun3-UniXNU/blob/691328224104a897131ad26764e4edf09c563a2d/UniXNU-gaokun3/drivers/GaokunR3Support/GaokunAudio.cpp#L1111-L1172) 的 VA TX0、DMIC1、AudioReach 采集图和 SoundWire FIFO。板级参数为 48 kHz、16 位、单声道，480 帧一包。输入插件复用 Pipa 设备接口和 [sheng 单声道增益与转换](https://github.com/UniXNU/UniXNU-sheng/blob/82b9ecf61bb4509fd69581cc8e160cc4a2e81272/hal/ShengAudioMic.h)，使用独立只读映射。
- 相同的 160 个 READ 请求，关闭 MIC BIAS1 时 DMIC0、DMIC1 都只返回零。按[同机设备树](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/arch/arm64/boot/dts/qcom/sc8280xp-huawei-gaokun3.dts#L1339-L1345)连接 SWR2 上的 WCD9380 TX 后，先读回 1.8 V 选择值，再打开偏置。只使用 MICB1。核对 `wcd` 末两项 `50/10`，分别代表启用和停用后的寄存器值。
- [Linux 的结构](https://github.com/gaokun3/linux/blob/fc0dc32e1664ed38a7dc94921d571edeb8f6db72/sound/soc/qcom/qdsp6/audioreach.h#L378-L395)带偏移，长度 60 字节。本机实测 56 字节，[R35](https://github.com/grayawa/Gaokun3-UniXNU/blob/691328224104a897131ad26764e4edf09c563a2d/UniXNU-gaokun3/drivers/GaokunR3Support/qcom/QcomAudioReach.c#L478-L487) 的固定偏移正好适用。两种长度均校验令牌、方向、句柄、地址和有效区间。未收到确认时，禁止复用该 DMA 区。
- 工作期间状态为 `busy=1`，`requested` 依次表示播放和输入请求。停止采集后核对 `read` 提交数与完成数、`sig` 有效样本数、非零数、峰值、均值和削波数，以及 `map=6/…/8/3/0/0/1`、`prm=3f/3f/0`。前 6 个周期舍弃。CB103 的外放页保持只读，采集使用独立的 8 个 4 KiB 非执行页，结束后清零。双向运行时共 16 页，`map` 的第三项为 16。

- 重开时总线可能保留旧设备 ID。启动阶段先按同机 Linux 的 `swrm_runtime_resume` 复位 SWR2，再读芯片 ID 和 MICB1 寄存器。若首次通信失败，先在保持偏置关闭时重新枚举一次。只识别厂商 0217、部件 010d、编号 3。读取失败时不要跳过保护强行上电。

### 实机记录

26C62 的内核单测先选择静音输入，预热后 8,640 个样本全部为零。切到有供电的 DMIC1 后，73,920 个样本中 73,235 个非零，削波数为 0。在内核 `36ea62d4` 上，CoreAudio 设备连续打开两次，应用分别收到 104,960 和 104,448 帧，其中 95,132 和 93,865 帧非零。两次峰值分别为 1,779 和 301（满刻度 32,768）。已人工确认系统输入电平有变化。这次输入页长测打开约 292 秒，29,181 个 READ 全部完成。该版本单独采集有效，同时打开扬声器会争用通路。

双向版在同一个 GLINK 工作线程中处理两条流。沿用 R35 的 64 KiB 布局，前半只读，后半用于采集。切换方向时先收齐回包再切换图，可能有短暂静音。检查 `duplex` 的六个字段，依次是双向运行次数、上次读包数、写包数、重叠周期数、非零输入样本数、返回值。仅有两条流启动成功不足以判定通过，重叠周期数也要大于零。

- 内核 `687608a4` 在先播再录、先录再播两种顺序下分别测到 189、64 个重叠周期，均正常关停。前一版在播放中打开输入得到 0 帧，新版同一测试收到 104,448 帧。
- 同时运行 CoreAudio 输入、低音量播放和 HEVC Main10。第一次 AVPlayer 只取到 143/144 帧，缺 PTS 序号 8，驱动未报丢帧。随后两次各 144/144 帧的时间戳和像素摘要全部匹配。尚未验证通话回声消除、麦克风阵列或长时间双向通话。

日用版内核 `e2f48e23` 删除了临时的物理麦克风探测命令，只有系统音频服务的输入连接可以启动采集。重启后 `halin=1/0/0`，表示输入就绪、尚未打开。先录再播时测到 95 个重叠周期。先播再录并同时播放 Main10 时，最后一次双向运行完成 166 个输入包和 171 个输出包，重叠 162 个周期。MICB1、时钟和映射均已释放。

这版重启后的首次并发测试也出现 AVPlayer 少取帧，142/144 帧，缺 PTS 序号 2 和 12。其余帧按 PTS 对照匹配。重复播放和独立 VideoToolbox 硬解均通过 144/144 帧校验。首轮少取帧的原因待查。
