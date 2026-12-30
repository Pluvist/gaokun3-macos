# 按 GiB 生成 Shared.raw

在 Mac 上准备好 [26C62 IPSW](../REPRODUCE.md)，首次使用先在仓库根目录执行 `make fetch`。把 IPSW 放到 `.build/ipsw/UniversalMac_27.3_26C62_Restore.ipsw`，或用 `--ipsw` 指定文件路径。

在终端执行以下命令，生成 **64 GiB** 镜像。

```bash
python3 tools/make_shared_apfs.py --gib 64
```

- 改末尾的数字即可换容量，例如 `--gib 48`、`--gib 96`、`--gib 128`。只接受整数 GiB，最小 22，省略时默认 36。四个 APFS 卷共享这份总容量。
- 默认按提示设置管理员密码。希望首次开机再创建账号时，追加 `--no-user`。
- 默认输出 `.build/26C62/Shared.raw` 和 `.build/26C62/layout.json`。重新生成会替换同名文件，需要保留旧镜像时请先备份这两个文件。

**直接写入内置分区时**，目标 `macOS` 分区的字节数要等于 `GiB × 1,073,741,824`。生成时追加 `--store-guid "$STORE_GUID"`，其中 `STORE_GUID` 是该分区的 GPT PARTUUID。工具不会自动读取平板的分区标识，也不会调整分区大小。更换镜像后按[构建指南第 3 节](../REPRODUCE.md)重新构建配套内核、ADT 和 `System.vroot`。

**用作[外置试启动盘](../docs/USB-TRIAL-BOOT.md)时**，把完整的 `Shared.raw` 作为文件放在 exFAT 根目录，分区容量要大于镜像大小。保留镜像生成的 `store_guid`，无需指定外置 exFAT 分区的 PARTUUID。64 GiB 镜像已在平板左右两个 USB-C 接口分别启动成功。
