# Hardware Firmware & Proprietary Boot Blobs

This directory holds the hardware firmware blobs required at runtime by the Qualcomm SC8280XP (Adreno 690 GPU, Iris VPU2 and WCN6855 Wi-Fi) on the Huawei MateBook E Go (`gaokun3`). These files are proprietary hardware microcode redistributed from the device's stock firmware / `linux-firmware` and are **not** covered by the repository's `BSD-2-Clause-Patent` license.

## Included Firmware Blobs

| File | Size (bytes) | SHA-256 | Role |
| :--- | ---: | :--- | :--- |
| `a660_gmu.bin` | 55,252 | `8acab7b417d9ebde89a1de9ae1e2c261d352fcab122e31ecd580cec9fe2ae5e7` | Adreno 690 GMU microcode |
| `a660_sqe.fw` | 43,292 | `d222f3fe290ef0516ee0ec43082596bad2df0fcbc2e0bbb26987623cef90cf76` | Adreno 690 CP/SQE microcode |
| `qcdxkmsuc8280.mbn` | 14,392 | `9e6ba820906079f6b77653ff0f90e9db52980fe3b51ab16d0575a3612d2a78d1` | SC8280XP GPU ZAP shader |
| `qcvss8280.mbn` | 2,035,748 | `06f9ff1fb6f547055bf25b5591feb62b024dff7c9022ac4cd1c628e57f6dbd3f` | SC8280XP video subsystem firmware |
| `wcn6855/amss.bin` | 4,988,928 | `e12b23ddc4b8d2d2a10a651a5d6fdcd00f60fcae884d2cf5dad17627211fcdfd` | WCN6855 Wi-Fi AMSS firmware |
| `wcn6855/board-2.bin` | 7,237,524 | `7a82a297f446dde75c73df47443aa49970ec61b52b31cdc212cb7c39d196b1ff` | WCN6855 board calibration data |
| `wcn6855/m3.bin` | 266,684 | `0c590881870d0e6e98fc7d393ce05690e09287933b1b535e935bf5d98b77713f` | WCN6855 M3 boot firmware |
| `wcn6855/regdb.bin` | 24,310 | `e1b774b1feda4cab01f5a26089124059539fc31544ac34129dce45c8ff26d645` | WCN6855 regulatory database |

Build tools read from `firmware/` automatically (override with `GK3_FIRMWARE_DIR`).

## Runtime media firmware

| Image | Installation | Check |
| --- | --- | --- |
| `qcvss8280.mbn` | Copy the included image to `/private/var/db/gaokun-video/qcvss8280.mbn` on the tablet, owned by root and wheel, mode `0444`. | [Video startup](../board/gaokun3/VIDEO.md) requires the matching kernel and `kern.gaokun_vt_boot=2` after automatic registration. |
| [`qcadsp8280.mbn`](https://github.com/gaokun3/firmware/blob/922f5fb76687908e2971b4c8880ee4becad9c03e/firmware/qcom/sc8280xp/HUAWEI/gaokun3/qcadsp8280.mbn) | Supply this separately to `tools/build_adsp_efi.py`. The [speaker entry](../board/gaokun3/AUDIO.md) embeds it in the local EFI application. | The build checks the 12,950,508-byte image against `adsp.firmware` in [the source lock](../pins/sources.lock.toml). |

Keep generated EFI applications, private device data and the HAL binary out of source control.

## `tcblaunch.exe` (User-Supplied — Legacy Version Required)

`Gaokun3SlBounce.efi` uses Qualcomm's Secure Launch SMC interface to transition the SC8280XP from EL1 into EL2 before `DarwinBoot.efi` starts XNU. That SMC call requires an **older (legacy) version** of Microsoft's signed `tcblaunch.exe` — newer Windows 11 ARM64 builds may ship a `tcblaunch.exe` that no longer works with the EL2 bounce.

`tcblaunch.exe` is **not** committed here. Download the verified legacy binary directly from:

```text
https://github.com/gaokun3/packages/blob/main/platform/el2/tcblaunch.exe
```

Place it on the tablet's macOS EFI partition (`p5`) at `\tcblaunch.exe` or `\EFI\UniXNU\tcblaunch.exe`.
