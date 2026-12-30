# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Check the fixed evidence table against the local, unmodified source snapshots."""
from pathlib import Path
import re
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.npu import board

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parent
PATCHES = WORKSPACE / "refs/linux-patches/patches"
XNU = ROOT / ".build/src/Gaokun3-UniXNU"
SUPPORT = XNU / "UniXNU-gaokun3/drivers/GaokunR3Support"
GAOKUN = ROOT / "board/gaokun3"


def read(path):
    if not path.is_file():
        raise unittest.SkipTest("optional local source absent: " + path.name)
    return " ".join(path.read_text(encoding="utf-8").split())


def block(dts, tag):
    start = dts.index(tag + " {") + len(tag) + 2
    depth = 1
    for i in range(start, len(dts)):
        depth += (dts[i] == "{") - (dts[i] == "}")
        if depth == 0:
            return dts[start:i]
    raise ValueError("unterminated source block")


class SourceChecks(unittest.TestCase):
    def test_controller_and_transport(self):
        soc = read(WORKSPACE / "lab/uart/sc8280xp.dtsi")
        nsp = block(soc, "remoteproc_nsp0: remoteproc@1b300000")
        refs = board.expected()
        for declaration in (
            'compatible = "' + refs["nsp0_compatible"] + '"',
            'status = "disabled"', 'memory-region = <&pil_nsp0_mem>',
            'clocks = <&rpmhcc RPMH_CXO_CLK>', 'clock-names = "xo"',
            'power-domains = <&rpmhpd SC8280XP_NSP>',
            'interconnects = <&nspa_noc MASTER_CDSP_PROC 0 &mc_virt SLAVE_EBI1 0>',
            'qcom,smem-states = <&smp2p_nsp0_out 0>',
            '<&intc GIC_SPI 578 IRQ_TYPE_EDGE_RISING>',
            'interrupt-names = "wdog", "fatal", "ready", "handover", "stop-ack"',
        ):
            self.assertIn(declaration, nsp)
        for bit in range(4):
            self.assertIn(f"<&smp2p_nsp0_in {bit} IRQ_TYPE_EDGE_RISING>", nsp)
        edge = block(nsp, "glink-edge")
        self.assertIn('label = "nsp0"', edge)
        self.assertIn('qcom,remote-pid = <5>', edge)
        self.assertIn('<&ipcc IPCC_CLIENT_CDSP IPCC_MPROC_SIGNAL_GLINK_QMP>', edge)
        rpc = block(edge, "fastrpc")
        self.assertIn('label = "cdsp"', rpc)
        self.assertIn('qcom,glink-channels = "' + board.CHANNEL + '"', rpc)
        self.assertEqual([r for r, _, _ in board.APPLICATIONS], list(range(1, 9)))
        for reg, sid, mask in board.APPLICATIONS:
            child = block(rpc, f"compute-cb@{reg}")
            self.assertIn(f"reg = <{reg}>", child)
            self.assertIn(f"iommus = <&apps_smmu 0x{sid:x} 0x{mask:04x}>", child)
        smp = block(soc, "smp2p-nsp0")
        for decl in ("qcom,smem = <94>, <432>", "qcom,remote-pid = <5>", "qcom,local-pid = <0>",
                     "<&ipcc IPCC_CLIENT_CDSP IPCC_MPROC_SIGNAL_SMP2P>"):
            self.assertIn(decl, smp)
        self.assertIn('clocks = <&xo_board_clk>', block(soc, "rpmhcc: clock-controller"))

    def test_physical_regions(self):
        text = read(WORKSPACE / "lab/uart/sc8280xp.dtsi")
        for kind, name in {"nsp0": "remoteproc_nsp0: remoteproc@1b300000", "ipcc": "ipcc: mailbox@408000",
                           "gic": "intc: interrupt-controller@17a00000", "smmu": "apps_smmu: iommu@15000000",
                           "smem": "smem_mem: smem-region@80900000", "mutex": "tcsr_mutex: hwlock@1f40000",
                           "pil": "pil_nsp0_mem: cdsp0-region@8a100000"}.items():
            data = block(text, name)
            values = re.search(r"\breg = (.*?);", data).group(1)
            regs = tuple(tuple(int(x, 0) for x in part.split()[1::2])
                         for part in re.findall(r"<([^>]+)>", values))
            if kind == "pil":
                self.assertEqual(regs, board.CARVEOUT)
                self.assertIn("no-map;", data)
            else:
                self.assertEqual(regs, board.REGIONS[kind][1])
                self.assertIn("compatible = " + ", ".join('"' + s.decode() + '"'
                              for s in board.REGIONS[kind][0]) + ";", data)
            if kind == "ipcc":
                self.assertIn("<GIC_SPI 229 IRQ_TYPE_LEVEL_HIGH>", data)

    def test_gaokun3_override_and_manifest(self):
        dts = read(WORKSPACE / "refs/linux-gaokun/dts/sc8280xp-huawei-gaokun3.dts")
        self.assertIn('compatible = "huawei,gaokun3", "qcom,sc8280xp"', dts)
        nsp = block(dts, "&remoteproc_nsp0")
        self.assertIn('firmware-name = "' + board.FW + '"', nsp)
        self.assertIn('status = "okay"', nsp)
        self.assertNotIn("&remoteproc_nsp1 {", dts)
        self.assertIn('clock-frequency = <38400000>', block(dts, "&xo_board_clk"))
        android = WORKSPACE / "refs/android_device_huawei_gaokun3"
        self.assertIn("vendor/firmware/" + board.FW + "|", read(android / "proprietary-files.txt"))
        self.assertIn("$(GAOKUN3_PROPRIETARY)/firmware/" + board.FW +
                      ":$(TARGET_COPY_OUT_RECOVERY)/root/lib/firmware/" + board.FW + " ",
                      read(android / "device.mk"))

    def test_adsp_is_a_separate_endpoint(self):
        soc = read(WORKSPACE / "lab/uart/sc8280xp.dtsi")
        adsp = block(soc, "remoteproc_adsp: remoteproc@3000000")
        self.assertIn('compatible = "qcom,sc8280xp-adsp-pas"', adsp)
        self.assertIn('label = "lpass"', adsp)
        self.assertIn("qcom,remote-pid = <2>", adsp)
        self.assertIn("IPCC_CLIENT_LPASS", adsp)
        dts = read(WORKSPACE / "refs/linux-gaokun/dts/sc8280xp-huawei-gaokun3.dts")
        override = block(dts, "&remoteproc_adsp")
        self.assertIn('firmware-name = "qcom/sc8280xp/HUAWEI/gaokun3/qcadsp8280.mbn"', override)
        self.assertNotIn(board.FW, override)
        patch = read(WORKSPACE / "refs/linux-gaokun/patch sets/recommended-pre7.2" /
                     "0001-arm64-dts-qcom-sc8280xp-Add-ADSP-FastRPC-node.patch")
        self.assertIn('qcom,glink-channels = "' + board.CHANNEL + '"', patch)
        self.assertIn('label = "adsp"', patch)

    def test_patch_scope_and_el2(self):
        policy = read(PATCHES / "dts/0043-arm64-dts-qcom-sc8280xp-Fix-fastrpc-compute-cb-nodes-for-cdsp.patch")
        self.assertIn("CDSP context banks 1 to 8 are application streams", policy)
        overlay = read(PATCHES / "el2/0008-arm64-dts-qcom-gaokun3-add-EL2-overlay-for-DSPs-Iris-SCM-and-cluster_pd.patch")
        self.assertIn("qcom,broken-reset;", block(overlay, "&remoteproc_nsp0"))
        attach = read(PATCHES / "el2/0007-remoteproc-qcom_q6v5_pas-support-qcom-broken-reset-attach-only-path-with-bounded-wait.patch")
        self.assertIn("RPROC_DETACHED", attach)
        self.assertIn("Automatic recovery", attach)

    def test_xnu_declarations_and_existing_consumers(self):
        dts = read(GAOKUN / "dts/gaokun3.dts") + read(XNU / "UniXNU-sc8280xp-common/dts/sc8280xp.dtsi")
        self.assertIn("arm,gic-v3", dts)
        self.assertNotRegex(dts, r"(?i)cdsp|fastrpc|nsp0|1b300000")
        bus = read(SUPPORT / "GaokunQcomBus.cpp")
        self.assertIn("kSpiIpcc = 229u", bus)
        self.assertIn("armcpu_spi_attach(32u + kSpiIpcc", bus)
        self.assertIn("g_clientFn[client]", bus)
        # The shared owner now attaches SPI 229. ADSP must route its own
        # LPASS callbacks through it and leave the other endpoints alone.
        ipcc = read(GAOKUN / "native/GaokunIpcc.h")
        owner = read(GAOKUN / "native/GaokunIpcc.cpp")
        audio = read(GAOKUN / "native/GaokunAdsp.cpp")
        self.assertRegex(ipcc, r"\bkIpccSpi\s*=\s*229U;")
        self.assertRegex(ipcc, r"\bkIpccIntId\s*=\s*32U\s*\+\s*kIpccSpi;")
        self.assertEqual(owner.count("armcpu_spi_attach(kIpccIntId, false, ipccIrqEntry,"), 1)
        self.assertNotIn("armcpu_spi_attach(", audio)
        self.assertIn("gaokun::ipcc::registerClient(gaokun::ipcc::kClientLpass, onAdspIpcc,", audio)
        self.assertIn("if (client != gaokun::ipcc::kClientLpass) return;", audio)
        slpi = read(SUPPORT / "GaokunSlpi.cpp")
        self.assertIn("kIpccClientSlpi = 4u", slpi)
        self.assertIn("kFrpcSmmuSid = 0x0521u", slpi)
        self.assertIn('qcom_glink_channel(g_glink, "' + board.CHANNEL + '"', slpi)
        self.assertIn("shared Stage-1 identity context bank", read(SUPPORT / "GaokunUsbXhci.cpp"))
        scm = read(SUPPORT / "qcom/QcomScm.h")
        self.assertIn("QCOM_IPCC_CLIENT_AOP 0u", scm)
        self.assertIn("QCOM_IPCC_CLIENT_LPASS 3u", scm)
        self.assertIn("QCOM_IPCC_SIGNAL_GLINK_QMP 0u", scm)
        self.assertIn("QCOM_IPCC_SIGNAL_SMP2P 2u", scm)


if __name__ == "__main__":
    unittest.main()
