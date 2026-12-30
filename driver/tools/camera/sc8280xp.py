# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline reference facts only. Source revisions and limitations in Report.md."""

SOURCES = {
    "soc_dtsi_sha256": "ee4a5f06e0864731ca258920cd679c83aa5ae84fd8dc3cf6006d8895063e812d",
    "linux_patches": "023f5d79fe81933ae336e992ff53368ea21eb1cc",
    "legacy_linux_gaokun": "1ddd1bf08a20aece79b3132863ac03f5fbd24577",
    "upstream_review": "e195a740fe8997a7f039899f10f122eb20b8f04e",
}

# lab/uart/sc8280xp.dtsi:4210-4288,4332-4415,4567-4579,5230-5238,5430-5573.
# Join by *name*, never zip camss reg and interrupt arrays together.
# Controller -> (compatible, [(name, physical base, size, GIC SPI or None)]).
CONTROLLERS = {
    "gic": (b"arm,gic-v3", [("gicd", 0x17a00000, 0x10000, None),
                            ("gicr", 0x17a60000, 0x100000, None)]),
    "camcc": (b"qcom,sc8280xp-camcc", [("camcc", 0xad00000, 0x20000, None)]),
    "cci1": (b"qcom,sc8280xp-cci", [("cci1", 0xac4b000, 0x1000, 271)]),
    "cci2": (b"qcom,sc8280xp-cci", [("cci2", 0xac4c000, 0x1000, 651)]),
    "tlmm": (b"qcom,sc8280xp-tlmm", [("tlmm", 0xf100000, 0x300000, 208)]),
    "apps_smmu": (b"qcom,sc8280xp-smmu-500", [("apps_smmu", 0x15000000, 0x100000, None)]),
    "camss": (b"qcom,sc8280xp-camss", [
        ("csiphy2", 0xac5a000, 0x2000, 479), ("csiphy3", 0xac5c000, 0x2000, 448),
        ("csiphy0", 0xac65000, 0x2000, 477), ("csiphy1", 0xac67000, 0x2000, 478),
        ("vfe0", 0xacaf000, 0x4000, 465), ("csid0", 0xacb3000, 0x1000, 464),
        ("vfe1", 0xacb6000, 0x4000, 467), ("csid1", 0xacba000, 0x1000, 466),
        ("vfe2", 0xacbd000, 0x4000, 641), ("csid2", 0xacc1000, 0x1000, 640),
        ("vfe_lite0", 0xacc4000, 0x4000, 469), ("csid0_lite", 0xacc8000, 0x1000, 468),
        ("vfe_lite1", 0xaccb000, 0x4000, 360), ("csid1_lite", 0xaccf000, 0x1000, 359),
        ("vfe_lite2", 0xacd2000, 0x4000, 761), ("csid2_lite", 0xacd6000, 0x1000, 759),
        ("vfe_lite3", 0xacd9000, 0x4000, 760), ("csid3_lite", 0xacdd000, 0x1000, 758),
        ("vfe3", 0xace0000, 0x4000, 764), ("csid3", 0xace4000, 0x1000, 762),
    ]),
}

# Same DTS:4509-4524 and 5434-5564. No context bank assignment is supplied.
SIDS = tuple(base + offset for base in (0x2000, 0x2400)
             for offset in (0, 0x20, 0x40, 0x60, 0x80, 0xe0, 0xc0, 0xa0))
MASK = 0x4e0
SMMU_SPIS = (64, 65, *range(103, 119), *range(181, 193), *range(315, 346),
             *range(395, 410), 418, 419, 412, 421, 706, 423, 424, 425,
             *range(689, 697), 410, 411, 420, 413, 422, *range(707, 712),
             414, *range(712, 716), *range(912, 889, -1))

# refs/linux-patches/patches/dts/{0004,0009,0015,0024,0029,0033,0034}
# and camera/{0046,0050}. Candidates only, no module selection or probing.
CONNECTORS = {
    "front": dict(bus="cci2/i2c@1", pins=[12, 13], phy="csiphy3", mclk=3,
                  mclk_gpio=17, reset_low=15, gate_high=44, phy_rails=["l6b", "l3b"],
                  modules={"hynix,hi846": [0x20, 24000000], "samsung,s5k4h7": [0x2d, 24000000]}),
    "rear": dict(bus="cci1/i2c@0", pins=[10, 11], phy="csiphy0", mclk=4,
                 mclk_gpio=6, reset_low=7, gate_high=92, phy_rails=["l6d", "l4d"],
                 modules={"ovti,ov13b10": [0x36, 19200000], "samsung,s5k3l6": [0x10, 24000000]}),
}

REQUIRED = {
    "gic": ("#interrupt-cells",), "tlmm": ("#gpio-cells",),
    "apps_smmu": ("#iommu-cells", "#global-interrupts", "interrupts"),
    "camcc": ("clocks", "power-domains", "required-opps"),
    "camss": ("clocks", "power-domains", "interconnects", "iommus",
              "vdd-csiphy01-0p88-supply", "vdd-csiphy01-1p2-supply",
              "vdd-csiphy23-0p88-supply", "vdd-csiphy23-1p2-supply"),
    "cci1": ("clocks", "power-domains"), "cci2": ("clocks", "power-domains"),
}
