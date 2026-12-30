#!/usr/bin/env python3
"""Exercise A690 staging offline and against the builder's NativeMetal checkout."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/_lib"))
import build_nm_a690_plugin as plugin
import nm_air_a690 as air


class TestOfflineStaging(unittest.TestCase):
    def test_planner_geometry_and_both_limits(self):
        layout = """    if chip_id == ADRENO750_CHIP_ID {
    let mut tile_align_w = ADRENO740_TILE_ALIGN_W;
    let w = ADRENO740_TILE_MAX_W.min(width);
    let h = ADRENO740_TILE_MAX_H.min(height);
"""
        result = " ".join(plugin.stage_gmem_layout(layout).split())
        chip = "if chip_id == native_metal_schema::ADRENO690_CHIP_ID {"
        self.assertIn(chip + " 0x003e_0000", result)
        self.assertIn(
            f"let (mut tile_align_w, limit_w, limit_h) = {chip} "
            "(64u32, 1024u32, 1024u32) } else { "
            "(ADRENO740_TILE_ALIGN_W, ADRENO740_TILE_MAX_W, ADRENO740_TILE_MAX_H) };",
            result,
        )
        self.assertIn("else if chip_id == ADRENO750_CHIP_ID", result)
        self.assertIn("limit_w.min(width)", result)
        self.assertIn("limit_h.min(height)", result)
        with self.assertRaisesRegex(RuntimeError, "tile limit H"):
            plugin.stage_gmem_layout(layout.replace("ADRENO740_TILE_MAX_H.min(height)", "height"))

    def test_memoryless_attachment_guards(self):
        attachments = (
            ("dst.store_action = cStore;", "tex", "dst.load_action", "cStore"),
            ("rp.depth_stencil.store_action = dStore;", "dtex", "rp.depth_stencil.load_action", "dStore"),
            ("const uint32_t sLoad = nm_v2_map_load_action(stencilAtt.loadAction);", "stex", "sLoad", "sStore"),
        )
        mm = "".join(f"        {anchor}\n" for anchor, *_ in attachments)
        result = " ".join(plugin.stage_memoryless(mm).split())
        self.assertEqual(result.count("MTLStorageModeMemoryless"), 3)
        self.assertEqual(result.count("rp.render_mode = NM_RENDER_MODE_GMEM;"), 3)
        # Finding all three predicates globally is insufficient if a write escaped
        # its condition or a guard was inserted under the wrong attachment.
        for anchor, texture, load, store in attachments:
            with self.subTest(texture=texture):
                self.assertIn(
                    f"{anchor} if (!sForceSysmem && a690Sysmem && passSampleCount == 1u && "
                    f"{load} != NM_LOAD_ACTION_LOAD && "
                    f"{store} == NM_STORE_ACTION_DONT_CARE && {texture}.storageMode == MTLStorageModeMemoryless) "
                    "rp.render_mode = NM_RENDER_MODE_GMEM;",
                    result,
                )
        with self.assertRaisesRegex(RuntimeError, "memoryless tex"):
            plugin.stage_memoryless(mm + "        dst.store_action = cStore;")


class TestMemorylessAndPlannerLayout(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # An incomplete checkout or a broken symlink must still fail.
        try:
            air.NM.lstat()
        except FileNotFoundError:
            raise unittest.SkipTest("pinned NativeMetal-latest checkout not staged")

    def test_planner_uses_fd690_limits(self):
        layout = (air.NM / "rust/metal-plan/src/layout.rs").read_text(encoding="utf-8")
        result = plugin.stage_gmem_layout(layout)
        self.assertIn("0x003e_0000", result)
        self.assertIn("(64u32, 1024u32, 1024u32)", result)

    def test_stage_memoryless_attaches_gmem_request(self):
        mm = (air.NM / "objc/NativeAdrenoMetalV2/NativeAdrenoMetalV2.mm").read_text(encoding="utf-8")
        result = plugin.stage_memoryless(mm)
        self.assertEqual(result.count("MTLStorageModeMemoryless"), mm.count("MTLStorageModeMemoryless") + 3)


if __name__ == "__main__":
    unittest.main()
