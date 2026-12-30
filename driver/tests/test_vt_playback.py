# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Synthetic VP9 playback records. Exercise the real verifier without a device."""
from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import verify_vt_output as vt


def picture(n):
    return hashlib.sha256(n.to_bytes(2, "little") * 32).hexdigest()


def frame(slot, pts, pixels, scale=24):
    return f"frame={slot} time={pts}/{scale} hash={picture(pixels)}"


class Playback(unittest.TestCase):
    def check(self, rows, *, ten=False, mask="1f", surfaces=2, playback=True,
              reference=(0, 1, 2, 3), extra=()):
        info = {"streams": [{"codec_name": "vp9", "pix_fmt": "yuv420p10le" if ten else "yuv420p"}],
                "frames": [{} for _ in reference]}
        hashes = "#tb 0: 1/24\n" + "".join(
            f"0, {i}, {i}, 1, 64, {picture(n)}\n" for i, n in enumerate(reference))
        count = len(reference)
        if playback:
            proof = f"playback=1 mask={mask} frames={count} surfaces={surfaces} cancelled=0 maps=0 bytes=0"
        else:
            proof = (f"hardware=1 submitted={count} input_frames={count} decoded={count} callback_errors=0 status=0\n"
                     f"gaokun=1 mask={mask} in={count} out={count} pic={count} sessions=1 maps=0 bytes=0")
        with patch.object(vt.sp, "check_output", side_effect=[json.dumps(info), hashes]) as run:
            with redirect_stdout(io.StringIO()):
                vt.compare(Path("synthetic.mp4"), "\n".join([*rows, proof, *extra]),
                           playback=playback, require_board=not playback)
            self.assertEqual(run.call_count, 2)
            command = run.call_args.args[0]
            self.assertIn("-pix_fmt", command)
            self.assertEqual(command[command.index("-pix_fmt")+1], "p010le" if ten else "nv12")

    def setUp(self):
        self.rows = [frame(i, i, i) for i in range(4)]

    def test_pause_resume_and_replay(self):
        # No new picture while paused. On resume the time base may change.
        rows = self.rows[:2] + [frame(2, 4, 2, 48), frame(3, 6, 3, 48)]
        for ten in (False, True):
            for _ in range(2):  # fresh playback restarts at zero with the same pixels
                self.check(rows, ten=ten, mask="1f" if ten else "f")
        for pts in (0, 2):  # regression or same PTS as the pre-pause frame
            with self.subTest(pts=pts), self.assertRaises(ValueError):
                self.check(rows[:2] + [frame(2, pts, 2, 48), rows[3]])

    def test_display_order_is_not_submission_order(self):
        reordered = [frame(i, n, n) for i, n in enumerate((0, 2, 1, 3))]
        self.check(reordered, playback=False)
        self.check(list(reversed(self.rows)), playback=False)
        with self.assertRaises(ValueError):
            self.check(self.rows[:3] + [frame(1, 3, 3)], playback=False)
        with self.assertRaises(ValueError):
            self.check(reordered)
        # Sorting PTS alone must not hide a mislabelled display slot.
        with self.assertRaises(ValueError):
            self.check([frame(i, n, n) for n, i in enumerate((0, 2, 1, 3))])

    def test_stale_after_reuse(self):
        for pixels in (0, 1, 17):  # older slot, preceding picture, previous clip
            with self.subTest(pixels=pixels), self.assertRaises(ValueError):
                self.check(self.rows[:2] + [frame(2, 2, pixels), self.rows[3]], ten=True)
        # A repeating source cannot prove freshness in a moving-picture trial.
        repeat = self.rows[:2] + [frame(2, 2, 0), self.rows[3]]
        self.check(repeat, reference=(0, 1, 0, 3), playback=False)
        with self.assertRaises(ValueError):
            self.check(repeat, reference=(0, 1, 0, 3))

    def test_reuse_and_profile_evidence(self):
        self.check(self.rows, surfaces=1)
        for surfaces in (0, 4, 5):
            with self.subTest(surfaces=surfaces), self.assertRaises(ValueError):
                self.check(self.rows, surfaces=surfaces)
        with self.assertRaises(ValueError):
            self.check(self.rows, ten=True, mask="f")

    def test_malformed_or_late_frame(self):
        for rows in (self.rows[:-1], self.rows + [self.rows[0]],
                     self.rows + ["frame=4 time=4/24 hash=truncated"],
                     [frame(0, 0, 0, 0)] + self.rows[1:]):
            with self.subTest(last=rows[-1]), self.assertRaises(ValueError):
                self.check(rows)

    def test_single_playback_evidence(self):
        summary = ("finished=1 visible=1 frames=4 distinct_surfaces=2 stale=0 bad=0 "
                   "elapsed=0.24 status=1 err=0")
        rows = self.rows + [summary]
        self.check(rows)
        failed = ("finished=0 visible=0 frames=0 distinct_surfaces=0 stale=0 bad=0 "
                  "elapsed=0.01 status=2 err=1")
        for bad in ([failed, *rows], self.rows + [summary.replace("stale=0", "stale=1")],
                    self.rows + [summary.replace("surfaces=2", "surfaces=4")],
                    self.rows + [summary.replace("bad=0", "bad=1")],
                    ["hardware=0 submitted=0 input_frames=0 decoded=0 callback_errors=1 status=-1", *rows]):
            with self.subTest(lines=bad), self.assertRaises(ValueError):
                self.check(bad)
        with self.assertRaises(ValueError):
            self.check(rows, extra=["playback=1 mask=1f frames=4 surfa"])

    def test_last_slot_and_overflow(self):
        # Replay after the maximum-length trial must start a fresh history.
        rows = [frame(i, i, i) for i in range(2048)]
        self.check(rows, ten=True, reference=range(2048))
        self.check(self.rows, ten=True)
        with self.assertRaises(ValueError):
            self.check(rows[:-1] + [frame(2047, 2047, 0)], ten=True,
                       reference=[*range(2047), 0])
        with self.assertRaises(ValueError):
            self.check(rows + [frame(2048, 2048, 2048)], ten=True, reference=range(2049))


if __name__ == "__main__":
    unittest.main()
