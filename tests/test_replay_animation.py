import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

from multimodal_perception.render_replay_animation import subsample_indices, tool_tip_y, write_gif


class ReplayAnimationTests(unittest.TestCase):
    def test_ten_hertz_keeps_every_fifth_sample(self):
        idx = subsample_indices(380, source_hz=50.0, fps=10.0)
        self.assertEqual(int(idx[0]), 0)
        self.assertTrue(np.all(np.diff(idx) == 5))
        self.assertEqual(int(idx[-1]), 375)

    def test_tool_tip_drops_for_hover_contact_and_hazards(self):
        hover = tool_tip_y(0, fz=0.0, dg_mm=2.2)
        contact = tool_tip_y(1, fz=1.0, dg_mm=2.2)
        calculus = tool_tip_y(2, fz=1.0, dg_mm=2.2)
        overforce = tool_tip_y(3, fz=2.6, dg_mm=2.2)
        gingiva = tool_tip_y(3, fz=1.0, dg_mm=0.35)
        self.assertGreater(hover, contact)
        self.assertGreater(contact, calculus)
        self.assertGreater(calculus, overforce)
        self.assertGreater(overforce, gingiva)

    def test_gif_frame_count_matches_ten_hertz(self):
        n = 100
        t = np.linspace(0.4, 0.4 + (n - 1) * 0.02, n)
        gt = np.zeros(n, dtype=int)
        gt[20:50] = 1
        gt[50:80] = 2
        gt[80:] = 3
        rec = {
            "session": "session_test",
            "t": t,
            "gt": gt,
            "pred": gt.copy(),
            "fz": np.where(gt == 3, 2.6, np.where(gt == 0, 0.0, 1.0)),
            "dg": np.full(n, 2.2),
            "v_a": np.full(n, 4.0),
            "v_c": np.where(gt == 2, 2.2, 4.0),
        }
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "replay.gif"
            write_gif(rec, path, fps=10.0)
            with Image.open(path) as image:
                self.assertEqual(image.n_frames, len(subsample_indices(len(rec["t"]))))
                self.assertGreater(image.size[0], image.size[1])


if __name__ == "__main__":
    unittest.main()
