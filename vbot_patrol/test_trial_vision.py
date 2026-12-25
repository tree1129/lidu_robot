#!/usr/bin/env python3
"""Check proposal tracking, model order, camera-space coordinates and no generic red alerts."""

from io import BytesIO
from unittest import TestCase, skipUnless
from unittest.mock import patch

try:
    import numpy as np
    from PIL import Image

    import trial_vision as trial
except ImportError:
    trial = None


@skipUnless(trial is not None, "视觉依赖不可用")
class TestTrial(TestCase):
    def test_original_vectors_preserved(self):
        old = np.load(trial.vision.MODELS / "labels.npy", allow_pickle=False)
        bank = np.load(trial.LABELS, allow_pickle=False)
        trial.validate(bank)
        a = b = 0
        for g, n in zip(trial.vision.GROUPS, trial.LENGTHS):
            np.testing.assert_array_equal(old[a : a + len(g)], bank[b : b + len(g)])
            a += len(g)
            b += n
        self.assertRaises(ValueError, trial.validate, bank[:-1])

    def test_crop_follows_content_and_stays_inside(self):
        im = Image.new("RGB", (800, 400), "gray")
        self.assertIsNone(trial.proposal(im))
        for x in (0, 200, 700, 775):
            sample = im.copy()
            sample.paste("red", (x, 160, x + 25, 190))
            kind, (left, top, right, bottom) = trial.proposal(sample)
            self.assertEqual(kind, "red")
            self.assertTrue(
                0 <= left <= x < right <= 800 and 0 <= top <= 160 < bottom <= 400
            )
        im.paste("black", (380, 205, 410, 232))
        self.assertEqual(trial.proposal(im)[0], "dark")

    def test_roi_needs_content_classifier_and_correct_box(self):
        im = Image.new("RGB", (500, 320), "gray")
        im.paste("red", (40, 130, 70, 157))
        buf = BytesIO()
        im.save(buf, format="BMP")
        d = trial.Detector.__new__(trial.Detector)
        for category, usable, expected in (
            ("正常环境", True, False),
            ("火情模拟", False, False),
            ("火情模拟", True, True),
        ):
            result = {"category": category, "usable": usable, "score": 0.43}
            with patch.object(
                trial.vision.Detector, "detect", side_effect=[[], [result]]
            ):
                hits = d.detect(buf.getvalue())
            self.assertEqual(bool(hits), expected)
            if hits:
                self.assertEqual(hits[0]["size"], im.size)
                self.assertEqual(hits[0]["region"], trial.proposal(im)[1])
                self.assertEqual(hits[0]["score"], 0.43)

    def test_blank_not_usable(self):
        buf = BytesIO()
        Image.new("RGB", (540, 300), "black").save(buf, format="JPEG")
        hits = trial.Detector().detect(buf.getvalue())
        self.assertTrue(hits)
        self.assertFalse(any(h["usable"] for h in hits))
        self.assertEqual(
            set(hits[0]), {"category", "usable", "score", "size", "region", "quality"}
        )
