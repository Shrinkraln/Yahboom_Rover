"""Local detection: parse, NMS, letterbox, stub and factory behaviour."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
import numpy as np
import detect
from detect import (COCO80, OpenCvDetector, StubDetector, decode_jpeg,
                    detections_to_dicts, letterbox, make_detector, nms,
                    parse_yolo)


def close(a, b, tol=1e-6):
    return abs(a-b) <= tol


class ParseTest(unittest.TestCase):
    def test_coco_classes(self):
        self.assertEqual(len(COCO80), 80)
        self.assertEqual(COCO80[0], "person")
        self.assertEqual(COCO80[39], "bottle")

    def test_single_box_and_confidence(self):
        out = np.zeros((1, 84, 3), np.float32)
        out[0, :4, 0] = (.5, .5, .2, .4)      # person, score .9
        out[0, 4, 0] = .9
        out[0, :4, 1] = (.1, .1, .1, .1)      # below threshold
        out[0, 4, 1] = .3
        found = parse_yolo(out, COCO80, conf=.4, nms_threshold=.45,
                           size=640, pad=(0, 0), scale=1., shape=(640, 640))
        self.assertEqual(len(found), 1)
        d = found[0]
        self.assertEqual(d.label, "person")
        self.assertTrue(close(d.score, .9))
        self.assertTrue(close(d.x0, .4) and close(d.y0, .3))
        self.assertTrue(close(d.x1, .6) and close(d.y1, .7))

    def test_nms_dedup(self):
        out = np.zeros((1, 84, 2), np.float32)
        out[0, :4, 0] = (.5, .5, .2, .4)
        out[0, 4, 0] = .9
        out[0, :4, 1] = (.51, .51, .2, .4)    # heavily overlapping duplicate
        out[0, 4, 1] = .8
        found = parse_yolo(out, COCO80, conf=.4, nms_threshold=.45,
                           size=640, pad=(0, 0), scale=1., shape=(640, 640))
        self.assertEqual(len(found), 1)

    def test_pad_scale_unmap_and_clip(self):
        out = np.zeros((1, 84, 1), np.float32)
        out[0, :4, 0] = (.25, .25, .1, .2)    # canvas-centred small box
        out[0, 4, 0] = .7
        found = parse_yolo(out, COCO80, conf=.4, nms_threshold=.45,
                           size=640, pad=(0, 64), scale=.5, shape=(240, 320))
        d = found[0]
        self.assertTrue(close(d.x0, .8, 1e-5), d.x0)
        self.assertTrue(close(d.y0, 64/240, 1e-5), d.y0)
        self.assertEqual(d.x1, 1.0)           # 448/320 -> clipped
        self.assertEqual(d.y1, 1.0)           # 448/240 -> clipped

    def test_bad_shape_rejected(self):
        with self.assertRaises(ValueError):
            parse_yolo(np.zeros((1, 83, 1), np.float32), COCO80, shape=(640, 640))

    def test_nms_pure(self):
        boxes = np.array([[0, 0, 1, 1], [.1, .1, .9, .9], [2, 2, 3, 3]], float)
        self.assertEqual(nms(boxes, [.9, .8, .7], .45), [0, 2])

    def test_stub_detector(self):
        stub = StubDetector("person 0.9 0 0 .5 .5;bottle 0.7 .1 .1 .2 .2")
        found = stub.detect(None)
        self.assertEqual([(d.label, d.score) for d in found],
                         [("person", .9), ("bottle", .7)])
        self.assertEqual(detections_to_dicts(found)[0],
                         {"label": "person", "score": .9, "box": [0., 0., .5, .5]})
        with self.assertRaises(ValueError):
            StubDetector("person 0.9 0 0 .5")

    def test_factory(self):
        env = {"ROVER_DETECT_STUB": "person 0.9 0 0 .5 .5"}
        self.assertIsInstance(make_detector(env), StubDetector)
        env = {"ROVER_DETECT_MODEL": "/nonexistent/model.onnx"}
        with self.assertRaises(ValueError):
            make_detector(env)
        # Default path missing: unavailable, not an error — explicit config is.
        self.assertIsNone(make_detector({}))
        self.assertIsNone(make_detector({}, default_model="/nonexistent/model.onnx"))

    @unittest.skipUnless(detect.cv2 is not None, "no cv2")
    def test_decode_jpeg_and_letterbox(self):
        import cv2
        img = np.zeros((200, 400, 3), np.uint8)
        img[50:150, 150:250] = 255
        ok, buf = cv2.imencode(".jpg", img)
        self.assertTrue(ok)
        got = decode_jpeg(buf.tobytes())
        self.assertEqual(got.shape, (200, 400, 3))
        self.assertIsNone(decode_jpeg(b"not a jpeg"))
        canvas, scale, px, py = letterbox(img, 640)
        self.assertEqual(canvas.shape, (640, 640, 3))
        self.assertTrue(close(scale, 1.6))
        self.assertEqual(px, 0)
        self.assertEqual(py, 160)

    @unittest.skipUnless(detect.cv2 is not None, "no cv2")
    def test_open_cv_missing_model(self):
        with self.assertRaises(ValueError):
            OpenCvDetector("/nonexistent/model.onnx")


if __name__ == "__main__":
    unittest.main()
