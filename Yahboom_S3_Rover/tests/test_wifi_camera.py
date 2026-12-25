"""相机离线测试。使用真实 JPEG 和本机 HTTP，不需要 ROS 或摄像头。"""
import io
import os
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import MagicMock, patch
from urllib.error import HTTPError
from urllib.request import urlopen

from PIL import Image
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
import wifi_cam_bridge as cam


def sample():
    frame = Image.new("RGB", (32, 16), "red")
    frame.paste("blue", (16, 0, 32, 16))
    buf = io.BytesIO()
    frame.save(buf, format="JPEG", quality=95)
    return buf.getvalue()


class TestCamera(unittest.TestCase):
    def test_bgr_and_flip(self):
        w, h, pixels = cam.decode(sample(), 0)
        self.assertEqual((w, h, len(pixels)), (32, 16, 1536))
        self.assertGreater(pixels[2], 240)
        self.assertGreater(cam.decode(sample(), -1)[2][0], 240)
        self.assertGreater(cam.decode(sample(), 1)[2][0], 240)

    def test_bad_frames(self):
        for data in [b"", sample()[:-2], b"\xff\xd8junk\xff\xd9"]:
            with self.assertRaises((ValueError, OSError)):
                cam.decode(data, 0)

    def test_camera_info(self):
        frame = cam.decode(sample(), -1)
        stamp = Obj(sec=10, nanosec=40)
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "camera.yaml"
            p.write_text("image_width: 32\nimage_height: 16\ncamera_matrix:\n"
                         "  data: [20, 0, 16, 0, 20, 8, 0, 0, 1]\n")
            cal = cam.calibration(p)
            p.write_text("fx: 20\ncx: 16\ncy: 8\n")
            self.assertEqual(cal[2:], cam.calibration(p)[2:])
        img, info = cam.messages(frame, stamp, "camera_optical", cal, Obj(header=Obj()), Obj())
        self.assertEqual((img.step, img.encoding, len(img.data)), (96, "bgr8", 1536))
        self.assertEqual((info.width, info.height, info.k[0]), (32, 16, 20.0))
        self.assertIs(img.header, info.header)
        self.assertIs(info.header.stamp, stamp)
        with self.assertRaises(ValueError):
            cam.messages(frame, stamp, "cam", (640,) + cal[1:], Obj(header=Obj()), Obj())

    def test_check_is_read_only(self):
        ros, qos, sensor = MagicMock(), MagicMock(), MagicMock()
        node = ros.create_node.return_value
        node.declare_parameter.side_effect = lambda name, default: Obj(value=default)
        node.count_publishers.return_value = 1
        sensor.Image.side_effect = lambda: Obj(header=Obj())
        frames = iter([sample(), b"bad", sample(), sample(), sample()])

        def spin_once(*args, **kw):
            recv = node.create_subscription.call_args.args[2]
            recv(Obj(header=Obj(stamp=0), data=next(frames)))

        ros.spin_once.side_effect = spin_once
        with patch.dict(sys.modules, {"rclpy": ros, "rclpy.qos": qos, "sensor_msgs": MagicMock(),
                                      "sensor_msgs.msg": sensor}), patch.object(sys, "argv", ["bridge", "--check"]), \
                patch.dict(os.environ, JPEG_TOPIC="/test/camera"):
            self.assertEqual(cam.main(), 0)
        self.assertEqual(ros.spin_once.call_count, 5)
        self.assertEqual(node.create_subscription.call_args.args[1], "/test/camera")
        self.assertEqual(qos.QoSProfile.call_args.kwargs["reliability"], qos.ReliabilityPolicy.BEST_EFFORT)
        node.create_publisher.assert_not_called()

    def test_bridge_outputs(self):
        ros, qos, sensor = MagicMock(), MagicMock(), MagicMock()
        node = ros.create_node.return_value
        node.declare_parameter.side_effect = lambda name, default: Obj(value=default)
        sensor.Image.side_effect = lambda: Obj(header=Obj())
        sensor.CameraInfo.side_effect = lambda: Obj(k=[0.] * 9)
        images, infos = MagicMock(), MagicMock()
        node.create_publisher.side_effect = [images, infos]

        def spin(node):
            recv = node.create_subscription.call_args.args[2]
            recv(Obj(header=Obj(stamp=42), data=sample()))

        ros.spin.side_effect = spin
        with patch.dict(sys.modules, {"rclpy": ros, "rclpy.qos": qos, "sensor_msgs": MagicMock(),
                                      "sensor_msgs.msg": sensor}), patch.object(sys, "argv", ["bridge"]):
            self.assertEqual(cam.main(), 0)
        self.assertEqual([c.args[1] for c in node.create_publisher.call_args_list],
                         ["/image_raw", "/camera_info"])
        img = images.publish.call_args.args[0]
        info = infos.publish.call_args.args[0]
        self.assertEqual((img.header.stamp, info.header.frame_id), (42, "camera_optical"))
        self.assertEqual(info.k, [0.] * 9)
        self.assertEqual(img.encoding, "bgr8")

    def test_snapshot_alias(self):
        mocks = {k: MagicMock() for k in ("cv2", "rclpy", "rclpy.node", "rclpy.qos",
                                          "sensor_msgs", "sensor_msgs.msg")}
        mocks["rclpy.node"].Node = object
        with patch.dict(sys.modules, mocks):
            import cam_mjpeg_server as web
        with web.ThreadingHTTPServer(("127.0.0.1", 0), web.Handler) as srv:
            threading.Thread(target=srv.serve_forever, daemon=True).start()
            url = "http://127.0.0.1:%d/snapshot" % srv.server_port
            try:
                web.STATE.jpeg = sample()
                web.STATE.last_ts = time.time()
                for endpoint in (url, url + ".jpg"):
                    with urlopen(endpoint, timeout=2) as response:
                        self.assertEqual(response.read(), web.STATE.jpeg)
                web.STATE.last_ts -= 3
                with self.assertRaises(HTTPError) as err:
                    urlopen(url + ".jpg", timeout=2)
                self.assertEqual(err.exception.code, 503)
                err.exception.close()
            finally:
                srv.shutdown()


if __name__ == "__main__":
    unittest.main()
