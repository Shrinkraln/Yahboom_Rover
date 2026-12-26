"""本地 AI 目标检测：在网关进程内对最新相机帧推理，不依赖云端。

后端可插拔：
- OpenCvDetector：cv2.dnn 加载 YOLOv8 导出格式 ONNX（无需 PyTorch）。
  模型路径用环境变量 ROVER_DETECT_MODEL，默认 models/yolov8n.onnx；
  置信度阈值 ROVER_DETECT_CONF（默认 0.4），NMS 阈值 ROVER_DETECT_NMS（默认 0.45）。
- StubDetector：离线演示与测试的固定结果，ROVER_DETECT_STUB="label score x0 y0 x1 y1; …"。

未配置模型时 make_detector() 返回 None，检测不可用但不影响网关其他功能。
坐标约定：Detection 的框为归一化 0..1 图像坐标（x0,y0 左上，x1,y1 右下）。
"""
import os
from dataclasses import dataclass, asdict
from pathlib import Path

try:
    import numpy as np
except ImportError:  # 没有 numpy 时只影响检测与解码，不阻塞导入
    np = None
try:
    import cv2
except ImportError:
    cv2 = None

# YOLOv8 默认输出的 COCO 80 类，顺序固定。
COCO80 = ("person","bicycle","car","motorcycle","airplane","bus","train","truck",
    "boat","traffic light","fire hydrant","stop sign","parking meter","bench","bird",
    "cat","dog","horse","sheep","cow","elephant","bear","zebra","giraffe","backpack",
    "umbrella","handbag","tie","suitcase","frisbee","skis","snowboard","sports ball",
    "kite","baseball bat","baseball glove","skateboard","surfboard","tennis racket",
    "bottle","wine glass","cup","fork","knife","spoon","bowl","banana","apple",
    "sandwich","orange","broccoli","carrot","hot dog","pizza","donut","cake","chair",
    "couch","potted plant","bed","dining table","toilet","tv","laptop","mouse",
    "remote","keyboard","cell phone","microwave","oven","toaster","sink","refrigerator",
    "book","clock","vase","scissors","teddy bear","hair drier","toothbrush")


@dataclass(frozen=True)
class Detection:
    label: str
    score: float
    x0: float
    y0: float
    x1: float
    y1: float


def detections_to_dicts(items):
    """Detection 列表 → JSON 可序列化字典（label, score, box）。"""
    out = []
    for d in items:
        row = asdict(d)
        row["box"] = [row.pop("x0"), row.pop("y0"), row.pop("x1"), row.pop("y1")]
        out.append(row)
    return out


def letterbox(bgr, size=640):
    """等比缩放并居中填充到 size×size，返回 (画布, 缩放, 左填充, 上填充)。"""
    if cv2 is None:
        raise ValueError("缺少 OpenCV，无法预处理图像")
    h, w = bgr.shape[:2]
    scale = min(size/w, size/h)
    nw, nh = round(w*scale), round(h*scale)
    resized = cv2.resize(bgr, (nw, nh))
    canvas = np.full((size, size, 3), 114, np.uint8)
    pad_x, pad_y = (size-nw)//2, (size-nh)//2
    canvas[pad_y:pad_y+nh, pad_x:pad_x+nw] = resized
    return canvas, scale, pad_x, pad_y


def nms(boxes, scores, threshold):
    """纯 NumPy 贪心 NMS，避免依赖 cv2.dnn。boxes 形状 (n,4)。"""
    order = list(np.argsort(scores)[::-1])
    keep = []
    while order:
        i = order.pop(0)
        keep.append(i)
        if not order:
            break
        rest = np.asarray(order)
        a = boxes[i]
        b = boxes[rest]
        xx1 = np.maximum(a[0], b[:, 0])
        yy1 = np.maximum(a[1], b[:, 1])
        xx2 = np.minimum(a[2], b[:, 2])
        yy2 = np.minimum(a[3], b[:, 3])
        inter = np.maximum(0., xx2-xx1)*np.maximum(0., yy2-yy1)
        area_a = (a[2]-a[0])*(a[3]-a[1])
        area_b = (b[:, 2]-b[:, 0])*(b[:, 3]-b[:, 1])
        iou = inter/(area_a+area_b-inter+1e-9)
        order = [j for j, v in zip(order, iou) if v <= threshold]
    return keep


def parse_yolo(out, classes=COCO80, conf=.4, nms_threshold=.45,
               size=640, pad=(0, 0), scale=1., shape=None):
    """YOLOv8 ONNX 输出 (1, 4+nc, n) → 归一化 Detection 列表。

    输出框为 cx,cy,w,h（相对输入画布）；pad/scale/size 把坐标还原到原图，
    shape=(高,宽) 用于归一化，越界截断到 0..1。
    """
    if np is None:
        raise ValueError("缺少 NumPy")
    out = np.asarray(out)
    if out.ndim != 3 or out.shape[0] != 1 or out.shape[1] != 4+len(classes):
        raise ValueError("检测输出形状与类别数不符")
    candidates = []
    for i in range(out.shape[2]):
        cls = int(np.argmax(out[0, 4:, i]))
        score = float(out[0, 4+cls, i])
        if score < conf:
            continue
        cx, cy, w, h = (float(v) for v in out[0, :4, i])
        x0 = (cx-w/2)*size-pad[0]
        y0 = (cy-h/2)*size-pad[1]
        x1 = (cx+w/2)*size-pad[0]
        y1 = (cy+h/2)*size-pad[1]
        x0, y0, x1, y1 = (v/scale for v in (x0, y0, x1, y1))
        if shape is not None:
            hh, ww = shape[:2]
            x0, x1 = x0/ww, x1/ww
            y0, y1 = y0/hh, y1/hh
        x0, y0, x1, y1 = (min(1., max(0., v)) for v in (x0, y0, x1, y1))
        candidates.append((cls, score, (x0, y0, x1, y1)))
    keep = (nms(np.asarray([c[2] for c in candidates]),
                np.asarray([c[1] for c in candidates]), nms_threshold)
            if candidates else [])
    return [Detection(classes[candidates[k][0]], candidates[k][1], *candidates[k][2])
            for k in keep]


class StubDetector:
    """离线演示与测试：对任何帧返回固定目标。spec 用 ';' 分隔五项一组。"""

    def __init__(self, spec="person 0.92 0.2 0.3 0.45 0.75"):
        self.fixed = []
        for part in spec.split(";"):
            fields = part.split()
            if not fields:
                continue
            if len(fields) != 6:
                raise ValueError("ROVER_DETECT_STUB 每项应为 label score x0 y0 x1 y1")
            label = fields[0]
            score, x0, y0, x1, y1 = map(float, fields[1:6])
            self.fixed.append(Detection(label, score, x0, y0, x1, y1))

    def detect(self, bgr):
        return list(self.fixed)


class OpenCvDetector:
    """cv2.dnn 加载 YOLOv8 ONNX。无 PyTorch 依赖，CPU 推理。"""

    def __init__(self, model, classes=COCO80, conf=.4, nms_threshold=.45, size=640):
        if cv2 is None:
            raise ValueError("缺少 OpenCV，无法加载本地检测模型")
        if np is None:
            raise ValueError("缺少 NumPy")
        path = Path(model)
        if not path.is_file():
            raise ValueError(f"本地检测模型不存在：{path}（可用 ROVER_DETECT_MODEL 指定）")
        self.classes, self.conf, self.nms_threshold, self.size = classes, conf, nms_threshold, size
        self.net = cv2.dnn.readNetFromONNX(str(path))
        if self.net.empty():
            raise ValueError(f"ONNX 模型无法加载：{path}")

    def detect(self, bgr):
        canvas, scale, pad_x, pad_y = letterbox(bgr, self.size)
        blob = cv2.dnn.blobFromImage(canvas, 1/255.0, (self.size, self.size),
                                     swapRB=True, crop=False)
        self.net.setInput(blob)
        out = self.net.forward()
        return parse_yolo(out, self.classes, self.conf, self.nms_threshold,
                          size=self.size, pad=(pad_x, pad_y), scale=scale,
                          shape=bgr.shape[:2])


def decode_jpeg(data):
    """JPEG 字节 → BGR ndarray；解码失败返回 None。"""
    if cv2 is None or np is None:
        return None
    frame = cv2.imdecode(np.frombuffer(bytes(data), np.uint8), cv2.IMREAD_COLOR)
    return frame if frame is not None else None


def make_detector(env=None, default_model="models/yolov8n.onnx"):
    """按环境变量构造检测器。

    ROVER_DETECT_STUB 优先（演示/测试）；否则 ROVER_DETECT_MODEL 或默认路径。
    显式配置的模型加载失败会抛 ValueError（配置错误要尽早暴露）；
    默认路径不存在时返回 None（未启用，不影响网关）。
    """
    env = os.environ if env is None else env
    stub = env.get("ROVER_DETECT_STUB")
    if stub:
        return StubDetector(stub)
    model = env.get("ROVER_DETECT_MODEL", default_model)
    conf = float(env.get("ROVER_DETECT_CONF", "0.4"))
    nms_threshold = float(env.get("ROVER_DETECT_NMS", "0.45"))
    try:
        return OpenCvDetector(model, conf=conf, nms_threshold=nms_threshold)
    except ValueError:
        if env.get("ROVER_DETECT_MODEL") or Path(default_model).is_file():
            raise
        return None
