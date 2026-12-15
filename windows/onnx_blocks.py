"""用训练好的 ONNX 红块模型做检测，输出和 HSV 检测器一样的结构。

`run_task.observe` 里红块的来源可以是 HSV（默认）或这个模块；两者都返回
`{"center_px", "contour_px", "bbox_px"}`，后面的归属判断、坐标换算、策略都不用改。

ONNX 是推理格式：训练在 Colab 做，这里只加载 `.onnx`，依赖 `onnxruntime`。
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from detect_onnx import (decode, ensure_runtime_paths, letterbox, nms,
                         restore, to_input, xywh_to_xyxy)
from field_vision import HSV

LOW_CONF_RESCUE = 0.14
LOW_CONF_RED_FRACTION = 0.15


def has_red_pixels(image: np.ndarray, x1: float, y1: float, x2: float, y2: float,
                   *, min_fraction: float = LOW_CONF_RED_FRACTION) -> bool:
    """Verify a borderline ONNX box actually contains genuine red-block pixels."""
    h, w = image.shape[:2]
    ix1, iy1 = max(0, int(x1)), max(0, int(y1))
    ix2, iy2 = min(w, int(np.ceil(x2))), min(h, int(np.ceil(y2)))
    if ix2 <= ix1 or iy2 <= iy1:
        return False
    crop = image[iy1:iy2, ix1:ix2]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.bitwise_or(cv2.inRange(hsv, *HSV["red_lo"]), cv2.inRange(hsv, *HSV["red_hi"]))
    return float(cv2.countNonZero(mask)) / float(mask.size) >= min_fraction


class OnnxBlockDetector:
    def __init__(self, model_path, imgsz=(1280, 960), conf: float = 0.25,
                 iou: float = 0.5, device: str = "auto", low_conf: float = LOW_CONF_RESCUE):
        ensure_runtime_paths()
        try:
            import onnxruntime  # noqa: F401
        except ImportError as error:                            # pragma: no cover
            raise RuntimeError("需要 onnxruntime：装 .deps 或 pip install onnxruntime") from error
        import onnxruntime as ort
        path = Path(model_path)
        if not path.is_file():
            raise RuntimeError(f"找不到模型 {path}；先把 best.onnx 放到 windows/models/")
        providers = (["CUDAExecutionProvider", "CPUExecutionProvider"]
                     if device in ("auto", "gpu") else ["CPUExecutionProvider"])
        self.session = ort.InferenceSession(str(path), providers=providers)
        self.input_name = self.session.get_inputs()[0].name
        self.imgsz = (int(imgsz[0]), int(imgsz[1]))
        self._input_buf = np.empty((1, 3, self.imgsz[1], self.imgsz[0]), np.float32)
        self.conf, self.iou = float(conf), float(iou)
        self.low_conf = min(self.conf, float(low_conf))
        active = self.session.get_providers()
        self.provider = active[0] if active else "unknown"
        if device == "gpu" and "CUDAExecutionProvider" not in active:
            print("警告：CUDA 不可用，推理退回 CPU", flush=True)
        # The first call pays for CUDA context creation; keep it out of the loop.
        dummy = np.zeros((1, 3, self.imgsz[1], self.imgsz[0]), np.float32)
        for _ in range(2):
            self.session.run(None, {self.input_name: dummy})

    def detect(self, image):
        if image is None or image.size == 0:
            return []
        padded, ratio, pad = letterbox(image, self.imgsz)
        output = self.session.run(None, {self.input_name: to_input(padded, out=self._input_buf)})[0]
        boxes, scores = decode(output, self.low_conf)
        if len(boxes) == 0:
            return []
        boxes = xywh_to_xyxy(restore(boxes, ratio, pad))
        picked = nms(boxes, scores, self.iou)
        # 贴墙/暗影角落的红块置信度常在 0.15–0.25 附近抖动导致闪烁；
        # 仅当低置信度候选框内确实有明显红色像素时才挽回，不引入暗影误检。
        verified = [
            index for index in picked
            if scores[index] >= self.conf or has_red_pixels(image, *boxes[index])
        ]
        height, width = image.shape[:2]
        return boxes_to_detections(boxes, scores, verified, width, height)


def boxes_to_detections(boxes, scores, picked, width: int, height: int):
    """Turn xyxy boxes into the dicts the rest of the pipeline already understands."""
    results = []
    for index in picked:
        x1, y1, x2, y2 = (float(value) for value in boxes[index])
        x1, x2 = max(0.0, x1), min(float(width), x2)
        y1, y2 = max(0.0, y1), min(float(height), y2)
        if x2 - x1 < 3 or y2 - y1 < 3:
            continue
        centre = ((x1 + x2) / 2.0, (y1 + y2) / 2.0)
        contour = np.float32([[[x1, y1]], [[x2, y1]], [[x2, y2]], [[x1, y2]]])
        width_px, height_px = x2 - x1, y2 - y1
        results.append({
            "center_px": centre,
            "contour_px": contour,
            "bbox_px": (int(x1), int(y1), int(width_px), int(height_px)),
            # 与 HSV 检测器保持同一字段集：`filter_by_size_mm` 的等效边长按面积折算，
            # 缺 area_px 会在台架模式直接 KeyError。
            "area_px": float(width_px * height_px),
            "score": float(scores[index]),
        })
    return results


DEFAULT_MODEL = Path(__file__).resolve().parent / "models" / "red_block.onnx"


def prelabel_boxes(image, detector, min_side=6):
    """Convert model detections into editable training labels."""
    return [list(box) for item in detector.detect(image)
            if (box := item["bbox_px"])[2] >= min_side and box[3] >= min_side]


def build_detector(kind: str = "auto", model=DEFAULT_MODEL, device: str = "auto",
                   quiet: bool = False):
    """Build the block detector using the same rule everywhere.

    `auto` means "use the trained model when it exists", which is what the
    competition entry point does. Diagnostic tools must call this too, otherwise
    they show HSV results while the real run uses ONNX.

    Returns (detector, label). `detector` is None when HSV is selected, which is
    the signal callers use to fall back to `detect_calibrated_blocks`.
    """
    model = Path(model)
    if kind not in ("auto", "onnx"):
        raise ValueError("红块检测模式仅支持 auto 或 onnx")
    if kind == "auto" and not model.is_file():
        if not quiet:
            print("红块检测：HSV（未找到 ONNX 模型）", flush=True)
        return None, "HSV"
    detector = OnnxBlockDetector(model, imgsz=(1280, 960), device=device)
    if not quiet:
        print(f"红块检测：ONNX {model}（后端 {detector.provider}）", flush=True)
    return detector, f"ONNX/{detector.provider}"


class LiveBlockDetector:
    """Use the caller's HSV path if the optional model stops producing results."""

    def __init__(self, detector):
        self.detector = detector

    @property
    def provider(self):
        return self.detector.provider if self.detector is not None else "HSV"

    def detect(self, image):
        if self.detector is not None:
            try:
                return self.detector.detect(image)
            except Exception as error:
                self.detector = None
                print(f"ONNX 推理失败，已切换 HSV 红块检测：{error}", flush=True)
        return None


def build_live_detector(kind="auto", model=DEFAULT_MODEL, device="auto"):
    if kind not in ("auto", "onnx"):
        raise ValueError("红块检测模式仅支持 auto 或 onnx")
    try:
        detector, label = build_detector(kind, model, device)
    except Exception as error:
        print(f"ONNX 无法启动，使用 HSV 红块检测：{error}", flush=True)
        return None, "HSV"
    return (LiveBlockDetector(detector) if detector is not None else None), label
