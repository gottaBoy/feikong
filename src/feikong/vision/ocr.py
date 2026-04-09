"""PaddleOCR wrapper for reading steel coil numbers from cropped images.

Expects an input image of the coil's cylindrical side surface,
returns the recognized coil number string and confidence.
"""

from __future__ import annotations

import logging
import re
from dataclasses import dataclass
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)

COIL_ID_PATTERN = re.compile(r"[A-Z]{2}\d{6,8}")


@dataclass
class OcrResult:
    text: str
    confidence: float
    raw_results: list[tuple[str, float]]

    @property
    def is_valid_coil_id(self) -> bool:
        return bool(COIL_ID_PATTERN.match(self.text))


class CoilOcr:
    """PaddleOCR-based coil number reader."""

    def __init__(self, lang: str = "en", use_gpu: bool = False) -> None:
        self._lang = lang
        self._use_gpu = use_gpu
        self._reader = None

    def load(self) -> None:
        from paddleocr import PaddleOCR
        self._reader = PaddleOCR(
            use_angle_cls=True,
            lang=self._lang,
            use_gpu=self._use_gpu,
            show_log=False,
        )
        logger.info("PaddleOCR initialized (lang=%s, gpu=%s)", self._lang, self._use_gpu)

    def read(self, image: np.ndarray) -> OcrResult:
        """Run OCR on a cropped coil side image.

        Returns the best matching coil ID (pattern: 2 letters + 6-8 digits).
        """
        if self._reader is None:
            self.load()

        results = self._reader.ocr(image, cls=True)
        raw: list[tuple[str, float]] = []
        best_match: Optional[tuple[str, float]] = None

        for line_group in results:
            if not line_group:
                continue
            for item in line_group:
                text = item[1][0].strip().replace(" ", "")
                conf = float(item[1][1])
                raw.append((text, conf))

                match = COIL_ID_PATTERN.search(text)
                if match:
                    candidate = match.group()
                    if best_match is None or conf > best_match[1]:
                        best_match = (candidate, conf)

        if best_match:
            return OcrResult(text=best_match[0], confidence=best_match[1], raw_results=raw)

        all_text = " ".join(t for t, _ in raw)
        avg_conf = sum(c for _, c in raw) / max(len(raw), 1)
        return OcrResult(text=all_text, confidence=avg_conf, raw_results=raw)
