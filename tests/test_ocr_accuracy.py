"""Tests for OCR accuracy on generated coil textures."""

from __future__ import annotations

from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

from feikong.vision.ocr import CoilOcr, OcrResult, COIL_ID_PATTERN


class TestCoilIdPattern:
    def test_valid_ids(self):
        assert COIL_ID_PATTERN.match("SG240101")
        assert COIL_ID_PATTERN.match("AB12345678")

    def test_invalid_ids(self):
        assert COIL_ID_PATTERN.match("123456") is None
        assert COIL_ID_PATTERN.match("A1234") is None
        assert COIL_ID_PATTERN.match("") is None


class TestOcrResult:
    def test_valid_coil_id(self):
        r = OcrResult(text="SG240101", confidence=0.95, raw_results=[])
        assert r.is_valid_coil_id

    def test_invalid_coil_id(self):
        r = OcrResult(text="hello world", confidence=0.5, raw_results=[])
        assert not r.is_valid_coil_id


class TestCoilOcr:
    def test_init(self):
        ocr = CoilOcr(lang="en", use_gpu=False)
        assert ocr._lang == "en"
        assert not ocr._use_gpu

    @patch("feikong.vision.ocr.PaddleOCR", create=True)
    def test_read_finds_coil_id(self, mock_paddle_cls):
        mock_reader = MagicMock()
        mock_reader.ocr.return_value = [
            [
                [[[0, 0], [100, 0], [100, 30], [0, 30]], ("SG240105", 0.92)],
                [[[0, 40], [100, 40], [100, 70], [0, 70]], ("Q235B 8.5T", 0.88)],
            ]
        ]
        mock_paddle_cls.return_value = mock_reader

        ocr = CoilOcr()
        ocr._reader = mock_reader

        fake_image = np.zeros((100, 200, 3), dtype=np.uint8)
        result = ocr.read(fake_image)

        assert result.text == "SG240105"
        assert result.confidence == 0.92
        assert result.is_valid_coil_id
