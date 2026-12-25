import numpy as np
import pytest

from simtofly_thermal_diagnosis.camera.tc001_decoder import Tc001Decoder
from simtofly_thermal_diagnosis.camera.frame_buffer import FrameBuffer


def make_raw_frame(temperature_c=25.0):
    decoder = Tc001Decoder()
    raw = np.zeros((decoder.COMPOSITE_HEIGHT, decoder.WIDTH, 2), dtype=np.uint8)
    # Neutral YUYV visible section: Y=100, U=128, Y=100, V=128.
    raw[:decoder.SECTION_HEIGHT, :, 0] = 100
    raw[:decoder.SECTION_HEIGHT, :, 1] = 128
    raw_values = np.full(
        (decoder.SECTION_HEIGHT, decoder.WIDTH),
        round((temperature_c + 273.15) * 64),
        dtype="<u2",
    )
    raw[decoder.SECTION_HEIGHT:] = raw_values.view(np.uint8).reshape(
        decoder.SECTION_HEIGHT, decoder.WIDTH, 2
    )
    return raw


def test_tc001_decoder_splits_and_converts_temperature():
    decoded = Tc001Decoder().decode(make_raw_frame(25.0), frame_index=7, timestamp=12.5)
    assert decoded.visible_bgr.shape == (512, 640, 3)
    assert decoded.thermal_raw.shape == (512, 640)
    assert decoded.thermal_frame.temperature_c.mean() == pytest.approx(25.0, abs=0.01)
    assert decoded.thermal_frame.frame_id == "tc001_00000007"
    assert decoded.thermal_frame.timestamp == 12.5


def test_tc001_decoder_rejects_wrong_shape():
    with pytest.raises(ValueError, match="Expected raw YUYV frame shape"):
        Tc001Decoder().decode(np.zeros((512, 640, 3), dtype=np.uint8))


def test_tc001_decoder_rejects_wrong_byte_count():
    with pytest.raises(ValueError, match="Expected"):
        Tc001Decoder().decode(np.zeros(100, dtype=np.uint8))


def test_frame_buffer_counts_duplicate_but_retains_frames():
    decoder = Tc001Decoder()
    raw = make_raw_frame()
    first = decoder.decode(raw, frame_index=0, timestamp=1.0)
    second = decoder.decode(raw.copy(), frame_index=1, timestamp=2.0)
    buffer = FrameBuffer(capacity=2)
    assert buffer.push(first, raw) is True
    assert buffer.push(second, raw.copy()) is False
    assert buffer.snapshot() == {
        "buffered_frames": 2,
        "total_frames": 2,
        "duplicate_frames": 1,
    }
    assert buffer.latest().frame_index == 1
