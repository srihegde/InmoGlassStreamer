import numpy as np
import pytest
from PIL import Image

from h264 import encode_pngs, group_access_units, split_nal_units

SC4 = b"\x00\x00\x00\x01"
SC3 = b"\x00\x00\x01"


def nal(type_, body=b"\x11\x22", start_code=SC4):
    return start_code + bytes([0x60 | type_]) + body


def test_split_nal_units_handles_3_and_4_byte_start_codes():
    a = nal(9, b"\xf0", SC4)
    b = nal(7, b"\x42\x00\x1e", SC3)
    c = nal(5, b"\x88\x84\x00\x55", SC4)

    assert split_nal_units(a + b + c) == [a, b, c]


def test_split_nal_units_of_empty_input():
    assert split_nal_units(b"") == []


def test_group_access_units():
    aud, sps, pps, sei = nal(9, b"\xf0"), nal(7, b"\x01"), nal(8, b"\x02"), nal(6, b"\x03")
    idr, p = nal(5, b"\x88\x84"), nal(1, b"\x9a\x02", SC3)

    codec_config, frames = group_access_units([aud, sps, pps, sei, idr, aud, p])

    assert codec_config == SC4 + sps[4:] + SC4 + pps[4:]
    assert frames == [(True, idr), (False, p)]


def test_group_access_units_normalises_parameter_set_start_codes():
    sps, pps = nal(7, b"\x01", SC3), nal(8, b"\x02", SC3)

    codec_config, _ = group_access_units([nal(9, b"\xf0"), sps, pps, nal(5)])

    assert codec_config == SC4 + sps[3:] + SC4 + pps[3:]


def test_group_access_units_keeps_every_slice_of_a_frame():
    slices = [nal(1, b"\x01"), nal(1, b"\x02")]

    _, frames = group_access_units([nal(9), nal(7), nal(8), nal(5), nal(9), *slices])

    assert frames[1] == (False, b"".join(slices))


def test_group_access_units_requires_parameter_sets():
    with pytest.raises(ValueError):
        group_access_units([nal(9), nal(5)])


def test_encode_pngs_one_unit_per_frame(tmp_path):
    rng = np.random.default_rng(0)
    pngs = []
    for i in range(10):
        pixels = rng.integers(0, 256, (48, 64, 3), dtype=np.uint8)
        path = tmp_path / f"img{i}.png"
        Image.fromarray(pixels).save(path)
        pngs.append(path)

    codec_config, frames = encode_pngs(pngs, 64, 48, 30, 200_000, tmp_path / "work")

    assert len(frames) == 10
    assert frames[0][0] is True
    assert all(isinstance(data, bytes) and data for _, data in frames)
    assert codec_config.startswith(SC4)
    assert [n[4] & 0x1F for n in split_nal_units(codec_config)] == [7, 8]


def test_encode_pngs_failure_is_reported(tmp_path):
    with pytest.raises(RuntimeError):
        encode_pngs([tmp_path / "missing.png"], 64, 48, 30, 200_000, tmp_path / "work")
