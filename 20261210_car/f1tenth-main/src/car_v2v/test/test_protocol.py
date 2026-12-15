import math

import numpy as np

from car_v2v import protocol as P
from car_v2v.track import Track


def test_crc_known_value():
    assert P.crc16_ccitt(b'123456789') == 0x29B1   # CRC-16/CCITT-FALSE 標準檢查值


def test_usb_roundtrip_with_noise_and_split():
    f1 = P.encode_usb(P.USB_TX, b'hello')
    f2 = P.encode_usb(P.USB_INFO, bytes(17))
    bad = bytearray(P.encode_usb(P.USB_TX, b'xx'))
    bad[-1] ^= 0xFF
    stream = b'\x00\xAA garbage' + f1 + bytes(bad) + f2
    p = P.UsbFrameParser()
    out = []
    for i in range(0, len(stream), 3):      # 故意切碎餵進去
        out += p.feed(stream[i:i + 3])
    assert out == [(P.USB_TX, b'hello'), (P.USB_INFO, bytes(17))]
    assert p.crc_errors == 1


def test_radio_state_roundtrip():
    h = P.Header(7, P.MSG_STATE, 42, 65535, 123456)
    st = P.State(1.5, -2.25, 0.5, 3.0, 10.0, -0.2, 3, 1, P.FLAG_POSE_VALID | P.FLAG_TRACK_VALID)
    raw = P.encode_radio(h, st)
    assert raw[:3] == b'V2\x07'           # 韌體只看這 3 bytes
    assert len(raw) == 47 and len(raw) <= P.ESPNOW_MAX      # 12 header + 28 + 7 延伸欄位
    pkt = P.decode_radio(raw)
    assert pkt.header.car_id == 42 and pkt.header.seq == 65535
    assert math.isclose(pkt.body.x, 1.5) and pkt.body.lap == 3 and pkt.body.state == 1


def test_ping_pong_and_bad_input():
    raw = P.encode_radio(P.Header(7, P.MSG_PONG, 1, 0, 5), P.Pong(9, 77))
    assert P.decode_radio(raw).body == P.Pong(9, 77)
    assert P.decode_radio(b'xx') is None
    assert P.decode_radio(b'XX' + raw[2:]) is None


def test_seq_gap_wraparound():
    assert P.seq_gap(10, 11) == 0
    assert P.seq_gap(10, 13) == 2
    assert P.seq_gap(65535, 0) == 0


def test_track_projection_square():
    # 4m x 2m 逆時針矩形
    xy = np.array([[0, 0], [4, 0], [4, 2], [0, 2]], dtype=float)
    tr = Track(xy)
    assert math.isclose(tr.length, 12.0)
    s, d, _ = tr.project(1.0, 0.3)          # 下邊、偏左（賽道內側）
    assert math.isclose(s, 1.0) and math.isclose(d, 0.3)
    s, d, _ = tr.project(4.2, 1.0)          # 右邊、偏外側 = 右邊 = 負
    assert math.isclose(s, 5.0) and math.isclose(d, -0.2)
    assert math.isclose(tr.gap(11.0, 1.0), 2.0)    # 跨過起點，對方在前 2m
    assert math.isclose(tr.gap(1.0, 11.0), -2.0)


def test_text_roundtrip_and_utf8_clip():
    h = P.Header(7, P.MSG_TEXT, 3, 1, 0)
    pkt = P.decode_radio(P.encode_radio(h, P.Text(42, '你好 hello')))
    assert pkt.body == P.Text(42, '你好 hello')
    long = '超' * 200                      # 600 bytes，要截到 234 bytes 以內且不切壞字
    raw = P.encode_radio(h, P.Text(1, long))
    assert len(raw) <= P.ESPNOW_MAX
    assert set(P.decode_radio(raw).body.text) == {'超'}
    ack = P.decode_radio(P.encode_radio(P.Header(7, P.MSG_TEXT_ACK, 3, 0, 0), P.TextAck(42)))
    assert ack.body == P.TextAck(42)


def test_state_extension_and_old_version_compat():
    h = P.Header(7, P.MSG_STATE, 42, 1, 0)
    raw = P.encode_radio(h, P.State(1.0, 2.0, 0.1, 0.5, pose_age_ms=999, map_id=0xDEADBEEF, cl_id=0x1234))
    st = P.decode_radio(raw).body
    assert (st.pose_age_ms, st.map_id, st.cl_id, st.has_ext) == (255, 0xDEADBEEF, 0x1234, True)
    # 舊版送來的封包只有 40 bytes：照樣解得開，延伸欄位是 0
    old = P.decode_radio(raw[:40]).body
    assert math.isclose(old.x, 1.0) and math.isclose(old.v, 0.5)
    assert (old.pose_age_ms, old.map_id, old.cl_id, old.has_ext) == (0, 0, 0, False)
    # 舊版的解法是只讀前 28 bytes，多出來的 7 bytes 不影響
    import struct
    assert struct.Struct('<ffffffHBB').unpack_from(raw[12:])[0] == 1.0


def test_file_messages_roundtrip():
    h = lambda t: P.Header(7, t, 1, 0, 0)  # noqa: E731
    o = P.FileOffer(513, 1_000_000, 4311, 232, bytes(range(16)), 'map_20261203_1500')
    assert P.decode_radio(P.encode_radio(h(P.MSG_FILE_OFFER), o)).body == o
    c = P.FileChunk(513, 4310, bytes(range(232)))
    raw = P.encode_radio(h(P.MSG_FILE_CHUNK), c)
    assert len(raw) == P.ESPNOW_MAX and P.decode_radio(raw).body == c
    s = P.FileStatus(513, P.FILE_RECEIVING, 77, list(range(500)))
    raw = P.encode_radio(h(P.MSG_FILE_STATUS), s)
    assert len(raw) <= P.ESPNOW_MAX
    assert P.decode_radio(raw).body.missing == list(range(P.FILE_STATUS_MAX_MISSING))
