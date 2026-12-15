"""地圖包傳輸：打包 / 解包、掉包重傳、核對失敗、惡意內容。不需要 ROS 和 ESP32。"""
import io
import os
import random
import tarfile

import pytest

from car_v2v import map_xfer as M
from car_v2v import protocol as P


def make_map(d, stem='map_x', size=300_000):
    rnd = random.Random(1)
    files = {f'{stem}.pbstream': bytes(rnd.getrandbits(8) for _ in range(size)),
             f'{stem}.pgm': b'P5 2 2 255 ' + bytes(4),
             f'{stem}.yaml': f'image: {stem}.pgm\nresolution: 0.05\n'.encode(),
             f'{stem}_centerline.csv': b'x,y\n0,0\n1,0\n',
             f'{stem}_centerline_reversed.csv': b'x,y\n1,0\n0,0\n',
             'other_map.pbstream': b'not mine'}
    for n, b in files.items():
        (d / n).write_bytes(b)
    return str(d / f'{stem}.pbstream'), files


def run(tx, rx, loss=0.0, seed=0, max_t=600.0, wire=True, cap=None):
    """模擬兩端：每 10 ms 一步，封包照 loss 機率掉。回傳花了幾秒（模擬時間）。
    cap：傳送端的 ESP32 每秒最多轉送幾包，超過的排隊（跟真的一樣，送太快會延遲好幾秒才到）。"""
    fifo, credit = [], 0.0
    rnd = random.Random(seed)
    hdr = lambda t: P.Header(7, t, 1, 0, 0)  # noqa: E731
    t = 0.0

    def to_tx(st):
        if st is not None and rnd.random() >= loss:
            if wire:
                st = P.decode_radio(P.encode_radio(hdr(P.MSG_FILE_STATUS), st)).body
            tx.on_status(st, t)

    while tx.active and t < max_t:
        out = tx.poll(t)
        if cap is not None:
            fifo += out
            credit = min(1.0, credit) + cap * 0.01
            out = []
            while fifo and credit >= 1.0:
                out.append(fifo.pop(0))
                credit -= 1.0
        for body in out:
            if rnd.random() < loss:
                continue
            if wire:      # 真的經過封包編碼 / 解碼
                mt = P.MSG_FILE_OFFER if isinstance(body, P.FileOffer) else P.MSG_FILE_CHUNK
                body = P.decode_radio(P.encode_radio(hdr(mt), body)).body
            to_tx(rx.on_offer(body, t) if isinstance(body, P.FileOffer) else rx.on_chunk(body, t))
        to_tx(rx.poll(t))
        t += 0.01
    return t


def test_ids():
    assert M.map_id_of('/no/such/file') == 0 and M.file_id16('/no/such/file') == 0


def test_collect_pack_transfer(tmp_path):
    pb, files = make_map(tmp_path)
    got = M.collect_map_files(pb)
    assert [os.path.basename(f) for f in got] == [
        'map_x.pbstream', 'map_x.pgm', 'map_x.yaml', 'map_x_centerline.csv', 'map_x_centerline_reversed.csv']
    data = M.pack(got)
    tx = M.Sender(data, 'map_x', 7, rate=50.0)
    rx = M.Receiver(tmp_path / 'rx')
    seconds = run(tx, rx)
    assert tx.state == 'done' and rx.state == 'done' and tx.sent == tx.n
    assert seconds == pytest.approx(tx.n / 50.0, rel=0.15)        # 速率有照設定
    for n in rx.files:
        assert open(os.path.join(rx.dest, n), 'rb').read() == files[n]
    assert M.map_id_of(os.path.join(rx.dest, 'map_x.pbstream')) == M.map_id_of(pb) != 0
    assert not [n for n in os.listdir(tmp_path / 'rx') if n.startswith('.')]     # 沒留下暫存


@pytest.mark.parametrize('loss', [0.05, 0.3])
def test_transfer_with_packet_loss(tmp_path, loss):
    pb, files = make_map(tmp_path, size=120_000)
    data = M.pack(M.collect_map_files(pb))
    tx = M.Sender(data, 'map_x', 9, rate=200.0)
    rx = M.Receiver(tmp_path / 'rx')
    run(tx, rx, loss=loss, seed=3)
    assert tx.state == 'done' and rx.state == 'done'
    assert tx.sent > tx.n                                    # 有補送
    assert tx.sent < tx.n * (1.0 + 4 * loss)                 # 只補缺的，不是整包重來
    assert open(os.path.join(rx.dest, 'map_x.pbstream'), 'rb').read() == files['map_x.pbstream']


def test_slow_radio_does_not_cause_needless_resends(tmp_path):
    """送得比 ESP32 轉送得快（200 段/秒 對 60 包/秒）：分段在路上排隊，不能被當成掉包重送。"""
    pb, _ = make_map(tmp_path, size=100_000)
    data = M.pack(M.collect_map_files(pb))
    tx = M.Sender(data, 'map_x', 11, rate=200.0)
    rx = M.Receiver(tmp_path / 'rx')
    seconds = run(tx, rx, cap=60.0)
    assert tx.state == 'done' and rx.state == 'done'
    assert tx.sent == tx.n                                    # 沒掉包就一段都不該補送
    assert seconds < tx.n / 60.0 + 5.0


def test_resend_same_map_does_not_overwrite(tmp_path):
    pb, _ = make_map(tmp_path, size=20_000)
    data = M.pack(M.collect_map_files(pb))
    rx = M.Receiver(tmp_path / 'rx')
    run(M.Sender(data, 'map_x', 1, rate=500.0), rx)
    dest = rx.dest
    marker = os.path.join(dest, 'map_x.yaml')
    mtime = os.path.getmtime(marker)
    tx = M.Sender(data, 'map_x', 2, rate=500.0)              # 同一份再傳一次（新的 xfer_id）
    run(tx, rx)
    assert tx.state == 'done' and rx.dest == dest and os.path.getmtime(marker) == mtime


def test_peer_silent_and_reject(tmp_path):
    tx = M.Sender(b'x' * 1000, 'm', 1)
    t = 0.0
    while tx.active and t < 60:
        tx.poll(t)
        t += 0.05
    assert tx.state == 'failed' and t < 10 and '沒有回應' in tx.error
    tx = M.Sender(b'x' * 1000, 'm', 2)
    run(tx, M.Receiver(tmp_path / 'rx', enabled=False))
    assert tx.state == 'failed' and '拒絕' in tx.error
    assert not (tmp_path / 'rx').exists()


def test_corrupted_data_is_rejected(tmp_path):
    pb, _ = make_map(tmp_path, size=20_000)
    data = M.pack(M.collect_map_files(pb))
    tx = M.Sender(data, 'map_x', 5, rate=500.0)
    tx.data = data[:500] + bytes([data[500] ^ 1]) + data[501:]    # 傳輸中壞了一個 bit（SHA 是原本的）
    rx = M.Receiver(tmp_path / 'rx')
    run(tx, rx)
    assert rx.state == 'failed' and tx.state == 'failed'
    assert not (tmp_path / 'rx').exists()


def tar_of(entries):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w:xz') as tar:
        for info, content in entries:
            tar.addfile(info, io.BytesIO(content) if content is not None else None)
    return buf.getvalue()


def member(name, size=0, typ=tarfile.REGTYPE, link=''):
    i = tarfile.TarInfo(name)
    i.size, i.type, i.linkname = size, typ, link
    return i


@pytest.mark.parametrize('entries', [
    [(member('../evil.yaml', 1), b'x')],                       # 跳出資料夾
    [(member('/tmp/evil.yaml', 1), b'x')],                     # 絕對路徑
    [(member('sub/a.yaml', 1), b'x')],                         # 子資料夾
    [(member('run.sh', 1), b'x')],                             # 不允許的副檔名
    [(member('a.yaml', typ=tarfile.SYMTYPE, link='/etc/passwd'), None)],   # 符號連結
    [(member('.hidden.yaml', 1), b'x')],
    [],
])
def test_unpack_rejects_bad_archives(tmp_path, entries):
    with pytest.raises(ValueError):
        M.unpack(tar_of(entries), str(tmp_path / 'rx' / 'm'))
    assert not (tmp_path / 'rx' / 'm').exists()
    assert not os.path.exists('/tmp/evil.yaml')
    with pytest.raises(ValueError):
        M.unpack(b'not an archive', str(tmp_path / 'rx' / 'm2'))
