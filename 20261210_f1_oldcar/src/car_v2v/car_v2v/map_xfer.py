"""地圖包傳輸（不碰 ROS、不碰無線電，方便單獨測試）。

    傳送端 Sender：把地圖包切成分段，照速率送出；送完後問接收端還缺哪些，只補送缺的。
    接收端 Receiver：收齊後核對 SHA-256，正確才解開到新的資料夾（不會覆蓋既有檔案）。

地圖包 = 同一個檔名開頭的 .pbstream / .pgm / .yaml / *_centerline*.csv，打包成 tar.xz。
地圖指紋 map_id = .pbstream 內容的 SHA-256 前 4 bytes：兩台車載入的是不是同一份地圖，比這個數字就知道。
"""
import glob
import hashlib
import io
import os
import re
import shutil
import tarfile
import tempfile
import zlib

from . import protocol as P

MAX_PACKAGE_BYTES = 8 * 1024 * 1024       # 壓縮後上限（u16 分段數 × 232 bytes 也只到 15 MB）
MAX_UNPACKED_BYTES = 64 * 1024 * 1024
MAX_FILES = 20
ALLOWED_EXT = {'.pbstream', '.pgm', '.yaml', '.csv'}


def map_id_of(path):
    """定位用 .pbstream 的指紋（1 ~ 2^32-1）；檔案不存在回傳 0。"""
    try:
        h = hashlib.sha256()
        with open(path, 'rb') as f:
            for blk in iter(lambda: f.read(1 << 20), b''):
                h.update(blk)
    except OSError:
        return 0
    return int.from_bytes(h.digest()[:4], 'little') or 1


def file_id16(path):
    """小檔案（中心線）的 16 bit 指紋（1 ~ 65535）；檔案不存在回傳 0。"""
    try:
        with open(path, 'rb') as f:
            return (zlib.crc32(f.read()) & 0xFFFF) or 1
    except OSError:
        return 0


def collect_map_files(pbstream):
    """地圖包要帶哪些檔：跟 .pbstream 同名的 .pgm / .yaml，以及 <名稱>_centerline*.csv。"""
    pbstream = os.path.abspath(os.path.expanduser(pbstream))
    if not pbstream.endswith('.pbstream') or not os.path.isfile(pbstream):
        raise ValueError(f'找不到 .pbstream：{pbstream}')
    stem = pbstream[:-len('.pbstream')]
    files = [pbstream]
    for ext in ('.pgm', '.yaml'):
        if os.path.isfile(stem + ext):
            files.append(stem + ext)
    files += sorted(glob.glob(glob.escape(stem) + '_centerline*.csv'))
    return files


def pack(files):
    """打包成 tar.xz（只放檔名，不放資料夾路徑）。"""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w:xz') as tar:
        for f in files:
            tar.add(f, arcname=os.path.basename(f), recursive=False)
    data = buf.getvalue()
    if len(data) > MAX_PACKAGE_BYTES:
        raise ValueError(f'地圖包太大（{len(data)} bytes，上限 {MAX_PACKAGE_BYTES}）')
    return data


def safe_name(name):
    return re.sub(r'[^A-Za-z0-9._-]', '_', name)[:P.FILE_NAME_MAX] or 'map'


def unpack(data, dest_dir):
    """把收到的地圖包解開到 dest_dir（必須還不存在）。內容不合規定就丟 ValueError，什麼都不留下。"""
    parent = os.path.dirname(dest_dir)
    os.makedirs(parent, exist_ok=True)
    tmp = tempfile.mkdtemp(prefix='.rx_', dir=parent)
    try:
        with tarfile.open(fileobj=io.BytesIO(data), mode='r:xz') as tar:
            members = tar.getmembers()
            if not members or len(members) > MAX_FILES:
                raise ValueError('地圖包的檔案數不合理')
            if sum(m.size for m in members) > MAX_UNPACKED_BYTES:
                raise ValueError('地圖包解開後太大')
            names = []
            for m in members:
                n = m.name
                if (not m.isfile() or n != os.path.basename(n) or n.startswith('.')
                        or os.path.splitext(n)[1] not in ALLOWED_EXT):
                    raise ValueError(f'地圖包裡有不允許的項目：{n!r}')
                src = tar.extractfile(m)
                with open(os.path.join(tmp, n), 'wb') as out:
                    shutil.copyfileobj(src, out)
                names.append(n)
        os.rename(tmp, dest_dir)
        return sorted(names)
    except (tarfile.TarError, OSError, EOFError) as e:
        raise ValueError(f'地圖包解不開：{e}') from e
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


class Sender:
    """用法：每隔幾 ms 呼叫 poll(now) 取得要送出的 body 清單；收到 FileStatus 時呼叫 on_status()。

    state：offering（等對方回應）→ sending → verifying（問對方還缺哪些）→ done / failed
    """
    OFFER_PERIOD = 0.4
    OFFER_TIMEOUT = 8.0      # 對方一直沒回應
    SILENCE_TIMEOUT = 8.0    # 傳到一半對方沒消息
    SETTLE_S = 0.7           # 對方的收到數這麼久沒變，才認定路上沒有分段了

    def __init__(self, data, name, xfer_id, rate=35.0, chunk_size=P.FILE_CHUNK_MAX, now=0.0):
        if not data:
            raise ValueError('空的地圖包')
        self.data, self.name, self.xfer_id = data, safe_name(name), xfer_id & 0xFFFF
        self.chunk_size = chunk_size
        self.n = (len(data) + chunk_size - 1) // chunk_size
        if self.n > 0xFFFF:
            raise ValueError('地圖包太大')
        self.sha = hashlib.sha256(data).digest()
        self.rate = float(rate)
        self.state, self.error = 'offering', ''
        self.queue = list(range(self.n))[::-1]     # pop() 從最小的編號開始
        self.sent = 0                              # 送出的分段數（含補送）
        self.peer_received = 0
        self.t_start = self.t_offer = self.t_status = self.t_last = now
        self.t_offer -= self.OFFER_PERIOD
        self.tokens = 0.0
        self._settled, self._settled_t = None, now

    def offer(self):
        return P.FileOffer(self.xfer_id, len(self.data), self.n, self.chunk_size, self.sha[:16], self.name)

    @property
    def active(self):
        return self.state in ('offering', 'sending', 'verifying')

    def progress(self):
        if self.state == 'done':
            return 1.0
        return min(0.99, max(self.peer_received, self.n - len(self.queue) if self.state != 'offering' else 0)
                   / self.n)

    def fail(self, why):
        self.state, self.error = 'failed', why

    def on_status(self, st, now):
        if st.xfer_id != self.xfer_id or not self.active:
            return
        self.t_status = now
        self.peer_received = st.received
        if st.code == P.FILE_DONE:
            self.state = 'done'
        elif st.code == P.FILE_FAILED:
            self.fail('對方核對檔案失敗')
        elif st.code == P.FILE_REJECT:
            self.fail('對方拒絕接收')
        elif self.state == 'offering':
            self.state = 'sending'
            if st.received:                        # 對方已經有一部分（續傳）
                self.queue = sorted(set(st.missing), reverse=True) if st.missing else self.queue
        elif self.state == 'verifying' and st.missing:
            # 送得比 ESP32 轉送得快時，分段會在路上排隊好幾秒。對方的收到數還在增加 = 還有分段在路上，
            # 這時回報的「缺少」多半只是還沒到；等收到數連續兩次不變，才把缺的補送。
            if st.received == self._settled and now - self._settled_t >= self.SETTLE_S:
                self.queue = sorted({i for i in st.missing if i < self.n}, reverse=True)
                self.state = 'sending'
            elif st.received != self._settled:
                self._settled, self._settled_t = st.received, now

    def poll(self, now):
        out = []
        dt, self.t_last = max(0.0, now - self.t_last), now
        if self.state == 'offering':
            if now - self.t_start > self.OFFER_TIMEOUT:
                self.fail('對方沒有回應（對方的通訊節點是新版嗎？）')
            elif now - self.t_offer >= self.OFFER_PERIOD:
                self.t_offer = now
                out.append(self.offer())
        elif self.state in ('sending', 'verifying'):
            if now - self.t_status > self.SILENCE_TIMEOUT:
                self.fail('傳到一半對方沒有回應')
                return out
            if self.state == 'sending':
                self.tokens = min(4.0, self.tokens + dt * self.rate)
                while self.tokens >= 1.0 and self.queue:
                    i = self.queue.pop()
                    out.append(P.FileChunk(self.xfer_id, i,
                                           self.data[i * self.chunk_size:(i + 1) * self.chunk_size]))
                    self.tokens -= 1.0
                    self.sent += 1
                if not self.queue:
                    self.state = 'verifying'
                    self._settled, self._settled_t = None, now
                    self.t_offer = now - self.OFFER_PERIOD
            if self.state == 'verifying' and now - self.t_offer >= self.OFFER_PERIOD:
                self.t_offer = now
                out.append(self.offer())               # 「還缺哪些？」
        return out


class Receiver:
    """收到 FileOffer / FileChunk 時呼叫對應的函式，回傳要回給對方的 FileStatus（或 None）。"""
    IDLE_TIMEOUT = 10.0
    STATUS_PERIOD = 1.0

    def __init__(self, rx_dir, enabled=True):
        self.rx_dir = os.path.abspath(os.path.expanduser(rx_dir))
        self.enabled = enabled
        self.reset()
        self.last_done = None        # (xfer_id, sha16, dest)：對方重問時直接回 DONE

    def reset(self):
        self.offer = None
        self.chunks = {}
        self.state, self.error, self.dest, self.files = 'idle', '', '', []
        self.t_rx = self.t_status = 0.0

    @property
    def active(self):
        return self.state == 'receiving'

    def progress(self):
        return len(self.chunks) / self.offer.n_chunks if self.offer and self.offer.n_chunks else 0.0

    def _status(self, code, now):
        self.t_status = now
        o = self.offer
        missing = []
        if code == P.FILE_RECEIVING:
            for i in range(o.n_chunks):
                if i not in self.chunks:
                    missing.append(i)
                    if len(missing) >= P.FILE_STATUS_MAX_MISSING:
                        break
        return P.FileStatus(o.xfer_id, code, len(self.chunks), missing)

    def on_offer(self, o, now):
        if self.last_done and self.last_done[:2] == (o.xfer_id, o.sha16):
            return P.FileStatus(o.xfer_id, P.FILE_DONE, o.n_chunks, [])
        same = self.offer is not None and (self.offer.xfer_id, self.offer.sha16) == (o.xfer_id, o.sha16)
        if not same:
            ok = (self.enabled and not self.active and 0 < o.chunk_size <= P.FILE_CHUNK_MAX
                  and 0 < o.size <= MAX_PACKAGE_BYTES
                  and o.n_chunks == (o.size + o.chunk_size - 1) // o.chunk_size)
            if not ok:
                return P.FileStatus(o.xfer_id, P.FILE_REJECT, 0, [])
            self.reset()
            self.offer, self.state = o, 'receiving'
        if self.state != 'receiving':                  # 同一筆但已經失敗
            return P.FileStatus(o.xfer_id, P.FILE_FAILED, len(self.chunks), [])
        self.t_rx = now
        return self._status(P.FILE_RECEIVING, now)

    def on_chunk(self, c, now):
        o = self.offer
        if self.state != 'receiving' or c.xfer_id != o.xfer_id or c.index >= o.n_chunks:
            return None
        last = c.index == o.n_chunks - 1
        want = o.size - o.chunk_size * (o.n_chunks - 1) if last else o.chunk_size
        if len(c.data) != want:
            return None
        self.chunks[c.index] = c.data
        self.t_rx = now
        if len(self.chunks) == o.n_chunks:
            return self._finish(now)
        return None

    def _finish(self, now):
        o = self.offer
        data = b''.join(self.chunks[i] for i in range(o.n_chunks))
        sha = hashlib.sha256(data).digest()
        if sha[:16] != o.sha16:
            self.state, self.error = 'failed', '檔案核對失敗（SHA-256 不符）'
            return self._status(P.FILE_FAILED, now)
        dest = os.path.join(self.rx_dir, f'{safe_name(o.name)}_{sha[:4].hex()}')
        try:
            self.files = sorted(os.listdir(dest)) if os.path.isdir(dest) else unpack(data, dest)
        except (ValueError, OSError) as e:
            self.state, self.error = 'failed', str(e)
            return self._status(P.FILE_FAILED, now)
        self.state, self.dest = 'done', dest
        self.last_done = (o.xfer_id, o.sha16, dest)
        return self._status(P.FILE_DONE, now)

    def poll(self, now):
        """定時呼叫：傳輸中每秒回報一次進度；太久沒收到資料就放棄。"""
        if self.state != 'receiving':
            return None
        if now - self.t_rx > self.IDLE_TIMEOUT:
            self.state, self.error = 'failed', '傳到一半對方沒有再送資料'
            return None
        if now - self.t_status >= self.STATUS_PERIOD:
            return self._status(P.FILE_RECEIVING, now)
        return None
