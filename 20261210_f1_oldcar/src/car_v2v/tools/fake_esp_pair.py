#!/usr/bin/env python3
"""假的 ESP32 對：不需要硬體，用兩個虛擬序列埠模擬「兩顆 ESP32 + 無線電」，測兩個 v2v_bridge 互傳。

    python3 fake_esp_pair.py [--loss 0.05] [--delay 0.010] [--cap 69]
啟動後印出兩個埠的路徑（/tmp/v2v_fake_A、/tmp/v2v_fake_B），兩個 v2v_bridge 各用 port:= 指定其中一個。
--cap：每顆每秒最多轉送幾包（實測 MicroPython 版約 69 包/秒），超過的會排隊，跟真的一樣。
"""
import argparse
import os
import pty
import random
import select
import struct
import sys
import time
import tty

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from car_v2v import protocol as P  # noqa: E402


class FakeEsp:
    def __init__(self, name, mac, link):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.path = link
        if os.path.islink(link) or os.path.exists(link):
            os.unlink(link)
        os.symlink(os.ttyname(slave), link)
        self.mac, self.name = mac, name
        self.parser = P.UsbFrameParser()
        self.channel, self.group, self.txp = 1, 7, 60
        self.peer = None
        self.tx_ok = self.rx = 0
        self.queue = []          # 等著送到空中的封包
        self.next_tx = 0.0

    def usb(self, t, payload):
        try:
            os.write(self.master, P.encode_usb(t, payload))
        except OSError:
            pass

    def info(self):
        self.usb(P.USB_INFO, struct.pack('<6sBBBB6sB', self.mac, self.channel, self.group, 1,
                                         1 if self.peer else 0, self.peer or bytes(6), self.txp))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--loss', type=float, default=0.0)
    ap.add_argument('--delay', type=float, default=0.010)
    ap.add_argument('--cap', type=float, default=69.0)
    a = ap.parse_args()
    rnd = random.Random(0)
    A = FakeEsp('A', bytes.fromhex('20D5C20EFE98'), '/tmp/v2v_fake_A')
    B = FakeEsp('B', bytes.fromhex('20D5C20F042C'), '/tmp/v2v_fake_B')
    other = {A: B, B: A}
    print(A.path, B.path, flush=True)
    air = []                 # (到達時間, 目的, 來源 mac, 封包)
    t_info = 0.0
    while True:
        r, _, _ = select.select([A.master, B.master], [], [], 0.002)
        now = time.monotonic()
        for e in (A, B):
            if e.master in r:
                try:
                    data = os.read(e.master, 4096)
                except OSError:
                    data = b''
                for t, p in e.parser.feed(data):
                    if t == P.USB_TX and 3 <= len(p) <= P.ESPNOW_MAX:
                        e.queue.append(p)
                    elif t == P.USB_CFG and len(p) >= 3:
                        e.channel, e.group, e.txp = p[0], p[1], p[2]
                        e.info()
                    elif t == P.USB_GET_INFO:
                        e.info()
            while e.queue and now >= e.next_tx:
                p = e.queue.pop(0)
                e.next_tx = max(e.next_tx, now - 0.05) + 1.0 / a.cap
                e.tx_ok += 1
                if rnd.random() >= a.loss:
                    air.append((now + a.delay, other[e], e.mac, p))
        while air and air[0][0] <= now:
            _, dst, src, p = air.pop(0)
            if p[:2] == b'V2' and p[2] == dst.group:
                dst.peer = src
                dst.rx += 1
                dst.usb(P.USB_RX, src + struct.pack('<b', -40) + p)
        if now - t_info >= 1.0:
            t_info = now
            for e in (A, B):
                e.info()
                e.usb(P.USB_STATS, struct.pack('<IIII', e.tx_ok, 0, e.rx, 0))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
