#!/usr/bin/env python3
"""F9Pを生観測(UBX RXM-RAWX/RXM-SFRBX)出力に設定し、UBXストリームをファイルへ記録する。

RTKLIB convbin→rnx2rtkp で真値(PPK)を作るための rover 生データ取得用。
CFG-VALSETはRAMレイヤなので電源断で元に戻る(非破壊)。

使い方:
  python3 tools/log_rover.py --out data/rover.ubx --seconds 300 --rate-ms 1000
"""
import argparse, serial, sys, time


def ubx(cls, mid, payload=b""):
    body = bytes([cls, mid]) + len(payload).to_bytes(2, "little") + payload
    a = b = 0
    for z in body:
        a = (a + z) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + body + bytes([a, b])


# CFG-VALSET キー (little-endian U4) と値バイト数
K_RAWX_USB = 0x209102A7   # CFG-MSGOUT-UBX_RXM_RAWX_USB  (U1)  ※...A5はUART1
K_SFRBX_USB = 0x20910234  # CFG-MSGOUT-UBX_RXM_SFRBX_USB (U1)  ※...32はUART1
K_RATE_MEAS = 0x30210001  # CFG-RATE-MEAS (U2, ms)
K_RATE_NAV = 0x30210002   # CFG-RATE-NAV  (U2, cycles)
K_USBPROT_UBX = 0x10780001   # CFG-USBOUTPROT-UBX    (L) 上位ゲート: これが0だとUBXは一切出ない
K_USBPROT_RTCM = 0x10780004  # CFG-USBOUTPROT-RTCM3X (L) rover記録では不要なのでOFF


def valset(pairs, layers=0x01):
    """pairs = [(key, value_bytes), ...] -> CFG-VALSET(0x06,0x8A) フレーム。layers既定=RAM。"""
    p = bytes([0x00, layers, 0x00, 0x00])
    for key, val in pairs:
        p += key.to_bytes(4, "little") + val
    return ubx(0x06, 0x8A, p)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=38400)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--rate-ms", type=int, default=1000, help="測位レート(ms). 1000=1Hz")
    a = ap.parse_args()

    s = serial.Serial(a.port, a.baud, timeout=0.3)
    # RAWX/SFRBX を USB 出力ON + レート設定 (RAM)
    s.write(valset([
        (K_USBPROT_UBX, b"\x01"),   # まずUBX出力プロトコルを開く(最重要)
        (K_USBPROT_RTCM, b"\x00"),  # RTCM出力は切ってUBXログを汚さない
        (K_RATE_MEAS, a.rate_ms.to_bytes(2, "little")),
        (K_RATE_NAV, (1).to_bytes(2, "little")),
        (K_RAWX_USB, b"\x01"),
        (K_SFRBX_USB, b"\x01"),
    ]))
    s.flush()
    time.sleep(0.3)
    s.reset_input_buffer()

    fout = open(a.out, "wb")
    total = 0
    n_rawx = n_sfrbx = 0
    buf = bytearray()
    t0 = time.time()
    last = t0
    try:
        while time.time() - t0 < a.seconds:
            d = s.read(4096)
            if d:
                fout.write(d)
                total += len(d)
                buf += d
                # UBXフレーム走査して RXM-RAWX(0x02,0x15)/SFRBX(0x02,0x13) を数える
                i = 0
                while i < len(buf) - 8:
                    if buf[i] != 0xB5 or buf[i + 1] != 0x62:
                        i += 1
                        continue
                    ln = int.from_bytes(buf[i + 4:i + 6], "little")
                    end = i + 6 + ln + 2
                    if end > len(buf):
                        break
                    cls, mid = buf[i + 2], buf[i + 3]
                    if cls == 0x02 and mid == 0x15:
                        n_rawx += 1
                    elif cls == 0x02 and mid == 0x13:
                        n_sfrbx += 1
                    i = end
                buf = buf[i:]
            now = time.time()
            if now - last >= 5:
                el = int(now - t0)
                print(f"[t+{el:3d}s] {total/1024:7.1f} KiB  RAWX={n_rawx} SFRBX={n_sfrbx}", flush=True)
                last = now
    finally:
        fout.close()
        s.close()
    print(f"=== 記録完了: {a.out}  {total} bytes  RAWXエポック={n_rawx}  SFRBX={n_sfrbx} ===", flush=True)
    return 0 if n_rawx > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
