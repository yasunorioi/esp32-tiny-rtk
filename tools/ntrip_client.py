#!/usr/bin/env python3
"""最小NTRIP v1クライアント。

基準局(caster)からRTCM3ストリームを取得し、
  - ファイルに保存（RTKLIB convbinでRINEX化→真値生成用）、かつ/または
  - F9Pのシリアルポートへ書き込み（F9P内蔵RTKを走らせる）
用途: python3 ntrip_client.py --host <caster-host> --port 2101 --mount <mount> \
            --out data/base.rtcm3 --seconds 300
"""
import argparse, base64, socket, sys, time


def connect(host, port, mount, user=None, pw=None, timeout=10):
    s = socket.create_connection((host, port), timeout=timeout)
    auth = ""
    if user is not None:
        token = base64.b64encode(f"{user}:{pw or ''}".encode()).decode()
        auth = f"Authorization: Basic {token}\r\n"
    req = (f"GET /{mount} HTTP/1.0\r\n"
           f"User-Agent: NTRIP claude-rtk/1.0\r\n"
           f"{auth}Accept: */*\r\nConnection: close\r\n\r\n")
    s.sendall(req.encode())
    # NTRIP v1: 1行目に "ICY 200 OK" か "HTTP/1.x 200"。ヘッダ無しで即データのcasterもある。
    s.settimeout(timeout)
    first = s.recv(1)
    head = first
    if first in (b'I', b'H', b'S'):  # ICY / HTTP / SOURCETABLE(=拒否)
        while not head.endswith(b"\r\n\r\n") and not head.endswith(b"\n\n"):
            c = s.recv(1)
            if not c:
                break
            head += c
        line0 = head.split(b"\r\n", 1)[0].decode("latin1", "ignore")
        if "SOURCETABLE" in line0:
            raise RuntimeError(f"マウント拒否(認証/名前誤り?): {line0}")
        if "200" not in line0:
            raise RuntimeError(f"NTRIP応答異常: {line0}")
        return s, b""  # ヘッダ消費済、本体はこれから
    else:
        return s, first  # ヘッダ無しで即RTCM。firstは本体の先頭バイト


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=2101)
    ap.add_argument("--mount", required=True)
    ap.add_argument("--user", default=None)
    ap.add_argument("--pw", default=None)
    ap.add_argument("--out", default=None, help="RTCM3保存先ファイル")
    ap.add_argument("--serial", default=None, help="F9Pへ中継するシリアルポート")
    ap.add_argument("--baud", type=int, default=38400)
    ap.add_argument("--seconds", type=float, default=10)
    a = ap.parse_args()

    s, lead = connect(a.host, a.port, a.mount, a.user, a.pw)
    fout = open(a.out, "wb") if a.out else None
    ser = None
    if a.serial:
        import serial
        ser = serial.Serial(a.serial, a.baud, timeout=1)

    total = 0
    msgs = {}
    buf = bytearray(lead)
    if lead:
        total += len(lead)
        if fout:
            fout.write(lead)
        if ser:
            ser.write(lead)
    s.settimeout(2)
    t0 = time.time()
    try:
        while time.time() - t0 < a.seconds:
            try:
                d = s.recv(4096)
            except socket.timeout:
                continue
            if not d:
                break
            total += len(d)
            if fout:
                fout.write(d)
            if ser:
                ser.write(d)
            buf += d
            # RTCM3メッセージ種別を数える(ヘッダ0xD3, 10bit長, 12bit msg type)
            i = 0
            while i < len(buf) - 6:
                if buf[i] != 0xD3:
                    i += 1
                    continue
                ln = ((buf[i + 1] & 0x03) << 8) | buf[i + 2]
                if i + 3 + ln + 3 > len(buf):
                    break
                mtype = (buf[i + 3] << 4) | (buf[i + 4] >> 4)
                msgs[mtype] = msgs.get(mtype, 0) + 1
                i += 3 + ln + 3
            buf = buf[i:]
    finally:
        if fout:
            fout.close()
        if ser:
            ser.close()
        s.close()
    print(f"受信 {total} bytes / {a.seconds:.0f}s = {total/max(a.seconds,1):.0f} B/s")
    print("RTCM3メッセージ種別(回数):", dict(sorted(msgs.items())))
    return 0 if total > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
