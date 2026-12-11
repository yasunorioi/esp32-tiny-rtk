#!/usr/bin/env python3
"""rover(UBX) + base(RTCM3) ログから RTKLIB で真値(PPK)解を作る。

手順:
  1) convbin: rover.ubx -> rover.obs / rover.nav (全GNSS混在NAV)
  2) rover.obs の TIME OF FIRST OBS を取得
  3) convbin: base.rtcm3 -> base.obs  (-tr に上記時刻を渡し週番号を確定)
  4) rnx2rtkp: static(-p3) で真値座標、kinematic(-p2) で per-epoch 解を算出

基準局 <mount> は GPS/GAL/QZSS/BeiDou MSM4 のみ(GLONASS無し)なので -sys G,E,J,C。

使い方:
  python3 tools/make_truth.py --rover data/rover_XXXX.ubx --base data/base_XXXX.rtcm3 \
      --base-ecef <baseX> <baseY> <baseZ>
"""
import argparse, os, re, subprocess, sys

BIN = os.path.join(os.path.dirname(__file__), "rtklib", "bin")
CONVBIN = os.path.join(BIN, "convbin")
RNX2RTKP = os.path.join(BIN, "rnx2rtkp")


def run(cmd):
    print("$", " ".join(cmd), flush=True)
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.stdout.strip():
        print(r.stdout.strip())
    if r.returncode != 0:
        print(r.stderr.strip(), file=sys.stderr)
        raise SystemExit(f"失敗(rc={r.returncode}): {' '.join(cmd)}")
    return r


def time_of_first_obs(obs_path):
    with open(obs_path, "r", errors="ignore") as f:
        for line in f:
            if "TIME OF FIRST OBS" in line:
                nums = line.split()[:6]
                y, mo, d, h, mi = (int(float(x)) for x in nums[:5])
                s = float(nums[5])
                return f"{y}/{mo:02d}/{d:02d} {h:02d}:{mi:02d}:{s:05.2f}"
            if "END OF HEADER" in line:
                break
    return None


def solve(label, mode, rover_obs, base_obs, nav, base_ecef, out):
    cmd = [RNX2RTKP, "-p", str(mode), "-f", "2", "-m", "15",
           "-sys", "G,E,J,C", "-v", "3.0", "-t", "-e",
           "-r", *(f"{v:.4f}" for v in base_ecef),
           "-o", out, rover_obs, base_obs, nav]
    run(cmd)
    # 解の fix/float 内訳と座標統計を集計
    fixn = floatn = other = 0
    xs, ys, zs = [], [], []
    for line in open(out, errors="ignore"):
        if line.startswith("%") or not line.strip():
            continue
        c = line.split()
        if len(c) < 6:
            continue
        q = int(c[5])  # Q列: 1=fix,2=float,5=single...
        if q == 1:
            fixn += 1
            xs.append(float(c[2])); ys.append(float(c[3])); zs.append(float(c[4]))
        elif q == 2:
            floatn += 1
        else:
            other += 1
    tot = fixn + floatn + other
    print(f"\n--- {label} (mode={mode}) ---")
    print(f"  epochs={tot}  FIX={fixn} ({100*fixn/max(tot,1):.1f}%)  FLOAT={floatn}  other={other}")
    if xs:
        mx, my, mz = sum(xs)/len(xs), sum(ys)/len(ys), sum(zs)/len(zs)
        def std(v, m): return (sum((a-m)**2 for a in v)/len(v))**0.5
        print(f"  FIX平均ECEF: {mx:.4f} {my:.4f} {mz:.4f}")
        print(f"  FIX std(m):  X={std(xs,mx):.4f} Y={std(ys,my):.4f} Z={std(zs,mz):.4f}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rover", required=True)
    ap.add_argument("--base", required=True)
    ap.add_argument("--base-ecef", nargs=3, type=float, default=None,
                    help="基準局ECEF x y z (省略時はRTCM1006/平均単独測位)")
    a = ap.parse_args()

    stem = os.path.splitext(a.rover)[0]
    rover_obs = stem + ".obs"
    nav = stem + ".nav"
    base_obs = os.path.splitext(a.base)[0] + ".obs"

    # 1) rover UBX -> RINEX
    run([CONVBIN, a.rover, "-r", "ubx", "-o", rover_obs, "-n", nav, "-v", "3.04", "-od", "-os"])
    # 2) 先頭エポック時刻
    tr = time_of_first_obs(rover_obs)
    print("rover TIME OF FIRST OBS:", tr)
    # 3) base RTCM3 -> RINEX (週番号確定のため -tr)
    bcmd = [CONVBIN, a.base, "-r", "rtcm3", "-o", base_obs, "-v", "3.04"]
    if tr:
        bcmd += ["-tr", *tr.split()]
    run(bcmd)

    base_ecef = a.base_ecef
    if base_ecef is None:
        print("base-ecef未指定: rnx2rtkpの平均単独測位を基準に使用")
    # 4) 解算出
    if base_ecef:
        solve("STATIC(真値座標)", 3, rover_obs, base_obs, nav, base_ecef, stem + "_static.pos")
        solve("KINEMATIC(per-epoch)", 2, rover_obs, base_obs, nav, base_ecef, stem + "_kinematic.pos")
    else:
        # -r無しで平均単独測位を基準に
        for label, mode, suf in [("STATIC", 3, "_static.pos"), ("KINEMATIC", 2, "_kinematic.pos")]:
            run([RNX2RTKP, "-p", str(mode), "-f", "2", "-m", "15", "-sys", "G,E,J,C",
                 "-v", "3.0", "-t", "-e", "-o", stem + suf, rover_obs, base_obs, nav])
            print(f"{label}: {stem+suf}")


if __name__ == "__main__":
    main()
