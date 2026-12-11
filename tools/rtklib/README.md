# RTKLIB demo5 (真値ツール)

真値(PPK)生成に使う RTKLIB **demo5**(rtklibexplorer fork) の CUI バイナリを
`bin/` に置く。バイナリはプラットフォーム依存なのでリポジトリでは共有せず
（`.gitignore` 済み）、各環境でビルドする。

必要なバイナリ: `rnx2rtkp`, `convbin`, `str2str`

## ビルド手順 (Linux)

```sh
git clone https://github.com/rtklibexplorer/RTKLIB.git
cd RTKLIB/app/consapp
# demo5 の makefile は -lgfortran を要求するが RTKLIB は純C。
# gfortran 未導入なら各 app ディレクトリで手動リンクして回避:
#   cc *.o -lm -o rnx2rtkp
# できた rnx2rtkp / convbin / str2str を tools/rtklib/bin/ へ配置。
```

## 使い方

- 生観測収集: `python3 tools/log_rover.py --out data/rover.ubx --seconds 300`
- 基準局RTCM: `python3 tools/ntrip_client.py --host <caster-host> --port 2101 --mount <mount> --out data/base.rtcm3 --seconds 300`
- 真値生成:   `python3 tools/make_truth.py --rover data/rover.ubx --base data/base.rtcm3 --base-ecef <baseX> <baseY> <baseZ>`
