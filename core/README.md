# core/ — 超軽量RTKエンジン

ESP32向け10Hz RTKの計算コア。**移植性C99・動的確保なし・固定サイズ**で、
ホストPC（`make test`）でもESP32 firmwareでもそのままリンクできる。
Arduino/ESP-IDF 依存はゼロ。

## 開発マイルストーン
| tag | 内容 | FIX率(静的5分, 対RTKLIB真値) |
|---|---|---|
| `v0.1-f9p-rtk` | F9P 2周波(L1/L2)でEKF+LAMBDA→cm級FIX | 70%(水平7mm/鉛直19mm) |
| **`v0.2-triple-freq`** | **mosaic-X5 3周波(L1/L2/L5)＋部分アンビ解決** | **NF=3 96.4%(水平6mm/鉛直23mm)＝RTKLIB同等** |

次の線: **EWLカスケードによる瞬時/kinematic fix**（静的FIX率は天井のため。下記ロードマップ）。

## モジュール
| ファイル | 役割 | 実装状況 |
|---|---|---|
| `rtk_types.h` | 定数・型（観測/暦/解/設定）。NFREQ=3(L1/L2/L5) | ✅ |
| `rtk_math.{h,c}` | 固定サイズ線形代数・WGS84測地変換 | ✅ |
| `rtk_sat.{h,c}` | 衛星ID/周波数(L1/L2/L5)・放送暦→位置/時計・仰角方位角 | ✅ |
| `rtk_obs.{h,c}` | 観測マッチング・参照衛星選択 | ✅ |
| `rtk_amb.{h,c}` | 整数アンビギュイティ解決（LAMBDA法） | ✅ |
| `rtk.{h,c}` | エンジン本体（EKF→DD→LAMBDA→部分AR→FIX） | ✅ |

## 現在の解法
1. **SPP**：符号擬似距離の重み付き最小二乗で rover 概位置。
2. **DD**：rover/base 共通衛星×周波数(最大3)、システム毎に最大仰角を参照衛星(ヒステリシス)。
3. **EKF**：状態=`[rover ECEF]+[単一差分アンビ B^s(sat×freq)]`。アンビをエポック跨ぎ保持・
   先鋭化（スリップは受信機LLI＋GF/MW独立検出で再初期化）。観測更新時に DD=B^s-B^ref を合成。
   ※rover/base の秒端数ずれ対策で base レンジは base 時刻の衛星位置で計算（怠るとFIX不能）。
4. **部分アンビ解決(partial AR)**：全DDで比検定→通らなければ float分散最大のDDから1本ずつ
   落として再探索、通る最大部分集合をfix。疎なL5や偏った衛星が全体を道連れにするのを防ぐ。
   安全ガード: `MIN_FIXDD`(小部分集合の誤整数防止) ＋ fix後位相残差検証。

混合精度: 絶対量/状態はdouble、共分散は`fp_t`(既定double, 下記理由)。GLONASS無し(GPS/GAL/QZS)。

## ベンチマーク（5分静的・対RTKLIB真値、`eval/eval_rtk`）
| 構成 | FIX率 | 水平/鉛直RMS | 偽FIX |
|---|---|---|---|
| NF=2 (L1/L2) | 95.1% | 4/14mm | 0 |
| NF=3 (L1/L2/L5) | **96.4%** | 6/23mm | 0 |
全構成cm級・偽FIX0。残り数%は取得直後の初期エポックで本質的にfix不能(収束前)。
`NF`/`BDS`/`RTK_STATIC`/`INSTANT`/`CSDET` env で周波数数・BeiDou・静的/瞬時・GF/MWスリップ検出を切替評価できる。

## 設計上の要点（実測で確定した制約）
- **コード一致が肝**: ローバー(Septentrio)はL2 P(Y)=C2W中心、基準局(Trimble)はL2C=C2X中心。
  同一周波数でcivilコード(L2C/L5)を優先選択しないとDDが形成されずFIX率が落ちる(eval側で対応)。
- **「球数ありゃいい」ではない**: 放送軌道/受信機間バイアスで残差が大きい衛星(BeiDou B1I等)を
  素朴に足すとfixを道連れに潰す。part ARで質の悪い分を切るのが効く。
- **サイクルスリップ検出(GF/MW, 既定OFF)**: 受信機LLIは取りこぼすので、単一差分の geometry-free 位相
  (GF=λ0·L0−λf·Lf) と Melbourne-Wübbena WLアンビ(MW)を衛星毎に追跡し一次差分で独立検出(`opt.slip_gfmw=1`,
  eval は `CSDET=1`)。肝は**共通モード除去**: 基準局の一斉位相調整/電離層ドリフトは全衛星に同程度乗りDDで
  相殺される(=実スリップではない)→エポック毎に全衛星の中央値を引き、残差がしきい(`THRES_GF`/`THRES_MW`,-D可)を
  超えた衛星だけ再初期化。これを怠ると全衛星一斉誤検出でFIX率が半減(74%→48%)した。LLIが取りこぼす
  再補足級スリップ(実測: MW残差>50cyc)を捕捉し偽FIXへの保険になるが、**静止実データでは比検定/残差検証と
  役割が重複し効果は中立〜僅減(74.3%→73.0%, 偽FIX0は不変)なので既定OFF**。本命は3周波kinematic/瞬時fix
  (下記EWL)での誤整数防止。
- **時刻同期は致命的**: `-DNO_TIME_SYNC`(base時刻の衛星位置を使わない)で **FIX 0%**。
- **EKF観測更新は逐次スカラ**: 一括更新(m×m イノベーション共分散Sの逆行列)を観測1本ずつの逐次更新
  (S_i=hPhᵀ+R_i で割るだけ)に置換。対角R前提では一括と数学的に同値(FIX率完全一致で確認)だが、
  **悪条件のS⁻¹を回避・O(m³)と m×m作業行列(数十KB)が消滅**→`rtk.o` bss 262KB→**114.6KB(−147KB)**。
- **現状doubleが必須(fp32は未達)**: `-DRTK_FP_FLOAT`で float化するとFIX 0%に崩壊。逐次化＋UD分解
  (Bierman)でも kinematic0.7%/静的10.7%止まり。根本原因=**毎エポックPを一から分解する限り**、
  収束アンビ分散~1e-4cycle²に対し float(7桁)の丸め誤差≈P大項900×1e-7≈1e-4=同オーダーで小ピボットが
  埋もれる。正攻法は**持続UD(Thornton時間更新でU,Dを作り直さず伝播)**＝remap再設計要(下記ロードマップ)。
- **メモリ(ESP32)**: 静的bss ∝ MAXAMB²。MAXAMB=32で内蔵RAM(~320KB)に余裕(逐次化後`rtk.o` bss 114.6KB)。
  3周波+part ARでQsub/asub追加(+MAXAMB²)。GF/MWスリップ検出の履歴(衛星×band)で+約17KB
  (`sizeof(rtk_t)` 18KB)。3周波運用のMAXAMB/bss再測は要。`-DMAXAMB=`で調律。

## ロードマップ（研究課題）
- **【次の線】EWLカスケードで瞬時/kinematic fix**: 現エンジンの瞬時(単エポック)fixは0%＝96.4%は
  全てEKF時間相関の収束依存。EWL(L2−L5, λ5.86m)はMelbourne-Wübbene(幾何フリー)で**float位置に
  依らず瞬時に整数化できる**(premise実測: slip無しでstd0.035cyc)。TCARブートストラップ
  (EWL整数→EWL搬送波で位置粗決め→WL λ0.86m→L1 λ0.19m)で瞬時fixを作る。肝はクロス受信機の
  コード差バイアス(WL frac最大0.47cyc)の校正。
- **BeiDou**: B1I単周波では偏りで逆効果。基準局をBDS-L5(B2a)対応機に更新後に3周波で再評価。
- **fp32化→S3 SIMD**: 逐次スカラ化(済)の次は**持続UDフィルタ**でfp32を成立させ、S3の128bit fp32 SIMD
  (esp-dsp dspm系, 4×float/命令)で核をベクタ化。要: Pを持たずU(単位上三角)+D(対角)を状態化し、
  remap(状態の動的増減/並べ替え)とプロセスノイズ付加(Thornton/MWGS)をUD上で行う。効果はS3実機で測定。
- **さらなる軽量化**: LAMBDA探索打ち切り、次元削減、(持続UDが入れば)fp32固定でのメモリ半減。
- 対流圏/電離層モデル(短基線では小)、GLONASS、FIX解のhold還元。

## ビルド & テスト（ホスト）
```sh
cd core && make test      # スモークテスト（測地/行列/衛星ID/Kepler）
cd core && make           # libcore.a を生成
cd eval && make           # 実データ評価ドライバ(eval_rtk, diag_dd)
```
評価の運用・データ取得・真値生成の手順は `eval/` と開発メモを参照。
