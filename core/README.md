# core/ — 超軽量RTKエンジン

ESP32向け10Hz RTKの計算コア。**移植性C99・動的確保なし・固定サイズ**で、
ホストPC（`make test`）でもESP32 firmwareでもそのままリンクできる。
Arduino/ESP-IDF 依存はゼロ。

## モジュール
| ファイル | 役割 | 実装状況 |
|---|---|---|
| `rtk_types.h` | 定数・型（観測/暦/解/設定） | ✅ |
| `rtk_math.{h,c}` | 固定サイズ線形代数・WGS84測地変換 | ✅ 完全 |
| `rtk_sat.{h,c}` | 衛星ID/周波数・放送暦→衛星位置/時計・仰角方位角 | ✅ 完全 |
| `rtk_obs.{h,c}` | 観測マッチング・参照衛星選択 | ✅ |
| `rtk_amb.{h,c}` | 整数アンビギュイティ解決（LAMBDA） | ✅ |
| `rtk.{h,c}` | エンジン本体（EKF→DD→LAMBDA→FIX） | ✅ 動作（要精度向上） |

## 現在の解法
1. **SPP**：符号擬似距離の重み付き最小二乗で rover 概位置
2. **DD**：rover/base 共通衛星、システム毎に最大仰角を参照衛星（ヒステリシス）
3. **EKF**：状態=`[rover ECEF]+[単一差分アンビ B^s]`。アンビをエポック跨ぎ保持・
   先鋭化（スリップはLLIで再初期化）。観測更新時に DD=B^s-B^ref を合成。
   ※rover/base の秒端数ずれ対策で base レンジは base 時刻の衛星位置で計算。
4. **LAMBDA**：SD→DD変換したフロートアンビを整数最小二乗で解き、比検定（第2/第1残差
   ≥ ratio_min）が通れば位相のみで位置再解→FIX。

GLONASS無し（基準局 <mount> に合わせ GPS/GAL/QZS/BDS、`-sys G,E,J,C` 相当）。

## ベンチマーク（5分静的・対RTKLIB真値、eval/eval_rtk）
- **FIX率 70%**、**FIX精度 水平RMS 7mm / 鉛直RMS 19mm**（最大 H14 / V31mm）。
- FLOAT時は水平~0.5m（収束途上）。

## 敵対的検証メモ（2026-12-11, eval/ で実測）
- FIX信頼性: ratio閾値を1.5まで下げても**偽FIX(水平>5cm)=0**。FIX率は ratio=1.5→93% /
  2.0→86% / 3.0→70% / 5.0→19%。固定解の**自己散布 3D-std 11mm**(対真値7mm/19mmと整合)。
  → cm級FIXは本物（真値循環のアーティファクトではない）。
- 時刻同期は致命的に重要: `-DNO_TIME_SYNC` で **FIX 0%**（base時刻の衛星位置を使わないと全滅）。
- **メモリ(ESP32の制約)**: 現状の静的bss = rtk.o 850KB + rtk_amb.o 229KB ≈ **1.08MB**。
  ESP32内蔵DRAM ~320KB に**載らない**。主因は O(MR²)=128² の double 行列(Smat/invwork 各131KB)。
- **単精度の限界(eval/prec_test.c)**: 絶対レンジ2e7mをfloat化すると誤差~0.7m(floatの刻みが2m)、
  SDも1.3m。位相~1e8cycleやGPS tow~5e5sもfloatで潰れる。ナイーブ全float版は水平RMS**718m・FIX0%**。
  ただし「**差分はdoubleで取り結果(小)だけfloat格納**」なら誤差11µm。
- **【反証】EKF共分散をfloatにするとFIX 0%に崩壊**(同一アルゴで-DRTK_FP_FLOAT vs double)。
  観測共分散 S=HPH^T+R の条件数が大(位相σ²1e-5/符号σ²0.2、アンビ分散900〜1e-4で~1e7-1e9)、
  float(7桁)では逆行列が破綻。→**共分散はdouble必須。「floatで半減」は不可**。
- **メモリ削減は次元(MAXAMB)で**(精度中立): bss = MAXAMB=64→1086KB / 40→445KB / **32→295KB**。
  MAXAMB=32でもFIX率/精度は不変(max_nw実測~20)。32で**ESP32内蔵RAM(~320KB)に収まる**。

## 研究課題（TODO、ここが"超軽量"の肝）
- **さらなる軽量化**: UD/平方根フィルタ(数値安定で条件数耐性↑→将来のfloat化の道)、
  MAXAMB/NFREQの運用値調整、LAMBDA探索の打ち切り、最終的に固定小数も検討。
- **FIX率/信頼性向上**：部分アンビギュイティ解決、ratio閾値調整、フロート収束改善、
  サイクルスリップ検出の強化、DD観測の非対角共分散、FIX解のフィルタ還元(hold)。
- 対流圏/電離層のモデル化（短基線では小）、BeiDou（時系統）・GLONASS対応。

## ビルド & テスト（ホスト）
```sh
cd core && make test      # スモークテスト（測地/行列/衛星ID/Kepler）
cd core && make           # libcore.a を生成
```

## 次の一手
`data/*.ubx`・`*.rtcm3` を読んで `obs_t`/`nav_t` に流し込むローダを書き、
エンジン出力を `data/*_static.pos`（RTKLIB真値）と突き合わせる評価ドライバを作る。
