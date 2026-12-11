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

## 研究課題（TODO、ここが"超軽量"の肝）
- **FIX率/信頼性向上**：部分アンビギュイティ解決、ratio閾値/FLWフロート収束、
  サイクルスリップ検出の強化、DD観測の非対角共分散、FIX解のフィルタ還元(hold)。
- 対流圏/電離層のモデル化（短基線では小）、BeiDou（時系統）・GLONASS対応。
- **軽量化**：double→単精度/固定小数に落とせる箇所の特定（ESP32 FPUは単精度のみ）、
  行列演算・LAMBDA探索のメモリ/サイクル削減。真値（`data/*.pos`）基準で精度対コスト評価。

## ビルド & テスト（ホスト）
```sh
cd core && make test      # スモークテスト（測地/行列/衛星ID/Kepler）
cd core && make           # libcore.a を生成
```

## 次の一手
`data/*.ubx`・`*.rtcm3` を読んで `obs_t`/`nav_t` に流し込むローダを書き、
エンジン出力を `data/*_static.pos`（RTKLIB真値）と突き合わせる評価ドライバを作る。
