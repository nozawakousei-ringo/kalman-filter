# Kalman Filter — 方位の不確かさは位置の推定にどう効くか

PythonとNumPyで、線形カルマンフィルタ（KF）、拡張カルマンフィルタ（EKF）、Unscented Kalman Filter（UKF）を実装しました。各手法でスカラー観測とベクトル観測を扱えるようにし、予測と観測更新を共通の `update()` にまとめています。

**実装と検証の分担**　[2024年のライブラリ本体](https://github.com/nozawakousei-ringo/kalman-filter/tree/75779d7340753d98cdd9d3d11437061eb9be1c11/kfilter) は自作です。今回の実験設計・コード・実行・テスト・図表・READMEには生成AIを使用しました。検証対象の `kfilter/` は変更していません。[当時の変更履歴](#history) · [実行手順](#run) · [式と実験条件](EXPERIMENTS.md)

## 1 m進んだとき、平均方位から平均変位を求められるか

平均方位が45°なら、方位が確定しているときのx方向の変位は約0.707 mです。では、同じ45°を中心に向きがばらつくロボットを何度も走らせたらどうなるでしょうか。

方位が正規分布に従い、標準偏差が0.5 radなら、**平均変位の厳密値は0.624 m** です。平均方位だけを使うEKFは0.707 m、方位のばらつきをシグマ点で表すUKFは0.621 mと予測しました。

![左は方位のばらつきに対する平均変位、右は厳密値との差の両対数グラフ](figures/moments.png)

この例では、ばらつきが小さいときの平均の絶対誤差はEKFで標準偏差の2乗、UKFで4乗に比例します。UKFが平均のテイラー展開の2次項を取り込むこと、入力分布とシグマ点の対称性により奇数次の項が消えることが理由です。

### 平均が合っても分散まで合うとは限らない

$X$ が平均1、標準偏差0.5の正規分布に従うとき、$Y=X^2$ の平均と分散を同じライブラリで計算しました。

| 方法 | 変換後の平均 | 変換後の分散 |
|---|---:|---:|
| 解析解 | 1.250 | 1.125 |
| EKF | 1.000 | 1.000 |
| UKF（既定の κ = 0） | **1.250** | 1.000 |
| UKF（κ = 2） | **1.250** | **1.125** |

二乗変換の平均には入力の2次モーメント、分散には4次モーメントが必要です。この1次元の例ではκを2にすると4次モーメントも一致します。多次元での一般的な推奨値を意味しません。

[実験コード](experiments/moments.py) · [方位のCSV](figures/heading.csv) · [二乗変換のCSV](figures/square.csv) · [導出と検証範囲](EXPERIMENTS.md)

## 位置を繰り返し観測すると、どれだけ差が残るか

平面を旋回するロボットの位置と方位を、ノイズを含む位置観測から推定しました。各条件で同じ真の軌跡と同じ観測列を両フィルタに渡し、50試行ずつ比較しました。

| 初期方位の標準偏差 | 観測のまま | EKF | UKF | UKFの誤差が小さい試行 |
|---|---:|---:|---:|---:|
| 0.1 rad | 0.2805 m | 0.0919 m | 0.0918 m | 25 / 50 |
| 0.5 rad | 0.2805 m | 0.1035 m | 0.1014 m | 28 / 50 |
| 1.0 rad | 0.2805 m | 0.2375 m | 0.1516 m | 26 / 50 |

誤差は各条件の全4,000時点をまとめた位置RMSEです。最右列だけは試行ごとのRMSEを比較しています。

![左はEKFの位置RMSEが最大だった試行。右は150試行の対比較で、対角線より下がUKF優位](figures/robot.png)

**全体のRMSEと、典型的な1試行では印象が変わります。** 1.0 radで試行ごとのRMSEの中央値はEKFが0.0989 m、UKFが0.0987 mでした。一方、EKFの誤差が最大だった試行（左図、seed 6）では1.370 mと0.687 mです。大きな誤差を二乗するため、少数の試行が全体の差に強く影響しました。左図はその影響を見るために選んだ例です。

[ロボットモデル](experiments/robot.py) · [全150試行](figures/paired.csv) · [集計値](figures/summary.csv) · [左図の軌跡](figures/example.csv)

<a id="run"></a>
## 手元で再現する

Python 3.12で動作確認済みです。リポジトリ直下で次を実行します。仮想環境の有効化はmacOS・Linuxの例です。

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-portfolio.txt
python -m unittest discover -s tests -v
python -m experiments.run
```

最後のコマンドは `figures/` のCSVとPNGを再生成します。テストは [6クラスと解析解の照合](tests/test_interfaces.py) と [非線形変換・位置推定の検証](tests/test_nonlinear.py) の計16件です。

### ライブラリの最小例

位置と速度を状態とし、位置だけを観測します。初回の観測を1 mとした例です。

```python
import numpy as np
from kfilter import KalmanFilter_SingleObservation

kf = KalmanFilter_SingleObservation()
kf.transition_matrix = np.array([[1., 1.], [0., 1.]])
kf.observation_matrix = [1., 0.]
kf.noise_coefficient_matrix = [.5, 1.]
kf.system_noise_covariance_number = 0.
kf.observation_covariance_number = 1.
kf.prediction_state_vector = [0., 0.]
kf.prediction_covariance_matrix = np.eye(2)
kf.update(1.)
print(kf.x.ravel())  # [0.66666667 0.33333333]
```

<a id="history"></a>
## どこを自分で実装したか

旧アカウント [Tester-ringo](https://github.com/Tester-ringo/kalman-filter) から履歴を残してコピーしました。以下は当時の実装を追えるコミットです。

| 時期 | 実装上の変更 |
|---|---|
| 2024年5月 | [EKFとUKFの追加](https://github.com/nozawakousei-ringo/kalman-filter/commit/4d2ec5572dd9cdcdb56332c21bd74bed645b02aa) |
| 2024年5月 | [ディスクリプタを使ったEKF・UKFの実装](https://github.com/nozawakousei-ringo/kalman-filter/commit/47d256f8836e09613046be815032fd4bfd0835ac) |
| 2024年7月 | [逆行列の明示的な計算を連立方程式の求解に変更](https://github.com/nozawakousei-ringo/kalman-filter/commit/ffb8845df0a2db3fdc10ea5a339e3fd0059f49d7) |
| 2024年8月 | [観測関数の次元を修正。今回の検証の基準版](https://github.com/nozawakousei-ringo/kalman-filter/commit/75779d7340753d98cdd9d3d11437061eb9be1c11) |

計算の中身は [KF](kfilter/common/kf_algorithm.py)・[EKF](kfilter/common/ekf_algorithm.py)・[UKF](kfilter/common/ukf_algorithm.py)、利用者向けのクラスと配列形状の処理は [core.py](kfilter/core.py) にあります。

この検証は合成データを用いています。実機の精度、処理速度、一般の非線形観測での優劣は評価していません。[既知の制約](EXPERIMENTS.md#limits) · [MIT License](LICENSE) · [関連する経路追従プロジェクト](https://github.com/nozawakousei-ringo/unicycle-control-benchmark)
