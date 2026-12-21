# 数式と実験の対応

## 1. 観測の影響を除いて予測を調べる

この実装の公開メソッド `update()` は予測と観測更新を続けて実行します。[非線形変換の実験](experiments/moments.py)では、状態に依存しない観測 $h(x)=0$、観測分散 $R=1$、プロセス雑音なしとしました。EKFでは観測のヤコビ行列、UKFでは状態と観測の相互共分散がゼロになり、ゲインがゼロになります。コードでも毎回確認しています。このため更新後の平均と分散から、予測だけの効果が読めます。

独立したUTの再実装を比較に使わず、[元のUKF](kfilter/common/ukf_algorithm.py)と[元のEKF](kfilter/common/ekf_algorithm.py)を呼んでいます。最初の二つの例はガウス分布の変換に関する検算です。観測を使う逐次推定は最後のロボット実験で扱います。

### 平均の2次項

$X=\mu+\sigma Z$、$Z$ は標準正規分布とします。このライブラリの1次元シグマ点は $\mu,\mu\pm\sqrt{1+\kappa}\,\sigma$、重みはそれぞれ $\kappa/(1+\kappa),1/[2(1+\kappa)],1/[2(1+\kappa)]$ です。既定の $\kappa=0$ では中心点の重みはゼロです。

方位 $\Theta$ の平均を $\mu=\pi/4$ とし、1 m進んだときのx方向変位を $g(\Theta)=\cos\Theta$ mとします。正規分布の特性関数の実部から

$$
E[\cos\Theta]=\cos\mu\,e^{-\sigma^2/2}
=\cos\mu\,\left(1-\frac{\sigma^2}{2}+\frac{\sigma^4}{8}+O(\sigma^6)\right).
$$

EKFの予測平均は $\cos\mu$。一方、既定のUKFは

$$
\frac{\cos(\mu+\sigma)+\cos(\mu-\sigma)}{2}
=\cos\mu\cos\sigma
=\cos\mu\,\left(1-\frac{\sigma^2}{2}+\frac{\sigma^4}{24}+O(\sigma^6)\right).
$$

2次項が合い、対称性で奇数次の項が消えるため、この例ではUKFの平均誤差の先頭項が4次に現れます。標準偏差を0.05から0.025 radに半減すると、絶対誤差はEKFで約1/4、UKFで約1/16です。時間刻みの収束次数とは関係ありません。解析式は32点のGauss–Hermite求積でも検算します。

### 分散の反例

$Y=X^2$ とします。正規分布では

$$
E[Y]=\mu^2+\sigma^2,\qquad
\mathrm{Var}(Y)=4\mu^2\sigma^2+2\sigma^4.
$$

上の3点で入力の中心4次モーメントを求めると $(1+\kappa)\sigma^4$ です。正規分布の $3\sigma^4$ とは一般に異なるので、この実装での変換後の分散は $4\mu^2\sigma^2+\kappa\sigma^4$ になります。これは当該の重みを使う1次元の場合の式です。平均用と分散用で異なる重みを使うUKFにはそのまま適用できません。

## 2. ノイズのある位置から旋回運動を推定する

[実験コード](experiments/robot.py)の状態は位置と方位です。速度と角速度は既知とし、区間の始めの方位を使って次の位置を求めます。

$$
\begin{aligned}
x_{k+1}&=x_k+v\Delta t\cos\theta_k,\\
y_{k+1}&=y_k+v\Delta t\sin\theta_k,\\
\theta_{k+1}&=\theta_k+\omega\Delta t+w_k,\\
z_{k+1}&=(x_{k+1},y_{k+1})^\top+\varepsilon_{k+1}.
\end{aligned}
$$

- $v=1$ m/s、$\omega=0.35$ rad/s、$\Delta t=0.1$ s。1回80ステップ、8秒間。真値と予測器は同じ離散運動モデルを使います。
- 初期推定平均は原点・方位0。初期真値は同じ平均の独立な正規分布から抽出。初期位置の各軸の標準偏差は0.1 m、初期方位は0.1、0.5、1.0 radの3通り。初期共分散には同じ分散を指定します。
- 毎ステップの角度増分の雑音の標準偏差は0.03 rad、位置観測の各軸は0.2 m。各雑音は独立な平均ゼロの正規分布です。角度は実数として保持し、直接の角度観測はありません。
- 各条件でNumPyの `default_rng` をseed 0〜49で初期化。各試行の観測列を一度だけ生成し、両者に同じ順序で入力します。条件間でも同じ乱数系列を再利用します。
- EKFはライブラリの既定の数値ヤコビ行列、UKFは既定のκ = 0。推定位置は各観測更新の直後に記録します。

試行 $i$ の位置誤差を $e_{ik}=\hat p_{ik}-p_{ik}$ とします。1試行のRMSEは $\sqrt{\sum_k\lVert e_{ik}\rVert^2/80}$。各条件の集計値は、50個の試行別RMSEの二乗平均平方根です。xとyを合わせたユークリッド距離で計算しています。

### 外れた試行への感度

初期方位の標準偏差1 radで、seed 6を両者から除くと49試行の位置RMSEはEKFで0.1388 m、UKFで0.1175 mになります。全50試行では0.2375 mと0.1516 mです。差が縮むことを確認するための事後分析であり、主結果には全試行を含めています。信頼区間や優越性の検定は行っていません。

```python
import csv
from statistics import median, mean
from math import sqrt

with open("figures/paired.csv", encoding="utf-8") as f:
    rows = [r for r in csv.DictReader(f) if float(r["sigma_rad"]) == 1.0]
for method in ("EKF", "UKF"):
    values = [float(r[method]) for r in rows]
    rest = [float(r[method]) for r in rows if int(r["seed"]) != 6]
    print(method, median(values), sqrt(mean(x*x for x in rest)))
```

<a id="limits"></a>
## 制約と次の検証

- この版の線形KFは `input_vector == None` を使うため、複数要素のNumPy配列を加算入力として渡すと例外になります。線形KFの例ではこの任意引数を省略しています。
- EKFの観測ヤコビ行列は予測前の状態で評価されます。ここで使った定数観測と線形の位置観測では評価点は影響しません。非線形観測では、予測状態で評価する実装との比較が必要です。
- UKFでは途中の共分散にCholesky分解を用います。特異な共分散は対象外です。たとえば既定の1次元UKFで平均0の入力を二乗すると、正負のシグマ点が同じ値に写り、予測分散がゼロになる場合があります。
- 原版のアルゴリズムを検証するため、本体の変更は別の作業として残しています。テスト通過は全入力での正しさを意味しません。

参考文献　S. J. Julier and J. K. Uhlmann (2004), [Unscented Filtering and Nonlinear Estimation](https://ieeexplore.ieee.org/document/1271397), Proceedings of the IEEE, 92(3), 401–422.

[READMEに戻る](README.md)
