# GitHubへの反映と面接の台本

本人用。リポジトリには含めない。氏名、応募先、実際に自分で行った作業に合わせて話す。

## 反映手順

両方とも更新ファイルだけのZIP。新しい空の作業ディレクトリを用意し、そこにダウンロードしたZIPを置いた場合の例。既存の未コミット作業に上書きしない。展開先はZIP内にすでにリポジトリ名があるので、クローンしたフォルダの一つ上で展開する。macOSで自動展開された場合は、展開済みフォルダの中身だけをコピーしてもよい。

### カルマンフィルタ

```bash
git clone https://github.com/nozawakousei-ringo/kalman-filter.git
git -C kalman-filter rev-parse --short HEAD
```

基準は `75779d7` 。異なる場合はREADMEなどの新しい変更を消さないよう差分を確認する。一致する場合は以下を実行。

```bash
unzip -o kalman-filter-update.zip
cd kalman-filter
git switch -c portfolio/ukf-validation
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-portfolio.txt
python -m unittest discover -s tests -v
python -m experiments.run
git status --short
git diff -- kfilter/
```

テストは16件。最後のコマンドに差分が出ないことを確認。次はコミットの分け方の例。不要な仮想環境や個人ファイルを入れないよう、追加するパスを指定する。

```bash
git add experiments/*.py tests/*.py requirements-portfolio.txt
git diff --cached --stat
git commit -m "Add AI-assisted nonlinear moment checks and paired robot simulations"
git add README.md EXPERIMENTS.md figures/*.png figures/*.csv
git diff --cached --stat
git commit -m "Document filter authorship, validation results and limitations"
git diff --stat 75779d7 HEAD
git diff 75779d7 HEAD -- kfilter/
git push -u origin portfolio/ukf-validation
```

GitHubでこのブランチから master 宛てにPull Requestを作り、Files changedで本体が変わっていないことを確認してマージする。2コミットをそのまま残すなら通常のマージを選ぶ。ブランチにpushするだけではトップのREADMEは変わらない。旧アカウントを操作する必要はない。

### ユニサイクル（任意）

別の空の作業ディレクトリで行う。基準は `f64fc2b` 。差分はREADMEとテストのimportだけ。検証したのは終了判定が0.05 m、速度の上限0.8 m/sの版。減速と実距離を使う制御器は変更しない。

```bash
git clone https://github.com/nozawakousei-ringo/unicycle-control-benchmark.git
git -C unicycle-control-benchmark rev-parse --short HEAD
```

基準を確認後に進む。

```bash
unzip -o unicycle-control-benchmark-update.zip
cd unicycle-control-benchmark
git switch -c docs/refresh-benchmark
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest discover -v
python -m experiments.lookahead
git diff -- README.md tests/test_geometry.py
git add README.md tests/test_geometry.py
git commit -m "Align benchmark table with current controller and fix test imports"
git push -u origin docs/refresh-benchmark
```

mainに向けてPull Requestを作成する。再生成した図やCSVは環境によって末尾の数値などがわずかに変わるので、無関係な差分をまとめて追加しない。以前のポートフォリオPDFの経路追従部分は旧版の結果。更新前は現行版の代わりに提出しないこと。

## 面接前のメモ

話す順番は「何を知りたいか → 自分が書いたところ → 一つの図 → どこまで言えるか」。伝えたい軸は、モデルの仮定を変えて予測と現象の差を調べること。初めから全手法の名前を列挙しない。

### 30秒の自己紹介

東京理科大学理学部第二部数学科1年の〇〇です。ロボットが自分の位置をどう推定し、どう経路に沿って動くかに興味があります。Pythonでカルマンフィルタのライブラリを自作し、経路追従ではPure Pursuitの制御器を書きました。実機のデータを見ながら、モデル通りに動かない理由を切り分ける仕事をしたいです。週15時間以上、1年以上の勤務が可能です。

### 作品の説明を求められたら、まず60秒

【READMEの最初の図を表示】

ロボットが平均45度の方向を向いて1メートル進むと、横方向には平均でどれだけ進むでしょうか。向きが毎回同じなら約71センチです。ところが向きが左右にばらつくと、平均方位が同じでも、横方向の平均変位は小さくなります。

2024年に自作したカルマンフィルタを使って、この違いを調べる実験を今回AIと一緒に用意しました。方位の標準偏差が0.5ラジアンの場合、厳密な平均は約62.4センチです。EKFでは約70.7センチ、UKFでは約62.1センチでした。

【二乗変換の表を指す】

ただ、平均が正しくても分散は外れることがあります。そこを分けて見られるよう、解析解と照合するテストも用意しています。

### さらに説明を求められたら、30秒

【2枚目の図の右側を指す】

こちらは実際にノイズのある位置観測で更新を繰り返したシミュレーションです。点一つが同じ軌跡と観測を使った一組の試行です。初期方位の不確かさが最も大きい条件で、UKFの全体の誤差は小さくなりました。ただし1回ずつ比べてUKFが良かったのは50回中26回です。少数の大きな失敗が全体の数字を動かしているので、中央値と個々の軌跡も見せています。

### 経路追従について聞かれたら

自分で書いたのはPure Pursuitの制御器です。目標点を選び、車体から見た横方向のずれを使って旋回量を決めています。先読みを短くすると直角の近くまで進んでから曲がるので、大きな角速度が必要です。今回の経路では、角速度を制限すると、試した3設定のうち誤差が最小になる先読み距離が30センチから50センチに変わりました。今は終点付近で減速するため、距離の誤差と一緒に到達時間も確認しています。

### 企業別の締め

- 東京ロボティクス向け　「まずは動作ログを整理し、センサの推定誤差や指令と実際の動きのずれを再現できるテストを作る仕事から貢献したいです。」
- アールティ向け　「モータの評価やシミュレーションに関心があります。入力条件をそろえ、どこでモデルと実測がずれるかを調べて、次の人も使える評価手順を作りたいです。」

## 技術面接での想定質問

**どこを自分で書きましたか。**  
2024年のKF・EKF・UKFの計算と、単一・複数観測を扱う6クラスは自分で実装しました。公開資料で数式を調べています。今回の比較実験の設計、実行、グラフ、テスト、READMEには生成AIを使いました。元の実装を固定したので、変更履歴から追加部分を確認できます。

**APIの設計で悩んだ点は。**  
利用する側がフィルタごとに手順を覚えずに済むよう、更新を一つのメソッドにまとめました。配列の形を整えるためにディスクリプタを使いましたが、暗黙の変形が多いと渡し間違いを追いづらくなります。今なら入力の形とエラーの出し方を先に決めます。

**なぜ平均に2次の項が出るのですか。**  
平均のまわりでテイラー展開すると、偏差の平均はゼロですが、偏差の二乗の平均は分散です。UKFのシグマ点はその分散を再現します。今回のcosの例は対称なので奇数次の項が消え、平均の誤差は4次から出ます。どんな問題でも4次精度という主張はできません。

**観測をゼロにして評価してよいのですか。**  
最初の実験では変換だけを切り出すため、観測関数自体を定数ゼロにし、観測雑音の分散を1にしています。ゲインがゼロなので事前予測がそのまま残ります。単に観測値としてゼロを入れるだけでは同じ結果にはなりません。もう一つの実験では毎回位置観測を使って更新します。

**実機で使えますか。**  
この2件の評価はシミュレーションです。遅延、外れ値、車輪の滑り、計算周期などを確認する必要があります。まず記録したセンサデータを同じ時刻順で再生し、推定誤差と計算時間を測りたいです。

**途中の構想はありますか。**  
経路追従では他の制御器にも関心があります。次は同じ経路と入力上限で比較できるようにしたいです。MPPIの入力分布を複数の候補に分けるアイデアはありますが、効果はまだ検証していません。

## 逆質問

- インターンが最初の1か月に担当する評価や実装には、どんな例がありますか。
- シミュレーションでは動いて実機で失敗した場合、どんなログを使って切り分けていますか。

## 直前の練習

1. 図を見ずに30秒で自作部分を話す。
2. 図を見せながら、平均が合っても分散がずれる理由を説明する。
3. 自分で実行した検証を一つ話す。まだ実行していないことは自分で実行したと言わない。例えば、二乗変換でκを1にすると分散がどうなるかを先に予測してから次を試す。

```bash
python -c "import numpy as np; from experiments.moments import predict; print(predict('UKF', np.square, 1., .5, kappa=1.))"
```

期待値は平均1.25、分散1.0625。自分の予測と実行結果が異なったら、重みと中心4次モーメントを見直す。
