BIOBUZZ Path Planner（発射・タレットのノードがある版） PathPlanner 取り込みつき

■ 開き方
BIOBUZZ-Path-Planner-PP.html を、いつも使っているブラウザ1つで開く。インストールもネット接続も要らない。
経路はブラウザごとに保存される。Edge と Chrome で別の経路が出るのはそのため。
別のブラウザへ移すときは「経路を保存」で書き出し、移す先で「経路を開く」。

■ 2回倒して駐車するオートを見る
「例を開く…」→「2回倒して駐車（TwoTipParkAutoの順番）」。全部うまくいったときの順番だけが入っている。
本番は TwoTipParkAuto.java を使う。この経路から出すJavaには、撃ち直し・時間切れの駐車・倒れたかの確認・
弱い力での前進が入らない。例の座標を変えても TwoTipParkAuto.java は変わらないので、同じ値を手で直す。

■ PathPlanner の経路を入れる
1. 「PathPlannerを開く」で .path を選ぶ（画面へのドラッグでもよい）
   .auto を使うときは、中で使っている .path も Ctrl を押しながら一緒に選ぶ
   場所: PathPlanner のプロジェクトの src/main/deploy/pathplanner/ の paths と autos
2. オレンジ（元の曲線）と青（実際に走る道）を見比べ、原点・向き・一辺の長さを合わせて「取り込む」
3. 検査を見てから「Javaを保存」
sample フォルダは試すための仮の経路。作戦の経路ではない。3つを一緒に選ぶ。

■ ノードになる PathPlanner の命令の名前（大文字・小文字と _ - は区別しない）
shoot / fire → 照準して発射    spinUp → シューター回転    spinStop → シューター停止
turretOn / turretOff → タレットON / OFF    aim → 照準待ち    Wait → 待つ
collectOn / intake → 回収ON    collectOff / stopIntake → 回収OFF
入らないもの: イベントマーカー、走りながらの発射、上にない名前（取り込み画面に「入らない命令」と出る）
速さと加速度は PathPlanner の値ではなく、プランナーの設定を使う。

■ ロボットに入れるとき
曲線は drive.via(…) を使う。取り込んだ経路を走らせるには robot/Drivetrain.java が要る。
これは FTC2026code の Drivetrain.java（2026-12-26 更新）に via だけを足したもの。元の行は変えていない。
先に今のファイルを git でコミットし、TeamCode の同じ名前のファイルと置きかえる。
（控えを TeamCode の中に置くと、同じクラスが2つになってコンパイルできない）
12/26 より後に Drivetrain.java を直していたら、置きかえない。その変更が消える。

■ 回収ON / 回収OFF
FLOWERなどから拾うところで、回収ON → 移動（拾いながら進む）→ 回収OFF の順に並べる。拾う時間が要るなら「待つ」を入れる。
Java は Collector.java の start() / stop() を呼ぶ。Auto の終わりにも止める。
Robot Configuration に collect_motor がないと、INIT で止まる。
先に Collect Test で回る向きと強さを決める。Auto の強さは Collector.java の DEFAULT_POWER（いまは 1.0）になる。

■ 元のプランナーから変えたところ
回収ON / 回収OFF のノードを足した。
PathPlanner の取り込みと「止まらずに通る」を足した。
シューター回転の初期値を 300 から 1000 RPM にした（HiveTeleOp と同じ値）。300〜400 RPM には要確認が出る。

■ 確認の範囲
計算とブラウザの動作、FTC SDK 12.0.0 でのコンパイルは確認した。実機では未確認。
はじめは Drivetrain.java の VEL_FRACTION を 0.40 にして、短い経路で試す。

■ src フォルダ
足した部分のソース。
python src/build_hive.py 元のBIOBUZZ-Path-Planner.html 経路計算の元になるindex.html 出力先.html
