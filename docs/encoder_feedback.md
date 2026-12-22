# 合成エンコーダ feedback ＋ 作動遅延モデル

RAVEN(ssl-RAVEN) のエンコーダ融合EKF / OC / システム同定を sim で検証するために追加した機能。RAVEN 側の手順は RAVEN リポジトリ `docs/sim-validation-ekf-oc.md`。

## 何をするか
1. **合成ホイールエンコーダ feedback**: 各ロボットの物理(Bullet)真値pose を差分して body twist [vx,vy,ω] を得て、逆オムニキネマ `v_i = sinα_i·vx − cosα_i·vy − R·ω` で4輪速度[m/s]に変換、ノイズ/バイアス/量子化を注入し、**`PiToMw` として 224.5.69.4:16941 にマルチキャスト**送出する（ヘッダ `(robotId<<4)|0x05`）。RAVEN の `RobotClient` がこれを受信する（SSL-sim の RobotControlResponse では RAVEN に届かないため）。
2. **作動遅延モデル**: 受信した body 速度指令に **一次遅れ τ ＋ トランスポートむだ時間** を per-axis で付与してから物理に渡す（OC に現実的なプラントを与える）。→ 現在はこれを含む実機同定モデル（ゲイン・軸別の牽引限界・車輪周速の予算まで）を ID ごとに持つ。`[Actuation]` は `[RobotModel]` に置き換わった。**`docs/robot_motion_model.md` を参照。**
3. **オンボードカメラ＋センサ feedback（RACOON-Pi 相当）**: 各ロボットに載った `PerspectiveCamera` にボールを投影し、`PiToMw.Ball_Status` の `ball_camera_x/y` と `is_ball_exit` を埋める。座標は RACOON-Pi の `camera/transport/encoder.py` と同じ **中心原点・x右/y上のピクセル**（`x = px − W/2`, `y = H/2 − py`）。視野外のときは `is_ball_exit=false` とし、座標は RACOON-Pi の欠損センチネル **9999** に落とす。さらにキッカー photo センサ／ドリブラーセンサ（`is_detect_photo_sensor` / `is_detect_dribbler_sensor`）を、sim の「ボール保持(holds)」状態から立てる。これにより RAVEN 側のボール探索・保持判定が sim で動く。

## 実装
- `src/networks/feedbackSender.{h,cpp}` … PiToMw マルチキャスト送出。`RobotFeedback` 構造体で車輪速度・カメラ座標・センサ・電圧をまとめて受け取る。
- `src/observer.cpp::emitEncoderFeedback` … pose差分→body twist→逆キネ→ノイズ→送出。加えてチーム別のカメラ存在/ピクセル/保持状態を受け取り、ピクセル→中心原点変換・9999センチネル・センサ反映を行う。`updateObjects` から毎フレーム。
- `src/models/camera.cpp::getBallPosition` … ロボットカメラへのボール投影（視野内はピクセル座標、外なら `(-1,-1)`）。※従来 `count==0` 判定がコメントアウトされ常に `(-1,-1)` を返していたバグを修正。
- `src/qml/sim/Sync.qml::updateCamera` … 各ロボットの `cameras[i]` の `scenePosition/forward/up` でボールを投影し、`cameraExists[i]` とピクセルを更新（従来コメントアウトで無効化されていたものを有効化）。
- `src/models/robot.cpp::advanceActuation` … 指令→適用速度の実機同定モデル（むだ時間・一次遅れ・定常ゲイン・軸別の牽引限界・車輪周速の予算）。`Observer::updateObjects` から毎物理フレーム。パラメータは `src/models/robotModel.h`。
- `proto/pb_src/pi_to_mw.proto` … RAVEN から取り込み。
- `test/feedback_wire_test.cpp` … RAVEN の受信手順（ヘッダ除去→`ParseFromArray`）で全フィールドが復元できることを検証する単体テスト。

## sampleの測定区間を記録する

設定ファイルに次を追加すると、PiToMwの形式を変えずに副ログを出す。空または省略なら記録しない。

```ini
[Diag]
EncoderCsvPath=encoder_samples.csv
```

CSVの`schema_version=1`は`EncoderSampleTrace`が定義する。
`sample_id`は同じ物理フレームのvision番号で、`robot_id`・`yellow`・`stream_epoch_pc_ns`と組にして扱う。
ログを開き直した別の実行とは番号を直接比較しない。この番号はPiToMwには載せないため、受信側だけでUDPの重複や順不同を判定するための番号ではない。

`measurement_start_world_sec`と`measurement_end_world_sec`はvisionと同じ物理時計の測定区間。
始点・終点の姿勢と`derived_body_*`には、ノイズを加える前の姿勢差分による速度を残す。
これは区間の差分を終点の機体座標へ回した値であり、瞬間の独立した速度真値ではない。
`fl_m_s`〜`fr_m_s`はノイズ・量子化後、実際の送信に渡したfloatの値。

`send_started_pc_ns`〜`send_completed_pc_ns`は送信処理の開始から最終試行完了までの、simの`steady_clock`上の区間。
RAVENの`System.nanoTime`との原点の一致は仮定しない。受信との遅延を比較するときは時計の対応付けが別途必要。
`send_succeeded`はUDP送信APIの成否で、機体/RAVEN側の受信確認ではない。`send_attempts`はloopbackへの代替送信も数える。

`ctest --test-dir build -R "feedback-wire|encoder-sample-trace" --output-on-failure`で、既存形式のUDP往復と副ログを検証できる。
実起動での照合は次で行う。Pythonの追加パッケージは不要で、受信したvisionはビルドに使う`protoc`で復号する。

```text
python test/encoder_sample_live_test.py --exe build/bin/m2-Sim.exe --protoc <protocのパス> --out build/encoder-trace-check
```

出力先は未作成のディレクトリを指定する。試験は設定の写しと専用ポートでsimを非表示起動し、自分で起動したプロセスだけを停止する。
出力にはCSV、実行設定、simログ、比較結果のJSONを残す。遅延注入やRAVENの融合精度の確認は、この実起動試験とは別に行う。

## 独立した遅延の比較入力

```text
python tools/encoder_timing_fixture.py --out build/encoder-delay-matrix
python tools/encoder_timing_fixture.py --trace-dir build/encoder-trace-check --out build/recorded-delay-matrix
```

前者は解析的な姿勢列から、並進・純回転・並進＋回転、固定・可変刻み、速度比0.85/1.0/1.2、
camera/wheel各0/20/80msの162条件を作る。後者は実起動で採った1台分のsampleとvision時刻を使い、27条件を作る。
どちらも受信時刻は既知の時計から仮想的に生成する。UDPを実際に遅延させた結果や実機の測定値ではない。

遅延は世界時間で指定し、cameraはcaptureからsent、wheelはsampleからdeliveryまでとする。
速度比は世界秒/PC秒。生成した`cases.csv`は時刻・sample ID・量子化後の車輪値を持ち、
`manifest.json`は条件数、単位、生成器・入力ファイルのハッシュを残す。
sampleは測定区間の終端時刻で照合するが、速度自体は姿勢差分の区間値のまま区別している。

`legacy_forward_age_sec`は現行RAVENのPC受信差と世界時間の遅延設定を足す方式の比較値。
真値は対象の世界時刻とsample終端の差から別に求める。負の差を0に丸めた場合でも、未来のsampleだったことは
`future_sample`に残す。この比較値が真値と違うことは修正済みを意味しない。

RAVENの`EncoderTimingBaselineTest`は、このCSVと同じ形式の162条件を受信処理・`CamFilter`・encoder融合へ通し、
有効/無効の両方を比較する。試験内だけ車輪配置を明示し、現行simとRAVENの符号の違いも基準記録に残す。
本番の車輪配置・符号・融合の既定値は変更しない。
この基準記録は、補正用に計算した時間と生の車輪twistまでを比較する。
指令による外挿後の速度や、融合後の位置推定精度を検証した結果とは区別する。

生成器の試験は`python test/encoder_timing_fixture_test.py`またはCTestの`encoder-timing-fixture`で実行する。

## 設定（`config/config_v2.ini`）
```ini
[Encoder]
Enabled=true            ; feedback送出ON
Team=blue               ; RAVENが操作する側
FeedbackAddress=224.5.69.4
FeedbackPort=16941
WheelRadiusMm=26.0
RobotRadiusMm=90.0
WheelAngleFlDeg=60.0    ; RAVEN system_model encoder.* と一致させる
WheelAngleBlDeg=135.0
WheelAngleBrDeg=-135.0
WheelAngleFrDeg=-60.0
NoiseSigmaMps=0.0       ; 0=理想エンコーダ。NIS/R同定テスト時に注入
BiasMps=0.0
QuantizationMps=0.0

[Camera]
OnboardFrameWidth=640   ; オンボードカメラ解像度。RACOON-Pi の撮像と合わせる
OnboardFrameHeight=480  ; ball_camera_x/y はこの中心原点ピクセルで送出
```

既定（`[Encoder]` が全0）は理想エンコーダ。台の応答は `[RobotModel]`（`docs/robot_motion_model.md`）で決まり、`Enabled=false` にすると遅延なしの従来挙動に戻る。`blueRobotCount` は RAVEN が駆動するIDが spawn する程度に確保すること（11 推奨）。
