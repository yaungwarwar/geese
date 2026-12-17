# Geese Team: 工場巡回フェイルセーフ・フライトモード / Factory patrol failsafe flight mode

コース3 チーム課題（Geese Team: 嶋田さん・日比さん・Chan）。ArduCopter の Lua スクリプトで
**独自フライトモード「GEESE」（番号 101）** を作り、SITL で動作を確認しています。
Course 3 team project. A Lua script adds a **real flight mode "GEESE" (number 101)** to ArduCopter; tested in SITL.

## 仕組み / How it works

```
          AUTO（工場の外周を巡回 / patrol loop）
               │ 煙アラーム / smoke alarm     │ 帰還に必要なバッテリーぎりぎり / battery only just covers the trip home
               ▼                               ▼
   ┌─────────────────── GEESE mode ────────────────────────┐
   │ 1. GOTO     タンクの上 35 m で移動 → 25 m に下降        │
   │             travel 35 m high (above tanks), descend    │
   │ 2. ORBIT    半径 15 m を 2 周、カメラを煙に向けて撮影 16 枚 │
   │             circle 15 m x 2 laps, nose at the smoke    │
   │ 3. DECIDE   バッテリー OK → AUTO に戻り巡回を続ける       │
   │             battery OK → back to AUTO, patrol continues │
   │ 4. RETURN   35 m に上昇 → ポートへ → LAND               │
   │             climb, fly to the port, land               │
   └────────────────────────────────────────────────────────┘
   通信断・GPS/EKF 異常 → ArduPilot 標準フェイルセーフ（RTL / LAND）
   link loss, GPS/EKF error → stock ArduPilot failsafes
   オペレーターが他のモードを選ぶと、スクリプトは即座に操縦をやめる
   the operator selecting any other mode always wins
```

**バッテリー予測 / Battery forecast:** 飛行中の消費率（mAh/s）を測り、「上昇 + ポートまでの距離 + 下降 + 着陸」の
時間 × 1.3 + 予備 20 % が残量を超えたら帰還します。固定の「残り 20 %」ではなく、**今いる場所から帰るのに必要な量**で判断します。
It measures the drain rate in flight and returns when (time to climb + fly home + descend + land) × 1.3 + 20 % reserve
reaches the remaining capacity: the decision depends on **where the drone is**, not on a fixed percentage.

## 結果 / Results (SITL, all checks pass: [results/summary.md](results/summary.md))

| シナリオ / Scenario | 結果 / Result |
|---|---|
| 通常巡回 / Normal patrol | 外周 1 周、AUTO のまま / one lap, AUTO only |
| タンク B で煙 / Smoke at Tank B | 0.3 s で GEESE、半径 14.6–15.6 m、高度 25 m、写真 16 枚、タンク上 14.6 m 以上、巡回再開 / radius 14.6–15.6 m, 16 photos, ≥ 14.6 m above tank roofs, patrol resumes |
| **バッテリー予測 / Battery forecast** | **308 s で帰還開始 → ポートから 0.2 m に着陸、残量 24.4 %** / lands 0.2 m from the port with 24.4 % left |
| 比較: 標準「残り 20 % で RTL」/ Stock "RTL at 20 % left" | 387 s で帰還 → **残量 0.9 %**（途中で critical → LAND）/ lands with 0.9 % left |
| GPS 喪失 / GPS lost | 標準 EKF フェイルセーフで 7.8 s 後 LAND / stock EKF failsafe → LAND |
| オペレーター介入 / Operator takes over | LOITER に切替 → スクリプトは取り返さない / script never takes the drone back |

![smoke](results/map_smoke.png) ![battery](results/battery_compare.png)

## 使い方 / How to run

ArduPilot の SITL（`build/sitl/bin/arducopter`、4.6 以降）と pymavlink が必要です。ArduPilot の場所は
`ARDUPILOT=/path/to/ardupilot` で指定（未指定なら親フォルダの `ardupilot/`、次に `~/ardupilot` を探します）。
Needs ArduCopter SITL (4.6+) and pymavlink. Set `ARDUPILOT=/path/to/ardupilot`; otherwise an `ardupilot/` folder in a
parent folder, then `~/ardupilot`, is used.

```bash
python3 geese_ctl.py            # ライブデモ / live demo: SITL + patrol mission, then type commands
#   Mission Planner: TCP 127.0.0.1 port 5762 (factory.kml can be loaded as a map overlay)
#   start | smoke A | smoke B | smoke here | gps off | gps on | status | quit
python3 test_geese.py           # 自動テスト 6 シナリオ（10 倍速、約 3 分）/ automated test, 6 scenarios
python3 factory.py              # 工場レイアウトから patrol.waypoints と factory.kml を作り直す
```

**Gazebo（3D）:** 工場ワールドで GEESE モードを飛ばせます / fly the GEESE mode in a 3D factory world: [gazebo/README.md](gazebo/README.md)

## ファイル / Files

| ファイル / File | 内容 / What |
|---|---|
| `scripts/geese.lua` | GEESE フライトモード + 監視 / the flight mode and the watchdog |
| `geese.parm` | 工場用フェイルセーフ設定 + SITL バッテリー / factory failsafe settings + SITL battery |
| `factory.py` | 工場レイアウト（タンク A/B、ポート）、巡回ミッション / layout and patrol mission |
| `patrol.waypoints`, `factory.kml` | Mission Planner 用 / for Mission Planner |
| `geese_ctl.py` | ライブデモ用コンソール / live demo console |
| `test_geese.py`, `sim.py` | 自動テスト / automated SITL test |
| `results/` | テスト結果と図 / test results and plots |

## チームとのつなぎ目 / Interfaces for the team

**煙アラームの入力（日比さんの画像認識から）/ Smoke alarm input (from the detection side):**
コンパニオンコンピューター（YOLO など）が MAVLink の PARAM_SET でパラメーターを書くだけです。
The companion computer (YOLO etc.) only has to write parameters over MAVLink (PARAM_SET):

| パラメーター / Parameter | 意味 / Meaning |
|---|---|
| `GEESE_SMOKE = 1` | 機体の現在位置で煙 / smoke where the drone is now |
| `GEESE_SMOKE = 2` | `GEESE_SPOT_N` / `GEESE_SPOT_E`（ポートから北 / 東 m）で煙 / smoke at that spot |
| `RC7` スイッチ High（`RC7_OPTION 300`）| 送信機から手動で / manual alarm from the transmitter |

**嶋田さんが決める値 / Values for the team to decide** (パラメーターで変更可 / all are parameters):
`GEESE_RADIUS` 15 m, `GEESE_LAPS` 2, `GEESE_INSP_ALT` 25 m, `GEESE_RTN_ALT` 35 m, `GEESE_RESERVE` 20 %,
`GEESE_MARGIN` 1.3, `GEESE_PHOTOS` 8 / lap, `GEESE_ORB_SPD` 3 m/s, `GEESE_ENABLE` 1.

## 開発中に見つけたこと / Found during development

**Lua カスタムモードでは位置指令が効かない（ArduPilot 4.8-dev / master、2026 年 12 月時点）。**
`vehicle:set_target_pos_NED()` / `set_target_location()` は `true` を返しますが、機体は動きません。
`Copter.cpp` がこれらの指令を標準の GUIDED モード（`mode_guided`）に書き込む一方、カスタムモードは別の
GUIDED インスタンスで、速度制御（VelAccel）のまま位置目標を読まないためです。速度指令（`set_target_velaccel_NED`）は
共有されるので効きます。そこで `geese.lua` は Lua 側で位置制御（距離に応じて減速する速度指令）をしています。
ArduPilot に報告済み: [ArduPilot/ardupilot#35708](https://github.com/ArduPilot/ardupilot/issues/35708)（最小再現スクリプト付き）。
**Position targets are ignored in Lua custom modes** (ArduPilot 4.8-dev / master, Dec 2026): they return `true` but the
drone does not move, because `Copter.cpp` writes them into the stock `mode_guided` object while the custom mode is a
separate GUIDED instance that stays in velocity control. Velocity targets are shared, so `geese.lua` runs its own
position controller with velocity commands.
Reported to ArduPilot with a minimal SITL reproduction: [ArduPilot/ardupilot#35708](https://github.com/ArduPilot/ardupilot/issues/35708).

## 制限と次の一歩 / Limits and next steps

- SITL のみで確認。実機では消費率・速度が違うので、`GEESE_MARGIN` と予備を実測で調整すること。
  SITL only; on a real drone, tune the margin and reserve from real flights.
- ArduPilot 4.6/4.7 ではパラメーター名が cm 単位（`WPNAV_SPEED` など）。スクリプトは両方読めますが、`geese.parm` は 4.8 の名前です。
  4.6/4.7 use cm parameter names; the script reads both, `geese.parm` uses the 4.8 names.
- 次: 日比さんの検知とつなぐ、精密着陸（AprilTag）、C++ 版（渋谷先生の Myfirst テンプレート）が必要なら移植。
  Next: connect the real smoke detection, precision landing at the port, a C++ port if the course needs one.
