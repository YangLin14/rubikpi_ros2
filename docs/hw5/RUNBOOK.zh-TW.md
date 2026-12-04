# HW5 操作手冊（掃地機器人覆蓋）

架構：沿用 HW4 的 EKF 定位，加上 subsumption 五層行為，優先序由高到低為 Halt、Relocalize、Fence、Cover、Home。行為邏輯在 `robot_control/robot_control/coverage.py`，不依賴 ROS。rover 上用 `coverage_navigator` 執行，Mac 上用 `docs/hw5/hw5_sim.py` 模擬，兩邊執行同一份控制器。

以下 Mac 指令都從 `rubikpi_ros2` 根目錄執行，所有產出放在 `docs/hw5/work/`。

## 0. 不用車也能做的部分（現在就能做）

```bash
cd "$HOME/Documents/UCSD/Graduate/Fall26/CSE276A/rubikpi_ros2"
# 規劃：車道、虛擬圍欄、保證覆蓋範圍
python3 docs/hw5/hw5.py plan --arena docs/hw5/arena.example.json --out docs/hw5/work/plan-example
open docs/hw5/work/plan-example/planned.svg
# 模擬一次並分析
python3 docs/hw5/hw5.py simulate --plan docs/hw5/work/plan-example --out docs/hw5/work/sim/seed0 --verbose
python3 docs/hw5/hw5.py analyze --plan docs/hw5/work/plan-example --run docs/hw5/work/sim/seed0 \
  --out docs/hw5/work/analysis/sim-seed0
open docs/hw5/work/analysis/sim-seed0/coverage.svg
# 20 個隨機種子的統計，用於報告
python3 docs/hw5/hw5.py batch --plan docs/hw5/work/plan-example --out docs/hw5/work/sim/batch --seeds 20
# 模擬攝影機短暫失明（第 60–72 秒），觀察 Relocalize 如何接手
python3 docs/hw5/hw5.py simulate --plan docs/hw5/work/plan-example --out docs/hw5/work/sim/dropout \
  --dropout 60:72 --verbose
# 單元測試
cd robot_control && python3 -m pytest -q test/test_coverage.py && cd ..
```

範例場地的模擬結果：每次約 6 分鐘，保證區域的真實覆蓋率平均 99.9%，車身離牆最近 4.3 cm。`--noise 2` 會把所有誤差加倍，結果仍全部完成，覆蓋率 96–99%。

## 1. 選場地與地標（依 HW4 實際狀況）

HW4 用的是 2.0 m × 3.0 m 場地（題目要求 10 ft × 10 ft）、tag 0–3 各兩張，加上 HW2 的四個物件。HW4 的紀錄顯示，所有被拒絕的觀測和視野外的誤判都來自 YOLO 物件，主要是 cereal_box；tag 沒有出問題。HW5 一次要跑 4–7 分鐘，而 rover 連續 3 次拒絕就會中止，所以要依場地選地標：

| 場地 | 地標 | 範本 | 模擬結果（12 個種子） |
| --- | --- | --- | --- |
| 2 × 3 m（HW4 場地） | 現有 8 張 tag（0–3 各兩張）+ 4 個物件 | `arena.2x3.example.json` | 全部完成，覆蓋約 100%，約 3.6 分鐘，連續拒絕最多 1 次 |
| 2 × 3 m | 只用 8 張 tag | 從上面的範本刪掉四個物件 | 全部完成，0 次拒絕 |
| 10 ft × 10 ft | 現有 8 張 tag + 4 個物件 | （不建議） | 覆蓋可以，但每次拒絕 12–26 次，1/12 會連續拒絕 5 次而中止：物件超過 2 m 後測距偏短 |
| 10 ft × 10 ft | 12 張不同 id 的 tag（0–11） | `arena.example.json` | 全部完成，0 次拒絕，約 6 分鐘 |

結論：

- **能借到 10 ft 場地**：印 tag 4–11，用 `arena.example.json`。
- **只能用 HW4 場地**：用 `arena.2x3.example.json`，現有地標就夠，不用印新 tag。報告中要像 HW4 一樣說明場地小於題目要求。2 × 3 m 時車道會自動沿長邊（y 方向）規劃，共 14 條。

佈置步驟：

1. 用膠帶圍出場地。選一角當原點，沿兩邊標出 +x、+y。
2. 需要 tag 4–11 時：

   ```bash
   python3 docs/hw5/hw5.py tags --ids 4-11 --out docs/hw5/work/tags
   ```

   以 100% 比例列印，用尺確認黑框是 15.1 cm（`tag_node` 預設的 `tag_size`）。
3. 依題目圖，每邊放三個地標，面朝場內，tag 中心高度約與鏡頭同高。同 id 的兩張 tag 放在相對的牆上，至少相隔 1 m。範本已經這樣排好。物件放在 HW4 用過的位置附近，量物件底部中心；tag 量黑框中心在地面上的投影。
4. 量 `robot_radius_m`（HW4：0.16）和 `tool_width_m`（車寬，目前假設 0.20，要實際量）。起點 `start` 用 `[x, y, theta]`，theta 用弧度；範本的起點在左下角，朝 +y。
5. 複製範例，填入量測值，再把 `kind` 改成 `measured`：

```bash
mkdir -p docs/hw5/work
cp -n docs/hw5/arena.2x3.example.json docs/hw5/work/arena.measured.json   # 10 ft 場地改用 arena.example.json
open -e docs/hw5/work/arena.measured.json
python3 docs/hw5/hw5.py plan --arena docs/hw5/work/arena.measured.json --out docs/hw5/work/plan
open docs/hw5/work/plan/planned.svg
python3 docs/hw5/hw5.py batch --plan docs/hw5/work/plan --out docs/hw5/work/sim/batch --seeds 20
```

可調參數（arena JSON）：

| 欄位 | 預設 | 意義 |
| --- | --- | --- |
| `tracking_margin_m` | 0.10 | 目標點離牆的額外距離 |
| `fence_margin_m` | 0.03 | 虛擬牆：估計位置超過這條線就觸發 Fence |
| `cross_track_m` | 0.04 | 假設的偏離車道上限；車道間距 = tool_width − 2 × 此值 |
| `sigma_relocalize_m` | 0.06 | 位置 σ 超過此值就停車重新定位 |
| `max_time_s` | 900 | 時間上限，超過由 Halt 停車 |
| `coverage_goal` | 0.97 | 保證區域覆蓋率達到此值才結束 |
| `return_home` | true | 完成後回起點 |
| `lane_axis` | auto | 車道方向，auto 會沿長邊 |

## 2. 部署到 rover

```bash
# Mac
ssh ubuntu@rover-yang 'mkdir -p ~/hw5/plan ~/ros2_ws/src'
rsync -az robot_control/ ubuntu@rover-yang:~/ros2_ws/src/robot_control/
rsync -az docs/hw5/hw5.py docs/hw5/hw5_sim.py ubuntu@rover-yang:~/hw5/
rsync -az docs/hw5/work/plan/ ubuntu@rover-yang:~/hw5/plan/
ssh ubuntu@rover-yang
# Rover
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws && colcon build --packages-select robot_control && source install/setup.bash
ros2 pkg executables robot_control | grep coverage   # 應看到 coverage_navigator
```

`hw5.py` 在 rover 上只用到 `run`，它直接呼叫 `ros2 run robot_control coverage_navigator`。

## 3. 靜止驗證定位

開三個終端機，每個都先 `source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash`。

```bash
# A
ros2 launch landmark_detector camera_detector_launch.py
# B
ros2 run robot_control motor_control
# C：車放在起點，保持不動
python3 ~/hw5/hw5.py run --plan ~/hw5/plan --out ~/hw5/check_01 --look-only
```

確認 `sightings used` 持續增加、`rejected` 為 0 或很少，估計位置與卷尺量的起點相差 5 cm 以內。在場內各處轉動車子，確認大部分朝向都看得到至少一張 tag，最好是兩張。

## 4. 正式跑並錄影

把整個場地拍進畫面，最好從高處俯拍，影片可以快轉。人守在停止鍵旁。

先跑 60 秒短測，大約 3–4 條車道。這組車道轉向增益（STEER_KP 0.9）只在模擬中調過，要先在實車確認車子不會左右擺盪：

```bash
python3 ~/hw5/hw5.py run --plan ~/hw5/plan --out ~/hw5/test_01 --drive --max-time 60
```

確認沒問題後，把車放回起點跑完整一次：

```bash
python3 ~/hw5/hw5.py run --plan ~/hw5/plan --out ~/hw5/run_01 --drive
```

終端機會顯示目前的層，例如 `layer -> fence`、`layer -> relocalize`。錄影時可以記下時間點，報告中用得到。若出現 `HALT` 或 `ABORT`，保留紀錄，修正後用新目錄重跑。

實車調整：

- 車在車道上左右擺盪：調低 `coverage.py` 的 `STEER_KP`（0.9 → 0.6）。
- 車道一路慢慢偏：調高 `STEER_KI`。
- 太常觸發 Relocalize：把 `sigma_relocalize_m` 放寬到 0.08，或在場內補 tag。

## 5. 分析、報告、PDF

```bash
mkdir -p docs/hw5/work/runs
rsync -az ubuntu@rover-yang:~/hw5/run_01/ docs/hw5/work/runs/run_01/
python3 docs/hw5/hw5.py analyze --plan docs/hw5/work/plan --run docs/hw5/work/runs/run_01 \
  --out docs/hw5/work/analysis/run_01
python3 docs/hw5/hw5.py report --plan docs/hw5/work/plan --results docs/hw5/work/analysis/run_01 \
  --batch docs/hw5/work/sim/batch --out docs/hw5/work/report --video 'https://youtu.be/VIDEO_ID'
# 填寫 HW5_Report.md 的 Interpretation，然後匯出（需要 reportlab 與 rsvg-convert，見 HW4 手冊）
python3 docs/hw5/export_pdf.py docs/hw5/work/report/HW5_Report.md docs/hw5/work/HW5_Report.pdf
open docs/hw5/work/HW5_Report.pdf
```

## 6. 打包

```bash
zip -r ../hw5_code.zip robot_control landmark_detector docs/hw5 \
  -x '*/__pycache__/*' '*/.DS_Store' '*/training/runs/*' '*.pdf' 'docs/hw5/work/sim/*'
unzip -t ../hw5_code.zip
```
