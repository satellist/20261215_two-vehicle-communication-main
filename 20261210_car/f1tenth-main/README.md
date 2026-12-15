# Description:
F1TENTH autonomous racing project focusing on localization,
trajectory planning, sensor fusion, and autonomous overtaking.

# SLAM & pure pursuit ros2 diagram
<img width="2004" height="3328" alt="mermaid-diagram" src="https://github.com/user-attachments/assets/bff2e467-73cd-40f3-934f-911c4f6d9f83" />

# 2026-12-10 進度：雙車超車（這台 = 後車 yahboom）

這台車在雙車超車裡當「後車（負責超車的那台）」，跑 `car_overtake`；前車是 chanky（沿中心線自走，程式在它自己的倉庫，見該倉庫 README 的 2026-12-10 段落）。上一次的紀錄見 `../工作紀錄_20261203.md`。

## 今天修改的程式（超車 `car_overtake` 和 GUI ⑨）

以下修改由 yahboom 端完成。

| 檔案 | 內容 |
| --- | --- |
| `src/car_overtake/car_overtake/decision_node.py` | 新參數 `pair_clearance`：兩車車身之間保留的距離（原版寫死 0.05 m，是模擬用的值；範圍 0 到 0.5 m）。新參數 `ego_length`、`ego_width`、`lead_length`、`lead_width`：本車和前車各用自己的三圓盤車身（原版兩台共用地圖資產的 0.51 × 0.27 m；填 0 = 沿用資產值）。rollout 的撞車距離和 selector 的並排門檻都補上兩車半徑差，實際門檻是「本車半徑 + 前車半徑 + `pair_clearance`」。寫死的 0.05 是靠替換 `SingleTrackRollout` 換掉的 |
| `src/car_overtake/car_overtake/inputs_node.py` | 新參數 `ego_center_offset`（預設 0.17 m）和 `opponent_center_offset`（預設 0.0）。TF 的 `base_link` 在後輪軸，演算法要的是車身幾何中心，所以沿車頭方向往前平移。範圍 ±0.5 m |
| `src/car_overtake/launch/overtake.launch.py` | 新 launch 參數：`pair_clearance`（預設 0.15）、四個車身尺寸（預設 0 = 資產值）、兩個 `*_center_offset`，傳給上面兩個節點 |
| `src/car_overtake/car_overtake/build_map_assets.py` | 新參數 `--centering-smoothing`（預設 0.3 m，原本寫死）：參考線的平滑長度。彎太急、車子轉不過去時加大 |
| `src/car_gui/car_gui/overtake_tab.py` | GUI ⑨ 超車新增欄位：車寬和車長（本車 / 前車）、兩車間距、定位點 → 車身中心（本車 / 前車），並即時顯示「並排時兩車中心至少相距」多少。啟動超車時把這些值傳給 launch。**改完要按「停止」再按「啟動」超車系統才會生效** |

## 狀態

- 上面的修改沒有實車超車的測試紀錄，視為**還沒驗證**。
- `git log` 會回報 `fatal: bad object HEAD`：這個倉庫的 git 壞了，今天的修改沒有版本紀錄。修 git 之前，先把整個 `f1tenth-main/` 複製一份備份。

## 待辦

1. 量前車 chanky 的車寬、車長，以及它的定位點（`base_link`）到車身中心的距離。填進 ⑨ 的「前車」欄位；「定位點 → 車身中心」目前預設 0.0。
2. 雙車超車先低速實測。兩車間距從 0.15 m 開始：會擦撞就加大，一直不超車就減小。
3. 前車 chanky 的實車自走還沒跑成功，要先讓前車能穩定繞圈。另外 chanky 連按「自動找位置」會讓 Cartographer 當掉，詳見 chanky 的 README。
4. 修好 git 之後 commit 今天的修改。
