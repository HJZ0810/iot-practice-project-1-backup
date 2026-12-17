# AI 模型文件

本目录为三套端侧 AI 模型的快捷入口，与 [84 号归档工程（1.6.62-g2）](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/) 的 `main/` 内同名文件逐字节一致；源文件以各版本归档为准。三套模型均为纯 C 内联推理，不依赖外部推理服务。

| 文件 | 说明 | 大小 | 调用入口 |
|---|---|---:|---|
| [g2_preview.h](g2_preview.h) | 驾驶预测模型：`g2_off` / `g2_on` 两套权重（各 7,136 字节，36→32→16→4 MLP） | 65,918 B | [race_preview.c](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/main/race_preview.c) → `race_preview_apply()` → `g2_preview()` |
| [gray_weights.h](gray_weights.h) | 灰度黑线识别权重（INT8） | 22,904 B | [gray_model.c](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/main/gray_model.c) → `gray_model_predict()` ← [ai_track.c](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/main/ai_track.c) → `ai_observer_update()` |
| [patch_tree.h](patch_tree.h) | 补丁分类决策树（39 节点 / 156 字节） | 1,067 B | [patch_ai.h](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/main/patch_ai.h) → `patch_step()` |

## 驾驶预测模型（g2_preview.h）

- 权重：`g2_off`（甩尾关）/ `g2_on`（甩尾开），各 7,136 字节；`g2_model { float w[1152], b[32], u[512], c[16], v[64], d[4], scale[4]; }`
- 网络：36 → 32（ReLU）→ 16（ReLU）→ 4 路残差输出；转向、差速经一阶平滑（系数 0.4）
- 输入 36 维：5 个时窗（0 / 10 / 25 / 50 / 100 ms）× 6 特征（黑线中心与宽度、舵量、差速 ÷0.42、偏航角速度 ÷120、车速 ÷1100）+ 油门请求 ÷100、左右轮 tick 差 ÷300、tick 和 ÷1600、当前线位与宽度、尾段标志
- 输出 4 路：转向、差速、偏航角速度、车速（基准值 + 输出 × scale，幅值限幅）
- 观测窗口：21 个 5 ms 观测（85–115 ms）；启用门：`preview_selected()`（竞速、无地图、100% 油门、AI 开、差速开）及内部/外部前置条件
- 调用链：[race_preview.c](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/main/race_preview.c) `race_preview_apply()` → `g2_preview()`；循环调用点 [app_main.c](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/main/app_main.c)
- 训练导出：[model45/](01-工程/67-ESP32-S3-G2双模型与出弯优化固件/model45/)（`dataset.py`、`export.py`、`off.npz`、`on.npz`、`manifest.json`）

## 灰度识别模型（gray_weights.h）

- INT8 权重，22,904 字节；输入 48 ms 的 8 路灰度历史（1 ms 采样、黑 = 1、OUT1 为 bit0）
- 输出：可见性（NO_LINE / AMBIGUOUS / VISIBLE）、线位掩码、中心半间距、趋势与置信 margin

## 补丁分类决策树（patch_tree.h）

- 39 节点 / 156 字节，最长路径 6 次比较；由 [model57/train.py](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/model57/train.py) 生成
- 输出：单十字 A（左发）、双十字 B（右发）、白补丁 C（直行不发射）；由 [patch_ai.h](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/main/patch_ai.h) `patch_step()` 调用

完整工程、文档与验证记录见 [84 号归档工程](01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/)。
