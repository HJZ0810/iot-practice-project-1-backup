# AI 模型文件

本目录为三个端侧 AI 模型的快捷入口（与最新归档版本 `84-ESP32-S3-G2双弯独立计距与白区出口修复固件`（1.6.62-g2）的 `main/` 内对应文件逐字节一致；源文件以各版本归档为准）。

| 文件 | 说明 | 大小 | 调用入口 |
|---|---|---:|---|
| `g2_preview.h` | G2 AI 驾驶预测模型：`g2_off` / `g2_on` 两套权重（各 7,136 字节，36→32→16→4 MLP） | 65,918 B | `main/race_preview.c` → `race_preview_apply()` → `g2_preview()` |
| `gray_weights.h` | 灰度黑线识别 AI 权重（INT8） | 22,904 B | `main/gray_model.c` → `gray_model_predict()` ← `main/ai_track.c` → `ai_observer_update()` |
| `patch_tree.h` | 补丁分类决策树（156 字节，由 `model57/train.py` 生成） | 1,067 B | `main/patch_ai.h` → `patch_step()` |

完整工程、文档与验证记录见 `01-工程/84-ESP32-S3-G2双弯独立计距与白区出口修复固件/`。
