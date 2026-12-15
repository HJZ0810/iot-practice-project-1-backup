# 八路灰度识别和 AI 巡线

模型每次读取最近 48 个按时间排列的 1 ms 灰度样本，输出有效探头、线位、扫动方向及评分差。输入位 0 对应 OUT1，接入前需按车辆设置转换为黑线高电平。固件 1.4.22 的 AI 开关启用高速扫线识别辅助。连续原始灰度与模型同时确认同侧向外扫动后，把最新线位交给原巡线算法。舵机、差速、油门和找线继续由该算法执行。

## 复现

在项目根目录执行。训练只需要 Python 3.12、NumPy 和 Windows GCC，绘图另需 Matplotlib。

```powershell
uv run --python 3.12 --with numpy==2.2.6 python experiments/gray-model/train.py --cc 'D:/mingw64_extract/bin/gcc.exe'
uv run --python 3.12 --with numpy==2.2.6 --with matplotlib==3.10.8 python experiments/gray-model/plot_results.py
uv run --python 3.12 --with numpy==2.2.6 python experiments/gray-model/train_policy.py
```

权重与偏置在 `gray_weights.h`。台架侧用 `gray_model.h` 和 `gray_model.c` 执行整数推理，模型每次约 4,936 次乘加。评分差是最高和次高分类得分之差。真车判定阈值需要用留出的真车数据标定。

## 回放边界

训练、验证、测试按独立仿真序列划分。对照运行项目实际的 C 巡线识别及三帧滤波，使用默认线宽、70% 目标值与同一批合成输入。准确率按有效探头组合完全一致计算，快速扫线定义为 12 ms 内模拟真值移动至少 0.55 个探头间距。对照只评估观测，车身运动由仿真输入指定。图中放大的是既有正确判断也有误判的一段，汇总数字来自完整的 48 条留出序列。

server7 的诊断事件通常相隔 250 ms，可用于记录状态、油门和少量探头快照。训练真车版需要带时间的连续灰度序列，采集建议覆盖直道、连续弯、边缘扫出和恢复，并把 50%、80%、100% 目标档分开标记。训练和验证按整次运行切分，优先用 50% 建立基线，再用 80% 校验高速扫线。100% 留作同赛道受控验证。

## 车端对照采集

在控制页停车后切换「AI 高速识线辅助」。灰度识别权重来自仿真。TCR3 记录包含该时间段是否采用 AI 观测。训练真车版时，按整次运行留出验证数据。固件的记录含灰度采样间隔、规范化灰度位、编码器计数、舵量、左右 PWM、记录时的速度设定和 AI 运行耗时。

车端保留两种模式在 50%、80%、100% 档最近完成的记录，其他目标值各用一个槽位。每趟从起跑最多采集约 120 秒。停车后可在同一 Wi-Fi 下载记录，或在电脑运行自动归档脚本。

```powershell
python tools/collect_track.py --url http://192.168.137.104 --output "$env:LOCALAPPDATA/CodexIoT/trail-car-ai-ab-recordings" --seconds 7200
```

归档脚本检查文件长度和趟次编号，保存二进制记录和对应的 JSON 摘要。灰度流的实测时间间隔用于发现断点。
