# 1.6.29-g2 · 任务一

已烧录并通过独立校验，重启后配置一致。实车速度、方向稳定性与圈速待验证。

- 宽黑带后，横摆较小且编码器有效时，短暂出现中线和边缘共用 16 ms 确认窗口。保留原有通行时间与距离上限，明确偏线仍转入找线。
- 回线后通过姿态、轮差和光学中线检查，连续稳定后提高恢复斜率。保持弯道速度上限和原 P、D。
- 高速差速、关闭甩尾、100% 请求时，直线连续稳定 120 ms 后按编码器均速调节，目标 1100 mm/s，死区 ±12 mm/s，最多减 3.5 个 PWM 百分点。入弯、丢线或传感器失效撤销该修正。稳定居中时减轻小幅差速指令。
- 保留无图模式、手动选图和满圈停车。地图起点未改。无电池或抓地力余量时，满油门仍可能达不到目标。
- 直线模型为满油门 1135 mm/s、每 5 ms 更新 5% 速度差的一阶近似。无法预测实际圈速。20 ms 混合间隔仍有一帧退出直通。

## 主机对照

旧版
Double stripe, 10 ms centre and 10 ms edge: 26/30 bridge frames
Double stripe, 15 ms mixed gap: 25/28 bridge frames, PWM 100.0
Settled rejoin 65 to 100: 305 ms
Straight model 90%: peak 1021.5 final 1021.5 mm/s, PWM 90.00
Straight model 100%: peak 1135.0 final 1135.0 mm/s, PWM 100.00

新版
Double stripe, 10 ms centre and 10 ms edge: 29/30 bridge frames
Double stripe, 15 ms mixed gap: 28/28 bridge frames, PWM 100.0
Settled rejoin 65 to 100: 250 ms
Straight model 90%: peak 1021.5 final 1021.5 mm/s, PWM 90.00
Straight model 100%: peak 1130.5 final 1110.4 mm/s, PWM 97.83
PASS stripe boundary, real loss, settled acceleration, speed trim and corner release

trail_car.bin binary size 0x132b30 bytes. Smallest app partition is 0x177000 bytes. 0x444d0 bytes (18%) free.
SHA-256  cd6fe433fbb6013224517ce08c6e611b34e745ca6f93a106a299c79d597d65a7
Host PASS lines  287
46 source files match stage. Partition unchanged.


## 实车回读

Board 192.168.137.136 1.6.29-g2
idle True [0.0, 0.0] [0, 0]
idle True [0.0, 0.0] [0, 0]
MATCH 88 saved parameters, ready True imu [2, 0, 0, 0] encoders 3
