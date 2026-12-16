# 1.6.28-g2 · 任务一

实车已写入应用分区并独立校验。保留原 88 项配置，在高速差速、关闭甩尾的任务一里调整起步及回线斜率。拉长出弯预判，弯中回线按轮差、陀螺仪和横向误差给恢复进度。保留持续丢线降速和停机处理。

手选「真实赛道2」时沿地图保存的起点和方向发车。以前清除了起点标记，本版保留它。前段渐进增加地图辅助，已有位置附近用宽黑标记修正。持续无有效里程时退出固定起点定位。无图模式继续可用。未修改计圈里程和在线底图。

以下为主机模拟对照，未验证真实圈速。固定起点用模拟的 99 格双圈数据。

旧版
sprint 0 launch 0 to 100 = 1275 ms
50ms loss then centered: minimum 81.5, final 100.0
sprint 1 launch 0 to 100 = 1020 ms
50ms loss then centered: minimum 81.5, final 100.0

新版
sprint 0 launch 0 to 100 = 1275 ms
50ms loss then centered: minimum 81.5, final 100.0
sprint 1 launch 0 to 100 = 825 ms
50ms loss then centered: minimum 81.5, final 100.0
marked origin 265 mm: locked 3960/3960, active curve 1864, finish 265.0 mm
PASS two laps, invalid odometry releases fixed start, unmarked start remains free

trail_car.bin binary size 0x132120 bytes. Smallest app partition is 0x177000 bytes. 0x44ee0 bytes (18%) free.
SHA-256  a898ba56e409213078e6c2cff6b7e5ca2b5db5ce8524d8f22b5f2d84eb88cb87
Host test PASS lines  286

idle True [0.0, 0.0] [0, 0]
idle True [0.0, 0.0] [0, 0]
1.6.28-g2
MATCH 88 saved parameters, ready True imu [2, 0, 0, 0] encoders 3
PD 900 34
