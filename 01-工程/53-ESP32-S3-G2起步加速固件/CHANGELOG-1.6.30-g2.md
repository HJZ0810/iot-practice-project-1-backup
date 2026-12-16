# 1.6.30-g2 · 任务一直线起步
已烧录，独立校验和重启回读均通过。
任务一高速差速、关闭甩尾，起步见中线且姿态稳定时使用分段加速，每次发车只触发一次。以保存的 50 个百分点每秒为基准，PWM 低于 32%、32% 至 78%、78% 以上分段按 250、230、190 个百分点每秒请求。进入弯道、丢线、检测到补丁或传感器异常时退出。出弯回正后的恢复斜率上限从 190 增至 210。保留满油门上限、计圈和停车逻辑。未使用受干扰的服务器数据。

模拟比较的是 PWM 指令时间，实车起步和单圈成绩仍需赛道验证。
旧版
race=1 request=100 speed_model=1 half=475 ms full=825 ms
race=1 request=100 speed_model=0 half=475 ms full=825 ms
race=1 request=60 speed_model=1 half=640 ms full=910 ms
race=0 request=100 speed_model=1 half=820 ms full=1275 ms

新版
race=1 request=100 speed_model=1 half=245 ms full=485 ms
race=1 request=100 speed_model=0 half=245 ms full=485 ms
race=1 request=60 speed_model=1 half=640 ms full=910 ms
race=0 request=100 speed_model=1 half=820 ms full=1275 ms
PASS one launch per start, stripe, loss, edge, yaw, invalid sensors and stalled encoder
Settled rejoin 65 to 100: 235 ms
Host PASS lines  288
SHA-256  27f11c18c1c03f00b7ed83cfb7a8d01a86d280d68f41e33061bebc7448872169
Board 192.168.137.136 1.6.30-g2
idle True [0.0, 0.0] [0, 0]
idle True [0.0, 0.0] [0, 0]
MATCH 88 saved parameters, ready True imu [2, 0, 0, 0] encoders 3