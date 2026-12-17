from pathlib import Path
import hashlib,numpy as np,json,sys
root=Path(__file__).resolve().parents[1]
stage=Path(sys.argv[1])
app=(root/'firmware/trail_car.bin').read_bytes()
elf=(stage/'build/trail_car.elf').read_bytes()
assert app[176:208]==hashlib.sha256(elf).digest()
assert b'1.6.59-g2' in app[:128] and b'?ota=1' in app and b'G2H5' not in app
for marker in [b'G2T2',b'?training=1',b'/api/training',b'/api/log',b'/api/trace-']:
 assert marker not in app,marker
for sym in [b'test_log_state',b'test_log_command',b'test_log_wire',b'test_log_next',b'test_log_network',b'test_log_ir',b'training_init',b'training_sample',b'training_packet',b'training_finish',b'track_record_prepare',b'track_record_raw',b'track_record_status',b'track_record_stop']:
 assert sym+b'\0' not in elf,sym
for sym in [b'capture_track_sample',b'board_track_raw',b'line_follow_with_feedback',b'ai_observer_update',b'race_preview_apply',b'mission_update']:
 assert sym in elf,sym
print('PASS no training, trace, event logger, upload path or recorder endpoints in firmware')
for f in ['ai_track.c','gray_weights.h','parameters.def']:
 assert (root/'main'/f).read_bytes()==(root.parent/'1.6.50-g2/main'/f).read_bytes()
assert b'exit_min_deg' in app and b'exit_max_deg' in app
prior=(root.parent/'1.6.58-g2/main/settings.c').read_text()
current=(root/'main/settings.c').read_text()
assert prior==''.join(row for row in current.splitlines(True) if 'exit_min_deg' not in row and 'exit_max_deg' not in row).replace('SETTINGS_VERSION 32U','SETTINGS_VERSION 31U')
print('PASS unchanged optical AI, previous settings retained, exit shot parameter added')
import re
for typename,part,size,values in re.findall(r'static const (\w+)_t (gray_\w+)\[(\d+)\] = \{([^}]+)\}',(root/'main/gray_weights.h').read_text()):
 data=np.array(list(map(int,re.findall(r"-?\d+",values))),dtype=typename).tobytes()
 assert data in app and data in elf,part
 print('PASS embedded',part,len(data))
for name in ['off','on']:
 z=np.load(root.parent/'1.6.45-g2'/'model45'/('first_'+name+'.npz'))
 b=b''.join(z[k].astype('<f4').tobytes()for k in 'wbucvd')+(z['blend']*np.array([.36,.135,27.,65.])).astype('<f4').tobytes()
 assert app.count(b)==1 and elf.count(b)>=1
 print('PASS embedded',name,len(b),'bytes',hashlib.sha256(b).hexdigest())
for f in ['main/parameters.def','main/g2_preview.h','partitions.csv']:
 assert (root/f).read_bytes()==(root.parent/'1.6.45-g2'/f).read_bytes()
for f in ['main/exit_shot.h','main/patch_tree.h','main/patch_ai.h','main/board.c','main/runtime_api.h','main/marker_hints.h','main/pan_servo.h','main/prepan_control.h','main/mission.h','main/white_exit.h','main/line_follow.h','main/race_nav.c','main/race_nav.h','main/race_lane.h','main/ai_track.c','main/gray_model.c','main/gray_weights.h','main/mission.c','main/settings.c','main/settings.h','main/setup_web.c','main/app_main.c','main/race_preview.h','main/race_preview.c','main/g2_preview.h','main/line_follow.c','main/cloud_control.c','main/lan_ota.c','main/CMakeLists.txt']:
 assert (root/f).read_bytes()==(stage/f).read_bytes()
print('PASS version 1.6.59-g2 / previous parameters and partitions / ELF',app[176:208].hex())
print('SHA256',hashlib.sha256(app).hexdigest())


tree_text=(root/'main/patch_tree.h').read_text().split('patch_tree[][4]={',1)[1].split('};',1)[0]
tree_bytes=bytes(map(int,re.findall('[0-9]+',tree_text)))
assert len(tree_bytes)==156 and tree_bytes in app and tree_bytes in elf
print('PASS embedded patch classifier',len(tree_bytes),'bytes')
