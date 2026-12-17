"""G2T1 and G2T2. Independent durable upload queue and task-one telemetry reports."""
from bisect import bisect_left
from collections import namedtuple
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import struct
from time import time
from zlib import crc32

HEADER = struct.Struct("<4s15I8I24i32s16s")
FRAME = struct.Struct("<IiiIIhHhhHHHh12B8s8s")
PART = 288
Frame = namedtuple("Frame", "us left_ticks right_ticks imu_us mm yaw10 pulse steer1000 diff1000 "
                   "speed map_mm flags age_us left right request limit track line lap n miss "
                   "confidence weight isolated raw delta10")
PARAMS = ("left_ticks_per_m right_ticks_per_m dark_high reverse_sensors steer_left_us "
          "steer_center_us steer_right_us steer_kp_milli steer_kd_ms track_steer_rate "
          "track_diff_assist_pct track_split_bias_pct track_right_steer_pct imu_gain_pct "
          "track_accel_pct_s track_decel_pct_s track_filter_ms tail_peak_pct track_fast_steer_pct "
          "track_tight_steer_pct track_steer_limit_pct track_diff_start_mm_s track_width_channels "
          "track_width_tolerance").split()


def require(ok):
    if not ok:
        raise ValueError("invalid training packet")


# Independently decodable blocks. The SQLite payload remains the original
# 64-byte frame format for old exports and side-by-side analysis.
BLOCK = 240
FIXED = (0,1,4,8,12,13,16,20,34,35,57,58,59,60)
COMMON = (22,24,26,28,36,37,40,41)
RARE = (2,3,5,6,7,9,10,11, 14,15,17,18,19,21,23,25,
        27,29,30,31,32,33,38,39, 42,43,44,45,46,47,48,49,
        50,51,52,53,54,55,56,61, 62,63)
assert sorted(FIXED+COMMON+RARE)==list(range(64))


def decompress(data,count):
    require(1<=count<=1152 and 16*count<=len(data)<=72*count)
    out=bytearray()
    i=0
    try:
        for j in range(count):
            if j%BLOCK==0:
                frame=bytearray(64)
            common,groups=data[i],data[i+1]
            require(groups<64)
            i+=2
            for k in FIXED:
                frame[k]=data[i]
                i+=1
            while common:
                low=common & -common
                frame[COMMON[low.bit_length()-1]]=data[i]
                common-=low
                i+=1
            while groups:
                group=groups & -groups
                mask=data[i]
                require(mask>0)
                i+=1
                start=(group.bit_length()-1)*8
                while mask:
                    low=mask & -mask
                    frame[RARE[start+low.bit_length()-1]]=data[i]
                    i+=1
                    mask-=low
                groups-=group
            out.extend(frame)
    except IndexError as exc:
        raise ValueError("truncated training data") from exc
    require(i==len(data))
    return bytes(out)


def check_probe(packet):
    # Byte zero is always explicit. All optional bytes differ on each frame.
    require(len(packet)==18680)
    stop=4+72*240
    decoded=decompress(packet[4:stop],240)
    require(decoded==bytes((i*31+j)&255 for i in range(240) for j in range(64)))
    end=len(packet)-(28 if packet[:4]==b"G2H5" else 12 if packet[:4]==b"G2H4" else 4)
    require(packet[stop:end]==bytes(i&255 for i in range(stop,end)))
    if packet[:4]==b"G2H5":
        n,total,peak,bad,boot,capacity=struct.unpack_from("<6I",packet,end)
        require(capacity<=1920*1024 and capacity%64==0)
        print(f"G2H5 probe {boot:08x} capacity={capacity} n={n} total_us={total} peak_us={peak} invalid={bad}",flush=True)
        return b"ready45"
    if packet[:4]==b"G2H4":
        boot,capacity=struct.unpack_from("<II",packet,end)
        require(capacity<=1920*1024 and capacity%64==0)
        print(f"G2H4 probe {boot:08x} capacity={capacity}",flush=True)
        return b"ready44"
    return b"ready2"


def metadata(header):
    h = HEADER.unpack(header)
    limit = {b"G2T1":19200,b"G2T2":81920}.get(h[0],0)
    require(1 <= h[9] <= limit and 0 <= h[10] <= h[7] <= 8
            and 1 <= h[7] and 1 <= h[6] <= 100 and 1000 <= h[8] <= 65535)
    m = dict(zip(("boot serial epoch options map request goal length frames laps overflow "
                  "max_copy_us copy_us max_loop_us start").split(), h[1:16]))
    m.update(lap_ms=h[16:16+m["laps"]], params=dict(zip(PARAMS,h[24:48])),
             reason=h[-2].split(b"\0")[0].decode("ascii"),
             version=h[-1].split(b"\0")[0].decode("ascii"))
    require(m["version"] in ("1.6.41-g2","1.6.42-rc-g2","1.6.42-g2","1.6.44-g2","1.6.45-g2","1.6.46-g2","1.6.47-g2","1.6.48-g2") if h[0]==b"G2T2" else m["version"]=="1.6.40-g2")
    if m["version"] in ("1.6.46-g2","1.6.47-g2","1.6.48-g2"):
        m["finish_extra_cm"]=m["options"]>>16
        require(m["finish_extra_cm"]<=500)
        m["options"]&=65535
    m["group"] = [m["request"],m["map"],m["options"] & 99,m["length"],m["goal"],
                  sha256(header[96:192]).hexdigest()[:16]]
    return m


def frames(data):
    for fields in FRAME.iter_unpack(data):
        yield Frame(*fields)


def metrics(rows, begin, end):
    durations = [max(0, min(end,b.us)-max(begin,a.us)) for a,b in zip(rows,rows[1:])]
    durations.append(max(0,end-max(begin,rows[-1].us)))
    lost = [bool(f.flags & 32768) for f in rows]
    total = max(1,sum(durations))
    def mean(values):
        return round(sum(x*d for x,d in zip(values,durations))/total,2)
    def variation(values):
        return sum(abs(b-a) for a,b in zip(values,values[1:]))
    changes = [b.us-a.us for a,b in zip(rows,rows[1:])]
    return dict(ms=round((end-begin)/1000,2), frames=len(rows),
                speed_mm_s=mean(f.speed for f in rows),
                peak_mm_s=max(f.speed for f in rows), abs_yaw_dps=mean(abs(f.yaw10)/10 for f in rows),
                yaw_deg=round(sum(f.yaw10*d for f,d in zip(rows,durations))/1e7,2),
                steer_tv_us=variation([r.pulse for r in rows]),
                diff_tv_pct=variation([r.left-r.right for r in rows]),
                lost_ms=round(sum(d for d,l in zip(durations,lost) if l)/1000,2),
                losses=sum(x and (i==0 or not lost[i-1]) for i,x in enumerate(lost)),
                bridge_frames=sum(bool(f.flags&16) for f in rows),
                rejoin_frames=sum(bool(f.flags&32) for f in rows),
                recovery_frames=sum(bool(f.flags&128) for f in rows),
                bad_imu=sum(not f.flags&1 for f in rows),
                bad_ticks=sum((f.flags&16386)!=16386 for f in rows),
                missed=sum(f.miss for f in rows), empty=sum(f.n==0 for f in rows),
                raw_samples=sum(f.n for f in rows), max_dt_us=max(changes,default=0),
                confidence=mean(f.confidence for f in rows), map_weight=mean(f.weight for f in rows))


def analyze(m,data):
    rows = list(frames(data))
    require(len(rows)==m["frames"] and all(r.n<=8 for r in rows))
    times = [r.us for r in rows]
    mm = [r.mm for r in rows]
    faults = []
    if m["overflow"]: faults.append("buffer_full")
    if m["reason"]!="competition_finished" or m["goal"]!=m["laps"]: faults.append("unfinished")
    if any(b<=a for a,b in zip(times,times[1:])): faults.append("clock")
    if any(b<a for a,b in zip(mm,mm[1:])): faults.append("odometry")
    if any(r.request!=m["request"] or (r.flags>>11 & 3)!=
           ((m["options"]&1)*2+(m["options"]>>1 & 1)) for r in rows):
        faults.append("mode_changed")
    ends = [t*1000 for t in m["lap_ms"]]
    if any(not a<b<=times[-1]+1000 for a,b in zip([0]+ends,ends)): faults.append("lap_clock")
    report = dict(meta=m, faults=faults, laps=[], total=metrics(rows,0,times[-1]),
                  avg_copy_us=round(m["copy_us"]/len(rows),3),
                  control_hz=round((len(rows)-1)*1e6/max(1,times[-1]),2),
                  run_ms=m["lap_ms"][-1] if m["laps"] and not faults else None,
                  eligible=False, sub20=False, sha256=sha256(data).hexdigest())
    if m["version"] in ("1.6.44-g2","1.6.45-g2","1.6.46-g2","1.6.47-g2","1.6.48-g2"):
        # delta10[0] was unused. Preserve the raw packet and old flags exactly.
        tags=[f.delta10[0] for f in rows]
        if m["version"] in ("1.6.45-g2","1.6.46-g2","1.6.47-g2","1.6.48-g2"):
            require(all(t<64 and (not (t&32) or (t&4)) for t in tags))
            report["exit45"]=dict(damped=sum(bool(t&16) for t in tags),warning=sum(bool(t&32) for t in tags))
            tags=[t&15 for t in tags]
        require(all(t in (0,1,3,5,7,13,15) for t in tags))
        report["preview"]=dict(selected=sum(bool(t&1) for t in tags),
            evaluated=sum(bool(t&4) for t in tags), applied=sum(bool(t&8) for t in tags),
            tail_applied=sum((t&10)==10 for t in tags))
        modes={t&3 for t in tags if t&1}
        m["policy"]="mixed" if len(modes)>1 else "preview_tail" if 3 in modes else "preview" if modes else "base"
        if len(modes)>1:faults.append("mode_changed")
        m["group"].extend([m["version"],m["policy"]])
    if any(f in faults for f in ("clock","lap_clock","odometry")): return report
    # Preserve the full trace for diagnostics, but keep post-lap motion
    # outside all timed laps and training segments.
    if m.get("finish_extra_cm") and ends and m["laps"]==m["goal"]:
        i=bisect_left(times,ends[-1])
        report["extension"]=dict(start_frame=i,requested_cm=m["finish_extra_cm"],
            travel_mm=mm[-1]-mm[min(i,len(mm)-1)],ms=max(0,(times[-1]-ends[-1])/1000))
    start = 0
    length = m["length"]
    for i,end in enumerate(ends):
        a,b = bisect_left(times,start),bisect_left(times,end)
        if a>=b:
            faults.append("empty_lap")
            break
        origin=mm[a]
        span=mm[min(b,len(mm)-1)]-origin
        lap=metrics(rows[a:b],start,end)
        lap.update(number=i+1, start_frame=a, stop_frame=b, distance_mm=span,
                   phase="start" if not i else "rolling", segments=[], clean=False)
        report["laps"].append(lap)
        if abs(span-length)>length*.12:
            faults.append("lap_distance")
            continue
        # Normalize observed lap distance to nominal millimetres. Interpolate
        # boundary times, preserving half-open frame ranges for later export.
        def boundary(x):
            if not x: return a,start
            if x==length: return b,end
            target=origin+span*x/length
            j=bisect_left(mm,target,a,b)
            if j>=len(mm): return b,end
            t=times[j-1]+(target-mm[j-1])*(times[j]-times[j-1])/max(1,mm[j]-mm[j-1])
            return j,min(end,max(start,t))
        for x in range(0,length,500):
            y=min(x+500,length)
            u,t0=boundary(x)
            v,t1=boundary(y)
            if u>=v or t1<=t0:
                faults.append("segment_gap")
                break
            s=metrics(rows[u:v],t0,t1)
            s.update(mm=x, end_mm=y, start_frame=u, stop_frame=v,
                     entry_mm_s=rows[u].speed, exit_mm_s=rows[v-1].speed)
            lap["segments"].append(s)
        start=end
    for lap in report["laps"]:
        for s in [lap]+lap["segments"]:
            s["clean"]=not faults and not any(s[k] for k in (
                "losses","missed","bad_ticks","bad_imu","empty","recovery_frames","rejoin_frames",
                "bridge_frames")) and s["max_dt_us"]<=10000
        lap["clean"] &= bool(lap["segments"]) and all(s["clean"] for s in lap["segments"])
    report["eligible"]=not faults and bool(report["laps"]) and all(l["clean"] for l in report["laps"])
    report["sub20"]=report["eligible"] and m["goal"]==2 and report["run_ms"]<20000
    return report


class TrainingStore:
    def __init__(self,root):
        root=Path(root)
        root.mkdir(exist_ok=True,parents=True)
        self.db=root/"runs.sqlite3"
        with closing(sqlite3.connect(self.db)) as db:
            db.executescript("""
                CREATE TABLE IF NOT EXISTS runs(
                    id TEXT PRIMARY KEY, header BLOB NOT NULL, received INTEGER NOT NULL,
                    saved INTEGER, report TEXT);
                CREATE TABLE IF NOT EXISTS chunks(
                    id TEXT NOT NULL, pos INTEGER NOT NULL, payload BLOB NOT NULL,
                    PRIMARY KEY(id,pos));
            """)

    def accept(self,packet):
        require(248<len(packet)<=18680 and crc32(packet[:-4])==int.from_bytes(packet[-4:],"little"))
        if packet[:4] in (b"G2H2",b"G2H4",b"G2H5"):
            return check_probe(packet)
        if packet[:4]==b"G2H1":
            require(len(packet)==18680 and packet[4:-4]==(bytes(range(256))*73)[4:18676])
            return b"ready"
        header=packet[:240]
        m=metadata(header)
        key=f"{m['boot']:08x}-{m['serial']:08x}"
        off=int.from_bytes(packet[240:244],"little")
        if header[:4]==b"G2T2":
            count=int.from_bytes(packet[244:246],"little")
            end=off+count
            require(off%BLOCK==0 and off<end<=m["frames"] and
                    (end==m["frames"] or count%BLOCK==0))
            body=decompress(packet[246:-4],count)
        else:
            end=min(m["frames"],off+PART)
            body=packet[244:-4]
            require(off%PART==0 and off<end and len(body)==64*(end-off))
        with closing(sqlite3.connect(self.db)) as db, db:
            db.execute("BEGIN IMMEDIATE")
            db.execute("INSERT OR IGNORE INTO runs(id,header,received) VALUES (?,?,0)",(key,header))
            old,n=db.execute("SELECT header,received FROM runs WHERE id=?",(key,)).fetchone()
            require(old==header and off<=n)
            if off<n:
                row=db.execute("SELECT payload FROM chunks WHERE id=? AND pos=?",(key,off)).fetchone()
                require(row and row[0]==body)
            else:
                db.execute("INSERT INTO chunks VALUES(?,?,?)",(key,off,body))
                db.execute("UPDATE runs SET received=? WHERE id=?",(end,key))
                if end==m["frames"]:
                    data=b"".join(r[0] for r in db.execute(
                        "SELECT payload FROM chunks WHERE id=? ORDER BY pos",(key,)))
                    result=analyze(m,data)
                    db.execute("UPDATE runs SET saved=?, report=? WHERE id=?",
                               (int(time()),json.dumps(result,separators=(",",":")),key))
        return f"{m['boot']}:{m['serial']}:{end}".encode()

    def recent(self):
        with closing(sqlite3.connect(self.db)) as db:
            result=[]
            for key,saved,body in db.execute(
                    "SELECT id,saved,report FROM runs WHERE saved IS NOT NULL ORDER BY saved DESC,rowid DESC LIMIT 30"):
                r=json.loads(body)
                m=r["meta"]
                result.append(dict(id=key,saved=saved,group=m["group"],reason=m["reason"],
                    version=m["version"],policy=m.get("policy","base"),preview=r.get("preview"),
                    frames=m["frames"],lap_ms=[l["ms"] for l in r["laps"]],run_ms=r["run_ms"],
                    clean=r["eligible"],sub20=r["sub20"],faults=r["faults"],total=r["total"],
                    avg_copy_us=r["avg_copy_us"],max_copy_us=m["max_copy_us"],control_hz=r["control_hz"]))
            return result

