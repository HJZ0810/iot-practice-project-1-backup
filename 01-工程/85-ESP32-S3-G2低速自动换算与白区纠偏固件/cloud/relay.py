"""Single-car relay. The board pulls only the listed local control operations."""
from collections import deque
from dataclasses import dataclass
from functools import partial
from hmac import compare_digest
from hashlib import sha256
import hmac
import secrets
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address, IPv4Network
from pathlib import Path
from threading import Condition
from time import monotonic, time
import json
import os
import re
import sqlite3
import struct
import math

from training_store import TrainingStore
from cloud_ota import Mailbox
from course_store import CourseStore, InvalidCourse
from live_fit import LiveFit, fit, previous_race


APP = Path(__file__).resolve().parent
DB = Path(os.environ.get("STATE_DIRECTORY", str(APP))) / "trail-events.sqlite3"
MAX_EVENTS = 48000
SESSION_SECONDS = 180 * 86400
WEB_ORIGIN = "https://iot.luo-jin-ai.com"
ONLINE_WINDOW = 4.0
PRIVATE_NETWORKS = tuple(IPv4Network(block) for block in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16"))


@dataclass
class Job:
    id: int
    kind: str
    body: bytes
    expires: float
    result: tuple[int, bytes] | None = None


class Relay:
    def __init__(self):
        self.condition = Condition()
        self.live_fit = LiveFit()
        self.training = TrainingStore(DB.parent / "training")
        self.ota = Mailbox(DB.parent / "ota")
        self.queue = deque()
        self.pending = {}
        self.latest_keep = None
        self.next_id = int(time()) % 2_000_000_000
        self.last_seen = float("-inf")
        self.boot = None
        self.snapshot = b""
        self.lan_key = ""
        self.token = os.environ["TRAIL_DEVICE_TOKEN"]
        self.pair_hash = (APP / "pair.sha256").read_text("ascii").strip()
        if not re.fullmatch("[0-9a-f]{64}", self.pair_hash):
            raise ValueError("Invalid controller pairing configuration")
        self.session_key = hmac.digest(self.token.encode(), b"trail-web-v1:" + self.pair_hash.encode(), "sha256")
        self.db = sqlite3.connect(DB, check_same_thread=False)
        self.courses = CourseStore(self.db)
        with self.db:
            self.db.execute("CREATE TABLE IF NOT EXISTS logs(boot INTEGER, seq INTEGER, "
                            "received INTEGER, payload BLOB, PRIMARY KEY(boot, seq))")
            self.db.execute("CREATE TABLE IF NOT EXISTS ir_events(boot INTEGER, seq INTEGER, "
                            "received_ms INTEGER, payload BLOB, PRIMARY KEY(boot,seq))")

    def online(self):
        return monotonic() - self.last_seen < ONLINE_WINDOW

    def accept(self, boot, ack_id, code, answer, state, events, lan_key="", live=None):
        with self.condition:
            if self.boot is not None and self.boot != boot:
                for job in self.pending.values():
                    job.result = (409, "小车已复位，请重新操作".encode())
                self.queue.clear()
                self.latest_keep = None
            self.boot, self.last_seen, self.snapshot = boot, monotonic(), state
            # Competition firmware supplies current state only. Do not
            # accumulate trajectory samples or persist a stray event.
            if live is not None and live.get("firmware") in ("1.6.49-g2","1.6.50-g2","1.6.51-g2","1.6.52-g2","1.6.53-g2","1.6.54-g2","1.6.55-g2","1.6.56-g2","1.6.57-g2","1.6.58-g2","1.6.59-g2","1.6.60-g2","1.6.61-g2","1.6.62-g2","1.6.63-g2"):
                if self.live_fit.key is not None:
                    self.live_fit=LiveFit()
                events=()
            elif live is not None:
                self.live_fit.add(boot,live)
            self.lan_key = lan_key if re.fullmatch("[0-9a-f]{32}", lan_key) else ""
            if ack_id in self.pending and 200 <= code <= 599:
                self.pending[ack_id].result = (code, answer)
            if events:
                now = int(time())
                with self.db:
                    self.db.executemany("INSERT OR IGNORE INTO logs VALUES (?,?,?,?)",
                                        [(boot, seq, now, row) for seq, row in events])
                    ir_rows=[(boot,seq,int(time()*1000),row) for seq,row in events
                             if json.loads(row).get("event","") in
                             ("ir_begin","ir_ack","ir_rx","ir_end")]
                    self.db.executemany("INSERT OR IGNORE INTO ir_events VALUES (?,?,?,?)",ir_rows)
                    self.db.execute(
                        "DELETE FROM logs WHERE rowid <= (SELECT rowid FROM logs ORDER BY rowid "
                        "DESC LIMIT 1 OFFSET ?)", (MAX_EVENTS,))
            self.condition.notify_all()
            while self.queue:
                job = self.queue.popleft()
                if job.id in self.pending and job.result is None and monotonic() < job.expires:
                    return f"{job.id}\n{job.kind}\n".encode() + job.body
            keep, self.latest_keep = self.latest_keep, None
            if keep and monotonic() < keep.expires:
                return f"{keep.id}\ncmd\n".encode() + keep.body
            return b""

    def request(self, kind, body):
        with self.condition:
            if not self.online():
                return 503, "小车未连接服务器".encode()
            safety_stop = kind == "cmd" and body == b"stop"
            if kind == "cmd" and body.startswith(b"keep,"):
                self.next_id += 1
                self.latest_keep = Job(self.next_id, kind, body, monotonic() + 0.75)
                return 202, b""
            if len(self.pending) >= 12 and not safety_stop:
                return 429, "上一项操作仍在等待车端回应".encode()
            if safety_stop:
                self.latest_keep = None
                for queued in self.queue:
                    queued.result = (409, "已取消，停车优先".encode())
                self.queue.clear()
                self.condition.notify_all()
            self.next_id += 1
            command = kind == "cmd"
            # Keep a short lifetime for nonzero motion. Stop and configuration may wait longer.
            age = 1.20 if command and not safety_stop else 2.4
            job = Job(self.next_id, kind, body, monotonic() + age)
            self.pending[job.id] = job
            if safety_stop:
                self.queue.appendleft(job)
            else:
                self.queue.append(job)
            try:
                if self.condition.wait_for(lambda: job.result is not None, 3.5):
                    return job.result
                return 504, "车端未及时确认，请查看小车状态。".encode()
            finally:
                self.pending.pop(job.id, None)
                if job in self.queue:
                    self.queue.remove(job)

    def logs(self):
        with self.condition:
            rows = self.db.execute(
                "SELECT boot, received, payload FROM logs ORDER BY rowid DESC LIMIT 400").fetchall()
        output = []
        for boot, received, payload in reversed(rows):
            item = json.loads(payload)
            item["boot"] = boot
            item["received_unix"] = received
            output.append(json.dumps(item, separators=(",", ":")).encode())
        return b"\n".join(output) + (b"\n" if output else b"")


    def ir_events(self):
        with self.condition:
            rows=self.db.execute("SELECT boot,received_ms,payload FROM ir_events "
                                 "ORDER BY rowid DESC LIMIT 200").fetchall()
        result=[]
        for boot,received,payload in rows:
            item=json.loads(payload)
            item.update(boot=boot,server_received_unix_ms=received)
            result.append(item)
        return json.dumps(result,separators=(",",":")).encode()


# Sensor acquisition remains local. Expand the compact uplink into the
# original dashboard and SQLite schemas before any consumers see it.
def _fields(data, strings, words, floats):
    parts=data.split(b"\0",strings)
    if len(parts)!=strings+1 or len(parts[-1])!=4*(words+floats):
        raise ValueError("invalid telemetry size")
    values=struct.unpack("<%dI%df"%(words,floats),parts[-1])
    if not all(map(math.isfinite,values[words:])):
        raise ValueError("invalid telemetry value")
    return [s.decode("ascii") for s in parts[:-1]],list(values[:words]),values[words:]


def _signed(values,*positions):
    for i in positions:
        if values[i]>=2**31:
            values[i]-=2**32


def expand_state(data):
    split=data.startswith(b"G32")
    angle=split or data.startswith(b"G31")
    early=angle or data.startswith(b"G30")
    timed=early or data.startswith(b"G29")
    extra=timed or data.startswith(b"G28")
    (version,state,notice,ip,rx),v,f=_fields(data[3:],5,136 if split else 135 if angle else 133 if early else 131 if timed else 107 if extra else 106,4)
    _signed(v,12,13,14,15,24,52,53,54,55,57,63,64,66,78,79,80,87,88,92,94,96,97)
    body=dict(firmware=version,state=state,notice=notice,sta_ip=ip,ir_rx=rx,
        epoch=v[0],ready=bool(v[1]),can_preview=bool(v[2]),launch_ready=bool(v[3]),
        servo_pwm_ok=bool(v[4]),raw=v[5],track=v[6],line_mask=v[7],line_width=v[8],
        line_offset=round(f[0],2),steer_pct=round(f[1]),track_speed=v[9],
        track_differential=bool(v[10]),track_ai=bool(v[11]),ticks=v[12:14],
        duty=[round(n,1) for n in f[2:]],steer=v[14],pan=v[15],servo_read=v[16:18],
        servo_period=v[18:20],ir_addr=v[20],ir_eval=v[21],ir_codes_v2=True,
        ir_ack=v[22:26],course=v[26:30],timing=v[30:33],api_version=2,drive_v2=v[33:36],
        tail_stop=v[36:40],isolated=v[40],auto_laps=2,capture=v[41:43],pulse_count=v[43],
        drift=v[44:49],lan_control=True,map_marks=True,encoders=v[49],requested_speed=v[50],
        map_control=bool(v[51]),nav=v[57:60],position=v[60:63],pan_deg=v[63:65],
        prepan=v[65:67],ir_burst=v[67:69],task=v[69:76],observed=v[76:85],
        path=v[85:91],imu=v[91:95],lap_length_mm=v[95],uturn=v[96:98],laps=v[98:106])
    if extra:body["finish_extra_cm"]=v[106]
    if split:body["exit_second_cm"]=v[135]
    if angle:body["exit_angles"]=v[133:135]
    if early:body.update(exit_shot_cm=v[131],exit_shot=v[132])
    if timed:body["splits"]=v[107:107+3*min(8,v[72]+1)] if v[69]==2 else []
    body["pivot" if v[69]==2 and v[93] and not v[1] and not v[2] else "body_turn"]=v[52:57]
    return body


def expand_logs(data):
    offset=0
    while offset<len(data):
        size=int.from_bytes(data[offset:offset+2],"little")
        offset+=2
        if not 0<size<=447 or offset+size>len(data):
            raise ValueError("invalid log frame")
        row=data[offset:offset+size]
        offset+=size
        if row.startswith(b"{"):
            yield row.rstrip(b"\n")
            continue
        if not row.startswith(b"E"):
            raise ValueError("unknown log frame")
        (event,state,reason),v,f=_fields(row[1:],3,27,2)
        _signed(v,5,6,18,19,21,22,25,26)
        item=dict(seq=v[0],ms=v[1],event=event,state=state,reason=reason,
            ok=bool(v[2]),ai=bool(v[3]),speed=v[4],value=v[5],direction=v[6],
            raw=v[7],track=v[8],line=v[9],imu=v[10:12],ep=v[12],req=v[13],
            phase=v[14],flags=v[15],mm=v[16],map=v[17],gz=v[18],turn_err=v[19],
            rejoin=v[20],steer_us=v[21],pan_us=v[22],servo_read=v[23:25],
            duty=[round(n,1) for n in f],ticks=v[25:27])
        yield json.dumps(item,separators=(",",":")).encode()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def __init__(self, *args, relay, **kwargs):
        self.relay = relay
        super().__init__(*args, **kwargs)

    def log_request(self, code="-", size="-"):
        if str(code).startswith("5"):
            super().log_request(code, size)

    def signature(self, payload):
        return hmac.new(self.relay.session_key, payload.encode("ascii"), "sha256").hexdigest()

    def paired(self):
        match = re.search(r"(?:^|;\s*)__Secure-trail=([0-9]{10}\.[0-9a-f]{32})\.([0-9a-f]{64})(?:;|$)",
                          self.headers.get("Cookie", ""))
        return bool(match and int(match[1][:10]) > time() and compare_digest(self.signature(match[1]), match[2]))

    def pair(self):
        try:
            raw = self.read_body(64)
        except (ValueError, TimeoutError):
            self.close_connection = True
            return self.respond(400)
        if not compare_digest(sha256(raw).hexdigest(), self.relay.pair_hash):
            return self.respond(403)
        payload = f"{int(time()) + SESSION_SECONDS}.{secrets.token_hex(16)}"
        return self.respond(204, cookie=f"__Secure-trail={payload}.{self.signature(payload)}; "
                            f"Path=/trail-car/; Max-Age={SESSION_SECONDS}; HttpOnly; Secure; SameSite=Lax")

    def respond(self, code, body=b"", content_type="text/plain; charset=utf-8", lan_origin="", cookie=None):
        self.send_response(code)
        if code==204 and self.path=="/device" and getattr(self,"ota_pending",False):
            self.send_header("X-G2-Update","1")
        if cookie:
            self.send_header("Set-Cookie", cookie)
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                         f"connect-src 'self'{lan_origin}; form-action 'self'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        if body:
            self.wfile.write(body)

    def read_body(self, limit):
        size = int(self.headers.get("Content-Length", "0"))
        if not 0 < size <= limit:
            raise ValueError
        self.connection.settimeout(4)
        body = self.rfile.read(size)
        if len(body) != size:
            raise ValueError
        return body

    def do_GET(self):
        paired = self.paired()
        if self.path.split("?", 1)[0] == "/":
            with self.relay.condition:
                live = json.loads(self.relay.snapshot or b"{}") if paired else {}
            legacy = APP / "setup-legacy.html"
            if live.get("api_version") == 2 or not live:
                origin = ""
                address = b""
                try:
                    ip = IPv4Address(live.get("sta_ip", ""))
                    if any(ip in network for network in PRIVATE_NETWORKS):
                        origin = f" http://{ip}"
                        address = str(ip).encode("ascii")
                except (ValueError, TypeError):
                    pass
                page = (APP / "dashboard.html").read_bytes().replace(
                    b'name="trail-lan-address" content=""',
                    b'name="trail-lan-address" content="' + address + b'"', 1)
                if paired:
                    page = page.replace(b'name="trail-access" content="guest"', b'name="trail-access" content="paired"', 1)
                return self.respond(200, page, "text/html; charset=utf-8", origin)
            page = legacy if "course" not in live and legacy.is_file() else APP / "setup.html"
            return self.respond(200, page.read_bytes(), "text/html; charset=utf-8")
        if not paired:
            return self.respond(403)
        if self.path == "/api/training":
            return self.respond(200, json.dumps(self.relay.training.recent()).encode(), "application/json")
        if self.path == "/api/previous-race":
            # No shared lock while looking back through telemetry.
            db = sqlite3.connect(DB.as_uri()+"?mode=ro",uri=True)
            try:
                data = previous_race(db)
            finally:
                db.close()
            return self.respond(200,json.dumps(data,separators=(",",":")).encode(),"application/json")
        if self.path == "/api/live-fit":
            with self.relay.condition:
                trace = self.relay.live_fit
                key, samples = trace.key, tuple(trace.samples)
                times = tuple(trace.times)
                lengths = [row[0] for row in self.relay.db.execute(
                    "SELECT DISTINCT count*100 FROM courses WHERE verified=1 "
                    "AND id NOT IN (SELECT course_id FROM deleted_courses)")]
            result = fit(samples,lengths) if key else {}
            if key:
                result["run"] = key[1]
                result["times"] = times
            return self.respond(200,json.dumps(result,separators=(",",":")).encode(),"application/json")
        if self.path == "/api/courses":
            with self.relay.condition:
                data = self.relay.courses.list()
            return self.respond(200, json.dumps(data).encode(), "application/json")
        course = re.fullmatch(r"/api/course-map/([0-9]{1,10})", self.path)
        if course:
            with self.relay.condition:
                geometry = self.relay.courses.geometry(int(course[1]))
            return self.respond(200, json.dumps(geometry).encode(), "application/json") if geometry else self.respond(404)
        if self.path == "/api/lan-key":
            with self.relay.condition:
                key = self.relay.lan_key if self.relay.online() else ""
            return self.respond(200, key.encode()) if key else self.respond(503)
        if self.path == "/api/status":
            with self.relay.condition:
                state = self.relay.snapshot if self.relay.online() else b""
            return self.respond(200, state, "application/json") if state else self.respond(503)
        if self.path == "/api/config":
            code, answer = self.relay.request("config-get", b"")
            return self.respond(code, answer, "application/json" if code == 200 else "text/plain; charset=utf-8")
        if self.path == "/api/log":
            return self.respond(200, self.relay.logs(), "application/x-ndjson; charset=utf-8")
        if self.path == "/api/ir-events":
            return self.respond(200,self.relay.ir_events(),"application/json")
        return self.respond(404)

    def do_POST(self):
        if self.path in ("/device", "/device?course=1", "/device?training=1", "/device?ota=1"):
            return self.device()
        if self.headers.get("Origin") != WEB_ORIGIN or self.headers.get("X-Car-Config") != "1":
            self.close_connection = True
            return self.respond(403)
        if self.path == "/api/pair":
            return self.pair()
        if not self.paired():
            self.close_connection = True
            return self.respond(403)
        if self.path == "/api/courses":
            if self.headers.get("X-Car-Config") != "1" or self.headers.get_content_type() != "application/json":
                self.close_connection = True
                return self.respond(403)
            try:
                draft = json.loads(self.read_body(1024))
                with self.relay.condition:
                    course_id = self.relay.courses.create(draft)
            except InvalidCourse as error:
                return self.respond(422, str(error).encode())
            except (ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(400)
            return self.respond(201, json.dumps({"id": course_id}).encode(), "application/json")
        change = re.fullmatch(r"/api/course-manage/([0-9]{1,10})", self.path)
        if change:
            try:
                data=json.loads(self.read_body(512))
                with self.relay.condition:
                    live=json.loads(self.relay.snapshot or b"{}")
                    if self.relay.online() and not live.get("ready"):
                        raise InvalidCourse("请停车后再管理赛道")
                    self.relay.courses.manage(int(change[1]),data)
                return self.respond(204)
            except InvalidCourse as error:
                return self.respond(409,str(error).encode())
            except (ValueError,TimeoutError):
                self.close_connection=True
                return self.respond(400)
        marks = re.fullmatch(r"/api/course-marks/([0-9]{1,10})", self.path)
        if marks:
            if self.headers.get("X-Car-Config") != "1" or self.headers.get_content_type() != "application/json":
                self.close_connection = True
                return self.respond(403)
            try:
                values = json.loads(self.read_body(1024))
                with self.relay.condition:
                    plan = self.relay.courses.save_marks(int(marks[1]), values)
                return self.respond(200, json.dumps(plan).encode(), "application/json")
            except InvalidCourse as error:
                return self.respond(409, str(error).encode())
            except (ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(400)
        if self.path in ("/api/course-select","/api/course-packet"):
            if self.headers.get("X-Car-Config") != "1" or self.headers.get_content_type() != "application/x-www-form-urlencoded":
                self.close_connection = True
                return self.respond(403)
            try:
                raw = self.read_body(24)
                if not re.fullmatch(rb"[0-9]{1,10}(?::[0-9]{1,10})?", raw):
                    raise ValueError
                with self.relay.condition:
                    packet = self.relay.courses.packet(*map(int, raw.split(b":")))
            except InvalidCourse as error:
                return self.respond(409, str(error).encode())
            except (ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(400)
            if packet is None:
                return self.respond(404, "赛道不存在".encode())
            if self.path == "/api/course-packet":
                return self.respond(200,packet)
            code, answer = self.relay.request("course-select", packet)
            return self.respond(code, answer)
        if self.path not in ("/api/command", "/api/config"):
            self.close_connection = True
            return self.respond(404)
        if self.headers.get("X-Car-Config") != "1" or self.headers.get_content_type() != "application/x-www-form-urlencoded":
            self.close_connection = True
            return self.respond(403)
        try:
            body = self.read_body(2300 if self.path == "/api/config" else 70)
            if self.path == "/api/command" and not re.fullmatch(
                rb"stop|(?:move|track|race|target|speed|keep|steer|pan|ir|drift),[0-9]{1,10},-?[0-9]{1,4},-?[0-9]{1,3}", body
            ):
                raise ValueError
        except (ValueError, TimeoutError):
            self.close_connection = True
            return self.respond(400)
        kind = "cmd" if self.path == "/api/command" else "config-set"
        code, answer = self.relay.request(kind, body)
        return self.respond(code, answer)

    def device(self):
        received = self.headers.get("Authorization", "")
        if not received.isascii() or not compare_digest(received, "Bearer " + self.relay.token):
            self.close_connection = True
            return self.respond(401)
        if self.path == "/device?ota=1":
            try:
                package = self.relay.ota.fetch(self.read_body(32))
            except (OSError,ValueError):
                self.close_connection = True
                return self.respond(400)
            if package is None:
                return self.respond(204)
            return self.respond(200,package,"application/octet-stream")
        if self.path == "/device?training=1":
            try:
                answer = self.relay.training.accept(self.read_body(19200))
            except (ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(422)
            except (OSError, sqlite3.Error):
                self.close_connection = True
                return self.respond(503)
            return self.respond(200, answer)
        if self.path == "/device?course=1":
            try:
                body = self.read_body(6400)
                with self.relay.condition:
                    course = self.relay.courses.accept(body)
                return self.respond(200, str(course).encode())
            except (InvalidCourse, ValueError, TimeoutError):
                self.close_connection = True
                return self.respond(422)
        try:
            header, payload = self.read_body(19200).split(b"\n", 1)
            boot, ack_id, code, reply_len, state_len = map(int, header.split())
            if not (0 <= boot <= 0xFFFFFFFF and 0 <= ack_id <= 0xFFFFFFFF and
                    0 <= reply_len <= 15999 and 2 <= state_len <= 2047 and reply_len + state_len <= len(payload)):
                raise ValueError
            answer = payload[:reply_len]
            state = payload[reply_len:reply_len + state_len]
            compact=state.startswith((b"G27",b"G28",b"G29",b"G30",b"G31",b"G32"))
            if compact:
                live=expand_state(state)
                state=json.dumps(live,separators=(",",":")).encode()
            else:
                live=json.loads(state)
            if not isinstance(live, dict) or not isinstance(live.get("epoch"), int):
                raise ValueError
            events = []
            logs=payload[reply_len+state_len:]
            for row in (expand_logs(logs) if compact else logs.splitlines()):
                if not compact and len(row)>447:
                    raise ValueError
                event = json.loads(row)
                seq = event.get("seq") if isinstance(event, dict) else None
                if not isinstance(seq, int) or not 0 < seq <= 0xFFFFFFFF:
                    raise ValueError
                events.append((seq, row))
        except (ValueError, TimeoutError):
            self.close_connection = True
            return self.respond(400)
        output = self.relay.accept(boot, ack_id, code, answer, state, events, self.headers.get("X-Trail-Key",""),live)
        self.ota_pending=False
        if not output and live.get("ready") and live.get("state")=="idle" and self.headers.get("X-G2-Boot"):
            try:
                self.ota_pending=self.relay.ota.announce(self.headers["X-G2-Boot"])
            except (OSError,ValueError):
                pass  # telemetry stays operational on mailbox errors
        return self.respond(200 if output else 204, output, "application/octet-stream")


if __name__ == "__main__":
    bind = int(os.environ.get("TRAIL_PORT", "18765"))
    with ThreadingHTTPServer(("127.0.0.1", bind), partial(Handler, relay=Relay())) as server:
        server.serve_forever()
