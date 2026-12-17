"""Compile the real encoder and send its output to an isolated HTTP relay."""
import hashlib
import http.client
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import tempfile
import threading
import zlib
from functools import partial

root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/"cloud"))
import relay
import training_store as store


def check(test):
    test=Path(test)
    (test/"esp_err.h").write_text("typedef int esp_err_t;\n")
    subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-Werror","-DCAR_HOST","-I",str(test),
                    "-I",str(root/"main"),str(root/"main/training.c"),str(root/"tests/training40.c"),
                    "-o",str(test/"fixture.exe")],check=True)
    subprocess.run([str(test/"fixture.exe")],cwd=test,check=True)
    os.environ["TRAIL_DEVICE_TOKEN"]="fixture"
    relay.APP=test
    relay.DB=test/"normal.sqlite3"
    (test/"pair.sha256").write_text(hashlib.sha256(b"local").hexdigest())
    app=relay.Relay()
    with relay.ThreadingHTTPServer(("127.0.0.1",0),partial(relay.Handler,relay=app)) as server:
        threading.Thread(target=server.serve_forever,daemon=True).start()
        def req(data=None,code=200,auth=True,pair=False,cookie=""):
            conn=http.client.HTTPConnection(*server.server_address,timeout=5)
            path="/api/pair" if pair else "/device?training=1" if data is not None else "/api/training"
            headers={"Origin":relay.WEB_ORIGIN,"X-Car-Config":"1","Cookie":cookie}
            if auth: headers["Authorization"]="Bearer fixture"
            conn.request("GET" if data is None else "POST",path,data,headers)
            r=conn.getresponse()
            result=r.read()
            conn.close()
            assert r.status==code,(r.status,code)
            return r.getheader("Set-Cookie").split(";")[0] if pair else result
        def packet(i,n):return (test/f"{i}-{n}.bin").read_bytes()
        probe=(test/"probe.bin").read_bytes()
        req(probe,401,False)
        req(code=403)
        assert req(probe)==b"ready45"
        legacy=bytearray(probe)
        legacy[:4]=b"G2H2"
        legacy[-28:-4]=bytes(i&255 for i in range(len(legacy)-28,len(legacy)-4))
        legacy[-4:]=zlib.crc32(legacy[:-4]).to_bytes(4,"little")
        assert req(legacy)==b"ready2"
        cookie=req(b"local",204,pair=True)
        assert json.loads(req(cookie=cookie))==[]
        def count(p):return int.from_bytes(p[244:246],"little")
        first_n=count(packet(1,0))
        req(packet(1,first_n),422)
        first=packet(1,0)
        req(first[:-1]+bytes([first[-1]^1]),422)
        assert req(first)==f"4660:1:{first_n}".encode()
        alt=bytearray(first)
        alt[299]^=1
        alt[-4:]=zlib.crc32(alt[:-4]).to_bytes(4,"little")
        req(alt,422)
        assert app.training.recent()==[]
        app.training=store.TrainingStore(test/"training")
        for i in range(1,5):
            n=int.from_bytes(packet(i,0)[36:40],"little")
            pos=0
            while pos<n:
                p=packet(i,pos)
                assert all(f.us==j*5000 and f.n==5 and f.left_ticks==38*j
                           for j,f in enumerate(store.frames(store.decompress(p[246:-4],count(p))),pos))
                pos+=count(p)
                ack=f"4660:{i}:{pos}".encode()
                assert req(p)==ack
            assert req(p)==ack
        saved=json.loads(req(cookie=cookie))
        server.shutdown()
        app.db.close()
    assert len(saved)==4 and saved[-1]["sub20"] and saved[-1]["run_ms"]==19800
    assert saved[-1]["total"]["raw_samples"]==19805
    assert not saved[-2]["clean"] and saved[-2]["total"]["losses"]==1
    assert saved[-2]["total"]["lost_ms"]==50 and saved[-2]["total"]["bridge_frames"]==1
    assert "unfinished" in saved[1]["faults"] and "buffer_full" in saved[0]["faults"]
    assert saved[-1]["group"]!=saved[-2]["group"] and saved[0]["group"][0]==30
    db=sqlite3.connect(app.training.db)
    result=json.loads(db.execute("SELECT report FROM runs ORDER BY rowid").fetchone()[0])
    db.close()
    assert result["meta"]["group"][-2:]==["1.6.45-g2","preview"]
    assert result["preview"]==dict(selected=3961,evaluated=1,applied=1,tail_applied=0)
    assert saved[0]["policy"]=="base" and saved[-2]["policy"]=="base"
    assert result["control_hz"]==200 and result["avg_copy_us"]==1
    for lap in result["laps"]:
        assert len(lap["segments"])==20 and lap["clean"]
        assert sum(s["ms"] for s in lap["segments"])==9900
    out=test/"export"
    subprocess.run([sys.executable,str(root/"tools/export_training.py"),str(app.training.db),str(out)],check=True)
    assert len(json.loads((out/"groups.json").read_text()))==3
    best=json.loads((out/"segments.json").read_text())
    assert len(best)==78 and all(s["id"][-1] in "12" for s in best)
    row=json.loads((out/"00001234-00000001.jsonl").read_text().splitlines()[1])
    assert row["preview_applied"] and row["preview_evaluated"] and not row["preview_tail"]
    assert row["delta10"][0]==0
    assert row["optical_us_mask"]==[[900+i*1000,24] for i in range(5)]
    print("PASS HTTP auth, CRC, duplicate conflict, resume after reopen, durable ACK, private summaries")
    print("PASS synthetic 200 Hz x 2 laps, 19805 optical samples, 40 segments, 50 ms loss, bridge, incomplete, overflow")
    print("PASS separate 30 and 100 percent groups, manual map ID and no-map")

if __name__=="__main__":
    with tempfile.TemporaryDirectory() as test:
        check(test)

