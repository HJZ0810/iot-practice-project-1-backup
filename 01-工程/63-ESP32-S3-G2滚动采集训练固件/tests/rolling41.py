import hashlib,sqlite3,subprocess,sys,tempfile
from pathlib import Path
from contextlib import closing
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/"cloud"))
from training_store import TrainingStore
source=Path(sys.argv[1]).resolve()
with closing(sqlite3.connect(source.as_uri()+"?mode=ro",uri=True)) as db:
    raw=b"".join(p for p, in db.execute("select payload from chunks where id like 'ba88d81c-%' order by id,pos"))
assert len(raw)==19200*64
with tempfile.TemporaryDirectory() as td:
    tmp=Path(td)
    (tmp/"esp_err.h").write_text("typedef int esp_err_t;\n")
    exe=tmp/"replay.exe"
    subprocess.run(["gcc","-std=c11","-O2","-Wall","-Wextra","-Werror","-DCAR_HOST","-I",str(tmp),
                    "-I",str(root/"main"),str(root/"tests/rolling41.c"),"-o",str(exe)],check=True)
    (tmp/'raw.bin').write_bytes(raw)
    subprocess.run([str(exe)],cwd=tmp,check=True)
    s=TrainingStore(tmp/"db")
    assert s.accept((tmp/"probe.bin").read_bytes())==b"ready2" and not s.recent()
    for p in sorted(tmp.glob("*.pkt")):
        b=p.read_bytes()
        ack=s.accept(b)
        if p.name=="00000.pkt":
            assert s.accept(b)==ack
            s=TrainingStore(tmp/"db")
            assert s.accept(b)==ack
    with closing(sqlite3.connect(s.db)) as db:
        result=b"".join(p for p, in db.execute("select payload from chunks order by id,pos"))
        assert db.execute("select count(*) from runs where saved is not null").fetchone()[0]==24
    assert result==(raw*(1+len(result)//len(raw)))[:len(result)] and len(result)==235715*64
    print("PASS lossless comparison across all frames and 24 runs",hashlib.sha256(result).hexdigest())

