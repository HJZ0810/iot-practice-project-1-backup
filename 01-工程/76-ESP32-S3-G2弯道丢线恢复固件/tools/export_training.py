"""Read-only export of a copied G2 training database. No model fitting."""
import argparse
import hashlib
import json
from pathlib import Path
import sqlite3
import sys
from contextlib import closing
from statistics import median
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"cloud"))
from training_store import frames


def export(dbfile,out):
    # Keep every frame of each run together for later train/validation splitting.
    groups={}
    best={}
    with closing(sqlite3.connect(dbfile.resolve().as_uri()+"?mode=ro",uri=True)) as db:
        out.mkdir(parents=True,exist_ok=False)
        for key,saved,body in db.execute(
                "SELECT id,saved,report FROM runs WHERE saved IS NOT NULL ORDER BY saved,rowid"):
            report=json.loads(body)
            raw=b"".join(chunk for chunk, in db.execute(
                "SELECT payload FROM chunks WHERE id=? ORDER BY pos",(key,)))
            if hashlib.sha256(raw).hexdigest()!=report["sha256"]:
                raise ValueError("checksum mismatch "+key)
            meta=report["meta"]
            group=tuple(meta["group"])
            stats=groups.setdefault(group,dict(group=group,runs=[],clean_ms=[],sub20=0))
            stats["runs"].append(key)
            stats["sub20"]+=int(report["sub20"])
            if report["eligible"]:
                stats["clean_ms"].append(report["run_ms"])
            for lap in report["laps"]:
                for seg in lap["segments"]:
                    if not seg["clean"]:continue
                    ident=(group,lap["number"],seg["mm"])
                    # Keep the fastest clean example and use lower actuator
                    # variation only to break ties. Never concatenate laps.
                    score=(seg["ms"],seg["steer_tv_us"],seg["diff_tv_pct"])
                    if ident not in best or score<best[ident]["score"]:
                        best[ident]=dict(group=group,lap=lap["number"],mm=seg["mm"],id=key,
                            start=seg["start_frame"],stop=seg["stop_frame"],score=score)
            report.update(saved=saved,id=key)
            (out/(key+".json")).write_text(json.dumps(report,indent=2),encoding="utf8")
            with (out/(key+".jsonl")).open("w",encoding="utf8") as f:
                for idx,row in enumerate(frames(raw)):
                    d=row._asdict()
                    t=row.us-row.age_us
                    samples=[]
                    for j in range(row.n-1,-1,-1):
                        samples.append([t,row.raw[j]])
                        t-=row.delta10[j]*10
                    d.update(i=idx,raw=list(row.raw[:row.n]),delta10=list(row.delta10[:row.n]),
                             optical_us_mask=samples[::-1],lost=bool(row.flags&32768))
                    if meta["version"] in ("1.6.44-g2","1.6.45-g2","1.6.46-g2","1.6.47-g2","1.6.48-g2"):
                        tag=row.delta10[0]
                        if meta["version"] in ("1.6.45-g2","1.6.46-g2","1.6.47-g2","1.6.48-g2"):d.update(exit_damped=bool(tag&16),exit_warning=bool(tag&32))
                        if d["delta10"]:d["delta10"][0]=0
                        d.update(preview_selected=bool(tag&1),preview_tail=bool(tag&2),
                                 preview_evaluated=bool(tag&4),preview_applied=bool(tag&8))
                    f.write(json.dumps(d,separators=(",",":"))+"\n")
    for g in groups.values():
        g["median_clean_ms"]=median(g["clean_ms"]) if g["clean_ms"] else None
    (out/"groups.json").write_text(json.dumps(list(groups.values()),indent=2),encoding="utf8")
    (out/"segments.json").write_text(json.dumps(list(best.values()),indent=2),encoding="utf8")
    print("Exported",len(groups),"groups and",len(best),"segment references")


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("db",type=Path)
    ap.add_argument("out",type=Path)
    args=ap.parse_args()
    export(args.db,args.out)
