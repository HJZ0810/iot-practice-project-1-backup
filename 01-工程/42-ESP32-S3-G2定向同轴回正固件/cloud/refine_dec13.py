"""Build candidate forward profiles from the Dec 13 raw recordings."""
import json,sqlite3,struct,time,sys,hashlib
from course_store import CourseStore,pack_profile
from course_refine import refine,register
from course_geometry import closed_path,describe_path
from statistics import mean

def make(db,anchor,epochs):
    n,verified,source=db.execute('select count,verified,profile from courses where id=?',(anchor,)).fetchone()
    if not verified or db.execute('select 1 from deleted_courses where course_id=?',(anchor,)).fetchone():raise ValueError("source unavailable")
    laps=list(db.execute("select mode,quality,bins from course_laps where course_id=? order by sequence,epoch",(anchor,)))
    real=[json.loads(z) for _,_,z in laps]
    if [a[0] for a in laps[:4]]!=[8,8,16,16]:raise ValueError("source incomplete")
    ref=real[0]
    aux=[]
    audit=[]
    for epoch,period in epochs:
        payload=db.execute("select data from course_captures where epoch=?",(epoch,)).fetchone()[0]
        bins=list(struct.iter_unpack(">bbBBH",payload))
        step=period or len(bins)//2
        for j in range(len(bins)//step):
            lap=bins[step*j:step*(j+1)]
            if mean(r[3] for r in lap)<83 or not 1350<=abs(sum(r[0] for r in lap))<=3100: continue
            aligned,score,offset,rev=register(ref,lap)
            audit.append([epoch,j,step,score,offset,rev])
            aux.append(aligned)
    profile=refine(real,aux)
    path=closed_path(profile)
    if len(path)!=n+1:raise ValueError("closure failed")
    name=db.execute('select name from course_details where course_id=?',(anchor,)).fetchone()[0]+'增强'
    print(name,n,len(aux),audit)
    print(describe_path(path,n*100,real,profile)['sections'])
    return dict(name=name,anchor=anchor,original=hashlib.sha256(source).hexdigest(),profile=pack_profile(profile).hex(),path=path,
                assist=aux,audit=audit,laps=laps)

def install(db,items):
    store=CourseStore(db)
    with db:
        db.execute("BEGIN IMMEDIATE")
        for item in items:
            anchor=item['anchor']
            if store.deleted(anchor) or hashlib.sha256(db.execute("select profile from courses where id=?",(anchor,)).fetchone()[0]).hexdigest()!=item['original']:raise ValueError("baseline changed")
            if db.execute("select course_id from course_details where name=?",(item['name'],)).fetchone():raise ValueError("already present")
            meta=b'fusion37:'+json.dumps({k:item[k] for k in ('assist','audit','anchor')},separators=(',',':')).encode()
            packed=bytes.fromhex(item['profile'])
            c=db.execute("""INSERT INTO courses(epoch,created,count,quality,observations,profile,verified)
                SELECT min(coalesce(min(epoch),0),0)-1,?,?,?,?,?,1 FROM courses""",
                (int(time.time()),len(packed)//2,round(mean(z[1] for z in item['laps'])),meta,packed)).lastrowid
            db.execute("insert into course_details(course_id,name,path) values(?,?,?)",(c,item['name'],json.dumps(item['path'])))
            for i,(mode,quality,bins) in enumerate(item['laps']):
                db.execute("""insert into course_laps(epoch,course_id,mode,quality,bins,sequence)
                    select min(0,coalesce(min(epoch),0))-1,?,?,?,?,? from course_laps""",(c,mode,quality,bins,i+1))
            print(c,item['name'],len(store.packet(c,0)),store.geometry(c)['span_mm'])

if __name__=="__main__":
    db=sqlite3.connect("file:"+sys.argv[1]+"?mode="+("rw" if "--install" in sys.argv else "ro"),uri=True)
    items=[make(db,8,[(e,0) for e in (1879355232,1879355233,1879355234,1879355239)]+[(1879355235,121)]),
           make(db,9,[(e,0) for e in (1430246303,1430246304,1430246305,1879355244)])]
    if "--install" in sys.argv:install(db,items)
    else:
        with open('fusion.json','w',encoding='utf8') as f:json.dump(items,f,ensure_ascii=False)

