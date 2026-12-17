import sys,http.client,tempfile,hashlib,os,threading,json,time
from pathlib import Path
from functools import partial
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'cloud'))
import relay,cloud_ota
def check():
    with tempfile.TemporaryDirectory() as td:
        root=Path(td)
        os.environ['TRAIL_DEVICE_TOKEN']='test'
        relay.APP=root
        relay.DB=root/'temp.db'
        (root/'pair.sha256').write_text(hashlib.sha256(b'test').hexdigest())
        app=relay.Relay()
        nonce='23'*16
        boot=' '.join((cloud_ota.BOARD,nonce,'1.6.42-rc-g2','ota_1','1'*64))
        with relay.ThreadingHTTPServer(('127.0.0.1',0),partial(relay.Handler,relay=app)) as srv:
            threading.Thread(target=srv.serve_forever,daemon=True).start()
            def req(fetch=False,ready=True,token='test',challenge=nonce):
                body=json.dumps(dict(epoch=1,state='idle' if ready else 'track',ready=ready)).encode()
                data=challenge.encode() if fetch else f'1 0 0 0 {len(body)}\n'.encode()+body
                c=http.client.HTTPConnection(*srv.server_address,timeout=3)
                c.request('POST','/device?ota=1' if fetch else '/device',data,
                    {'Authorization':'Bearer '+token,'X-G2-Boot':boot})
                r=c.getresponse()
                result=r.status,r.getheader('X-G2-Update'),r.read()
                c.close()
                return result
            try:
                assert req()==(204,None,b'')
                pkg=bytes.fromhex(nonce)+os.urandom(1277000)
                file=root/'file'
                file.write_bytes(pkg)
                if hasattr(os,'chown'):
                    cloud_ota.stage(root/'ota',file,hashlib.sha256(pkg).hexdigest())
                else:app.ota.offer.write_bytes(pkg)
                assert req(ready=False)==(204,None,b'')
                assert req()==(204,'1',b'')
                assert req(True,token='invalid')[0]==401
                assert req(True,challenge='00'*16)[0]==204
                assert req(True)==(200,None,pkg[16:])
                os.utime(app.ota.offer,(time.time()-200,)*2)
                assert req(True)[0]==204 and req()==(204,None,b'')
                print('PASS idle notice, no offer during run, authenticated pull, challenge, expiry, 1277000 byte transfer')
            finally:
                srv.shutdown()
                app.db.close()
if __name__=='__main__':check()
