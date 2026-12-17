"""Build portable C preview headers and replay against both NumPy models."""
from smooth import *
import subprocess,tempfile
def emit():
 lines=['#pragma once','#include <math.h>','#include <stdbool.h>','#include <stdint.h>',
        '/* G2 offline preview model, never directly drive outputs. */',
        'typedef struct {float w[1152],b[32],u[512],c[16],v[64],d[4],scale[4];} g2_model;']
 for name in ['off','on']:
  p,blend=load(name)
  assert len(p[0])==36
  lines.append('static const g2_model g2_'+name+' = {')
  for w in p+[blend*RES]:
   words=[f'{float(x):.9e}f' for x in w.ravel()]
   lines.append('{\n'+'\n'.join(','.join(words[k:k+8])+','for k in range(0,len(words),8))+'\n},')
  lines.append('};')
 lines.append(r"""
/* Read-only, after the base control calculation. Order is steering fraction,
   differential fraction, yaw in deg/s and measured speed in mm/s.
   Only supply good contiguous observations, oldest through newest, 21 frames.
   Discard preview and reset on gaps, bad optics, brake, recovery or mode change. */
typedef struct {
    float steer,diff,yaw,speed;
    int32_t left_ticks,right_ticks;
    uint8_t request,line,raw_latest,tail_active;
} g2_observation;
typedef struct {float last[2];bool valid;} g2_filter;
static inline void g2_center(unsigned mask,float *x){
    x[0]=x[1]=0;
    if(!mask)return;
    int lo=__builtin_ctz(mask),hi=31-__builtin_clz(mask);
    if(hi-lo>=5 || (mask>>lo)!=((2u<<(hi-lo))-1u))return;
    x[0]=(lo+hi-7)/7.f;x[1]=(hi-lo+1)/5.f;
}
static inline void g2_preview(const g2_model *m,const g2_observation a[21],
                              g2_filter *s,float y[4]){
    static const unsigned lag[]={0,2,5,10,20};
    float x[36],h[32],g[16];
    const g2_observation *now=a+20;
    for(int i=0;i<5;i++){
        const g2_observation *p=now-lag[i];
        float *o=x+6*i;
        g2_center(p->line,o);
        o[2]=p->steer;o[3]=p->diff/.42f;o[4]=p->yaw/120.f;o[5]=p->speed/1100.f;
    }
    float l=(float)((int64_t)now->left_ticks-a->left_ticks);
    float r=(float)((int64_t)now->right_ticks-a->right_ticks);
    x[30]=now->request/100.f;x[31]=(l-r)/300.f;x[32]=(l+r)/1600.f;
    g2_center(now->raw_latest,x+33);x[35]=now->tail_active?1.f:0.f;
    for(int j=0;j<32;j++){
        float acc=m->b[j];
        for(int i=0;i<36;i++)acc+=x[i]*m->w[i*32+j];
        h[j]=acc>0?acc:0;
    }
    for(int j=0;j<16;j++){
        float acc=m->c[j];
        for(int i=0;i<32;i++)acc+=h[i]*m->u[i*16+j];
        g[j]=acc>0?acc:0;
    }
    const float base[4]={now->steer,now->diff,now->yaw,now->speed};
    for(int j=0;j<4;j++){
        float acc=m->d[j];
        for(int i=0;i<16;i++)acc+=g[i]*m->v[i*4+j];
        y[j]=base[j]+acc*m->scale[j];
        if(j<2){
            if(s->valid)y[j]=s->last[j]+G2_ALPHA*(y[j]-s->last[j]);
            s->last[j]=y[j];
        }
    }
    s->valid=true;
}
""".replace('G2_ALPHA',str(read('smoothed.json')['alpha'])+'f'))
 Path('g2_preview.h').write_text('\n'.join(lines),encoding='ascii')
def verify():
 ds,live=get()
 z=zipfile.ZipFile('runs42.zip');checks={}
 code=r"""
#include <stdio.h>
#include "g2_preview.h"
int main(void){
    g2_observation obs[21];g2_filter s={0};
    double row[11];float result[4];
    FILE *in=fopen("cases.bin","rb"),*out=fopen("res.bin","wb");
    if(!in||!out)return 1;
    while(fread(row,sizeof(row),1,in)){
        for(int i=0;i<21;i++){
            if(i && !fread(row,sizeof(row),1,in))return 2;
            obs[i]=(g2_observation){row[0],row[1],row[2],row[3],row[4],row[5],
                                  row[6],row[7],row[8],row[9]};
        }
        if((int)row[10]&1)s.valid=false;
        g2_preview(row[10]>=2?&g2_on:&g2_off,obs,&s,result);
        if(!fwrite(result,sizeof(result),1,out))return 3;
    }
    fclose(in);fclose(out);return 0;
}
"""
 with tempfile.TemporaryDirectory() as td:
  tmp=Path(td);(tmp/'check.c').write_text(code,encoding='ascii')
  subprocess.run(['gcc','-I',str(P),'-std=c11','-O2','-Wall','-Wextra','-Werror','check.c','-o','check.exe'],cwd=td,check=True)
  for k in [5,11,13,14,162]:
   src=fields(frames(z.read(f'00d141b4-{16 if k==162 else k:08x}.bin')))
   if k==162:src=src[src[:,0]>=read('manifest.json')[-1]['ms'][1]*1000]
   d=live[k];ii=d['idx']
   pts=np.c_[src[:,3:10],src[:,2],src[:,13],(src[:,10].astype(int)&8)!=0,np.zeros(len(src))]
   pts[ii,-1]=(np.diff(ii,prepend=-10)!=1).astype(int)+2*(k==162)
   pts[ii[:,None]+np.arange(-20,1)].tofile(tmp/'cases.bin')
   subprocess.run([str(tmp/'check.exe')],cwd=td,check=True)
   p=np.fromfile(tmp/'res.bin',dtype='f').reshape(-1,4)
   ref=stream_pred(load('on' if k==162 else 'off'),d,read('smoothed.json')['alpha'])
   worst=np.max(abs(p-ref),axis=0)
   assert np.all(worst<[.00001,.00001,.001,.002]),worst
   checks[str(k)]=dict(n=len(p),max_abs=worst.tolist())
   print(k,len(p),worst)
 write('c_parity.json',checks)
if __name__=='__main__':
 emit()
 verify()

