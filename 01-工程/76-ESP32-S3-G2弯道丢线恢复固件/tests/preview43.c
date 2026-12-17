// PC replay of firmware preview using only recorded observations, no hardware.
#include "race_preview.c"
#include <assert.h>
#include <stdlib.h>
int main(void){
    unsigned eligible=0;
    for(int mask=0;mask<16;mask++)for(int req=0;req<=100;req++){
        bool on=preview_selected(mask&1,mask&2,req,mask&4,mask&8);
        assert(on==(mask==13 && req==100));
        eligible+=on;
    }
    assert(eligible==1);
    for(int i=0;i<128;i++)preview_idle();
    assert(idle_bad==0 && idle_n==128 && !applied);
    for(int i=0;i<40;i++){
        preview_observation_t obs={.line=12,.raw=12,.request=100,.speed=975,.steer=.23f,.diff=.11f,.yaw=38};
        preview_drive_t out={.steer=.16f,.left=99,.right=92};
        unsigned cost;
        uint32_t t=UINT32_MAX-70000u+i*5000u;
        simulated_us=t+3200;
        assert(!race_preview_apply(obs,false,false,.3f,t,5000,&out,&cost));
    }
    assert(slow>0 && !calls);
    FILE *file=fopen("testframes.bin","rb");assert(file);
    double f[18];unsigned last=0,groups=0;
    float peak_ds=0,peak_dd=0;
    while(fread(f,sizeof(f),1,file)){
        unsigned serial=f[0],dt=f[2],flags=f[12];
        uint32_t now=(uint32_t)f[1];
        if(serial!=last){
            if(last){
                printf("run=%u tail=%u calls=%u assisted=%u\n",last,tail_model,calls,applied);
                if(last>=12)assert(applied>0 && calls>0);
                else assert(!applied && !calls);
            }
            last=serial;++groups;preview_reset();
        }
        preview_observation_t x={f[3],f[4],f[5],f[6],f[7],f[8],f[9],f[10],f[11],(flags&8)!=0,false};
        preview_drive_t d={f[3],f[13],f[14]},b=d;
        simulated_us=now+1000;
        if(!preview_selected(true,false,x.request,true,true) || !f[15] || f[16] ||
            (flags&16387)!=16387 || (flags&(16|32|128|256|8192|32768)) || f[17]){
            preview_gap();continue;
        }
        unsigned cost;
        bool tail=serial==16;
        bool used=race_preview_apply(x,tail,false,.3f,now,dt,&d,&cost);
        if(!used){assert(!memcmp(&d,&b,sizeof(d)));continue;}
        assert(window.n==21 && tail_model==(unsigned)tail && x.request==100 && x.speed>=720);
        assert(fabsf(d.steer)<=1 && b.steer*d.steer>=0);
        assert((d.left-d.right)*(b.left-b.right)>=0);
        assert(fmaxf(b.left,b.right)==fmaxf(d.left,d.right));
        assert(d.left>=0 && d.right>=0 && d.left<=100 && d.right<=100);
        peak_ds=fmaxf(peak_ds,fabsf(d.steer-b.steer));
        peak_dd=fmaxf(peak_dd,fabsf((d.left-d.right)-(b.left-b.right)));
        if(x.pulse)assert(fabsf(d.left-d.right)<=fabsf(b.left-b.right)+.0001f);
    }
    fclose(file);
    assert(last==16 && groups==13 && applied>0 && tail_model);
    printf("run=%u tail=%u calls=%u assisted=%u\n",last,tail_model,calls,applied);
    assert(peak_ds<=.02401f && peak_dd<=1.2001f);
    printf("PASS 1616 switch combinations, 128 idle checks, deadline fallback, 13 runs, maximum correction steer %.5f diff %.4f\n",peak_ds,peak_dd);
}

