#include "arc_model.h"
int main(void) {
    setbuf(stdout,NULL);
    for(int side=-1;side<=1;side+=2) {
        for(int j=-1;j<=1;j++)for(int k=0;k<2;k++)
            for(int pct=20;pct<=100;pct+=40)
                arc_test(side,side<0?4:3,2,pct,k?.10f:.055f,j*.08f,150);
        arc_test(side,side<0?3:2,3,30,.07f,0,0);
    }
}
