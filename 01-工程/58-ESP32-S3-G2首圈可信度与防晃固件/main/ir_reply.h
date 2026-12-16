#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

typedef struct {
    uint32_t word;
    uint32_t last_ms;
    uint8_t bytes,ack;
} ir_reply_t;

// The UART can split a frame between control cycles. The shared reply
// confirms reception only. Neither format encodes a correct/incorrect bit.
static inline void ir_reply_feed(ir_reply_t *rx,char out[48],const uint8_t *data,size_t n,uint32_t now)
{
    static const char hex[]="0123456789ABCDEF";
    if(!n)return;
    rx->ack=0; /* A reply is an edge, never a latched reply from an earlier read. */
    if(now-rx->last_ms>30){rx->word=0;rx->bytes=0;}
    rx->last_ms=now;
    for(size_t j=0;j<n;j++){
        if(rx->bytes>=4 && rx->word==0xfaf15101U && data[j]==1)rx->ack=5;
        rx->word=(rx->word<<8)|data[j];
        if(rx->bytes<5)rx->bytes++;
        if(rx->ack!=5 && rx->bytes>=3 && (rx->word&0xffffff)==0x510101)rx->ack=3;
    }
    if(rx->ack){strcpy(out,rx->ack==5?"FA F1 51 01 01":"51 01 01");return;}
    if(n>16)n=16;
    for(size_t i=0;i<n;i++){
        out[3*i]=hex[data[i]>>4];
        out[3*i+1]=hex[data[i]&15];
        out[3*i+2]=' ';
    }
    out[3*n-1]=0;
}
