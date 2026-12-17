#pragma once
#include "runtime_api.h"
#include "imu.h"
#include <stddef.h>

void training_init(void);
void training_start(const car_config_t *cfg,uint32_t epoch,uint32_t flags,uint32_t map,
                    unsigned request,uint32_t now);
void training_sample(const car_status_t *s,const imu_sample_t *imu,bool fresh,
                     const uint8_t *raw,const uint32_t *times,unsigned count,unsigned missed,
                     uint32_t now,float distance,float steer,float diff,bool valid,bool brake,bool lost);
void training_finish(const car_status_t *s,const char *reason);
size_t training_packet(char *dst,size_t cap);
void training_ack(int code,const char *response);
int training_status(char *dst,size_t cap);

bool training_drained(void);

void training_timing(uint32_t dt,uint32_t work,uint32_t follow,unsigned ai);
void bench_enable(void);
void bench_idle(const car_config_t *,uint32_t,uint32_t,unsigned,bool,bool);
int bench_json(char *,size_t);

void *training_reserve_trace(size_t bytes);
