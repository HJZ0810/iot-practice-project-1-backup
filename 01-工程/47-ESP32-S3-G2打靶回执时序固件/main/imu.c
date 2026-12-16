#include "imu.h"
#include "imu_health.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdlib.h>

// G2 J7: AD0 strapped low. Module face up. Positive yaw = right, unlike +Z.
static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static imu_sample_t sample;
static bool can_calibrate = true;
void imu_stationary_allowed(bool idle) { __atomic_store_n(&can_calibrate,idle,__ATOMIC_RELAXED); }
static void publish(imu_sample_t v) {
    portENTER_CRITICAL(&lock); sample=v; portEXIT_CRITICAL(&lock);
}
imu_sample_t imu_snapshot(void) {
    portENTER_CRITICAL(&lock); imu_sample_t v=sample; portEXIT_CRITICAL(&lock);
    if (v.state==2 && (uint32_t)esp_timer_get_time()-v.us>20000) {
        v.state=0;
        v.fault=IMU_GAP; // Report this timeout, not an older shock.
    }
    if (v.state!=2) v.dps=0;
    return v;
}
static bool read_regs(uint8_t reg,uint8_t *data,size_t n) {
    return i2c_master_transmit_receive(dev,&reg,1,data,n,5)==ESP_OK;
}
static bool configure(uint8_t *identity) {
    uint8_t id=0;
    if (i2c_master_probe(bus,0x68,10)!=ESP_OK || !read_regs(0x75,&id,1)) return false;
    if (id!=0x68 && id!=0x74) { ESP_LOGW("imu","unexpected WHO_AM_I=0x%02x",id); return false; }
    // Some G2 modules report 0x74. Require stable identity, a verified
    // register layout, fresh bursts and live accelerometer/gyro data.
    uint8_t again=0;
    if(!read_regs(0x75,&again,1) || again!=id) return false;
    *identity=id;
    ESP_LOGI("imu","J7 WHO_AM_I=0x%02x, SDA9 SCL10",id);
    const uint8_t wake[]={0x6b,1}, config[]={0x19,1,3,0x10,0}; // 500 Hz internal, 250 Hz host, DLPF 42 Hz, +/-1000 dps, 2 g
    if (i2c_master_transmit(dev,wake,sizeof(wake),10)!=ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(90));
    if (i2c_master_transmit(dev,config,sizeof(config),10)!=ESP_OK) return false;
    const uint8_t data_ready[]={0x38,1};
    if (i2c_master_transmit(dev,data_ready,2,10)!=ESP_OK) return false;
    uint8_t check[4];
    if(!read_regs(0x19,check,4)) return false;
    ESP_LOGI("imu","config readback %02x %02x %02x %02x",check[0],check[1],check[2],check[3]);
    return check[0]==1 && check[1]==3 && check[2]==16 && !check[3];
}
static int16_t be(const uint8_t *p) { return (int16_t)((p[0]<<8)|p[1]); }
static void reader(void *arg) {
    (void)arg;
    uint32_t generation=0;
    float saved_bias=0;
    int64_t last_good=0;
    uint8_t saved_id=0, fault=0;
    for (;;) {
        publish((imu_sample_t){.fault=fault});
        uint8_t id=0;
        if (!configure(&id)) {
            fault=IMU_CONFIG;
            publish((imu_sample_t){.fault=fault});
            ESP_LOGW("imu","J7 unavailable; optical fallback");
            vTaskDelay(pdMS_TO_TICKS(500)); continue;
        }
        // A short bus reset during a run must not train bias on a bend.
        // Reuse only this boot's stationary bias, same device, verified config.
        bool resume=last_good && id==saved_id && esp_timer_get_time()-last_good<5000000 &&
                    !__atomic_load_n(&can_calibrate,__ATOMIC_RELAXED);
        imu_sample_t v={.state=resume?0:1,.generation=++generation,.fault=fault}; publish(v);
        ESP_LOGI("imu", "%s", resume?"rechecking moving stream":"stationary calibration");
        float bias=resume?saved_bias:0,var=0,prev=0,level=0,zvar=0;
        unsigned n=0, bad=0,changes=0,cycles=0;
        float mean_x=0,mean_y=0,xy_var=0;
        imu_stream_t stream={0};
        int16_t previous_z=0,previous_rate=0;
        TickType_t wake=xTaskGetTickCount();
        for (;;) {
            // Avoid bursts of catch-up reads following scheduler delays.
            if (xTaskGetTickCount()-wake>pdMS_TO_TICKS(8)) wake=xTaskGetTickCount();
            vTaskDelayUntil(&wake,pdMS_TO_TICKS(4));
            uint8_t r[15];
            bool ok=read_regs(0x3a,r,sizeof(r));
            uint32_t now=(uint32_t)esp_timer_get_time();
            unsigned reject=!ok ? IMU_IO : !(r[0]&1) ? IMU_NO_DATA : 0;
            // Polling and sample clocks are independent. A single early poll
            // is not a lost sensor if the last reading is still fresh.
            float z=ok ? be(r+5)/16384.f : 0, rate=ok ? -be(r+13)/32.8f : 0;
            if (imu_skip_burst(v.state,now-v.us,reject,z)) continue;
            if (v.state==1 && reject) {
                fault=v.fault=reject;
                if (++bad>=8) break;
                continue;
            }
            if (v.state==1 && cycles++%500==0)
                ESP_LOGI("imu","status=%02x accel=%d,%d,%d gyro=%d,%d,%d",r[0],be(r+1),be(r+3),be(r+5),be(r+9),be(r+11),be(r+13));
            if (v.state==1) {
                bad=0;
                // This G2 module sits at +1.145 g on a level chassis. Check
                // orientation and stationarity instead of treating Z offset
                // as a rotation. Only bias-corrected gyro Z drives yaw.
                float x=be(r+1)/16384.f, y=be(r+3)/16384.f;
                if (!__atomic_load_n(&can_calibrate,__ATOMIC_RELAXED) ||
                    !imu_mount_ok(x,y,z) ||
                    fabsf(rate)>8 || abs(be(r+9))>330 || abs(be(r+11))>330) {
                    n=0; bias=var=0; continue;
                }
                if(!n) { changes=0; level=zvar=mean_x=mean_y=xy_var=0; }
                else if(previous_z!=be(r+5) || previous_rate!=be(r+13)) ++changes;
                previous_z=be(r+5); previous_rate=be(r+13);
                float e=rate-bias; bias+=e/(++n); var+=e*(rate-bias);
                float dz=z-level; level+=dz/n; zvar+=dz*(z-level);
                float dx=x-mean_x,dy=y-mean_y;
                mean_x+=dx/n; mean_y+=dy/n;
                xy_var+=dx*(x-mean_x)+dy*(y-mean_y);
                if (n<220) continue;
                if (var/n>.20f || xy_var/n>.0009f || zvar/n>.0009f || changes<12) { n=0; bias=var=0; continue; }
                saved_bias=bias; saved_id=id; last_good=esp_timer_get_time();
                stream=(imu_stream_t){.good=4,.last_us=now,.continuous=true};
                v.state=2; v.us=now; v.fault=fault=0; publish(v);
                ESP_LOGI("imu","READY bias=%.3f dps, Z=%.3f g, gyro sigma=%.3f dps",bias,level,sqrtf(var/n)); continue;
            }
            if (v.state==0 && reject==IMU_NO_DATA && stream.good && now-stream.last_us<12000)
                continue;
            if (!imu_accept(&stream,now,reject,z,rate,&fault)) {
                v.fault=fault;
                if (v.state==2) {
                    v.state=0; v.dps=0; v.generation=++generation;
                }
                publish(v);
                if (reject) { if (++bad>=8) break; }
                else bad=0;
                if (last_good && esp_timer_get_time()-last_good>5000000) break;
                continue;
            }
            bad=0;
            last_good=esp_timer_get_time();
            rate-=bias;
            if (!stream.continuous) {
                stream.continuous=true;
                v.state=2; v.us=now; v.dps=prev=rate; v.fault=fault=0;
                publish(v); continue;
            }
            uint32_t dt=now-v.us;
            v.yaw_deg+=.5e-6f*dt*(prev+rate); prev=rate;
            v.dps+=(float)dt/(10500+dt)*(rate-v.dps);
            v.us=now; publish(v);
        }
    }
}
esp_err_t imu_start(void) {
    i2c_master_bus_config_t cfg={.i2c_port=I2C_NUM_0,.sda_io_num=9,.scl_io_num=10,
        .clk_source=I2C_CLK_SRC_DEFAULT,.glitch_ignore_cnt=7,.flags.enable_internal_pullup=true};
    esp_err_t e=i2c_new_master_bus(&cfg,&bus);
    if (e!=ESP_OK) return e;
    i2c_device_config_t device={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=0x68,.scl_speed_hz=100000};
    e=i2c_master_bus_add_device(bus,&device,&dev);
    if (e!=ESP_OK) return e;
    return xTaskCreatePinnedToCore(reader,"imu",4096,NULL,11,NULL,1)==pdPASS?ESP_OK:ESP_ERR_NO_MEM;
}
