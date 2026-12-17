#include "test_log.h"
#include "cloud_wire.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

enum { HISTORY = 96, SAMPLE_MS = 250 };

typedef struct {
    uint32_t seq, ms;
    const char *event, *state, *reason;
    int value, direction;
    bool accepted, ai, pivot_rejoin;
    uint8_t speed;
    uint8_t raw, track, line, phase_changes, imu_state, imu_fault;
    int steer, pan, gz, turn_error;
    unsigned steer_read, pan_read;
    float left, right;
    int32_t ticks[2];
    unsigned requested, phase, flags, mm, map_id;
    uint32_t run, attempt, tx_ms;
    unsigned lap, addr;
    char ir_raw[48];
} event_t;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static event_t ring[HISTORY];
// Retain the latest eight lap events independently of the sample backlog.
// A retry always starts from the relay's last acknowledged sequence.
static event_t laps[8];
static unsigned lap_cursor;
static uint32_t newest;

static void append_event(event_t event)
{
    event.ms = (uint32_t)(esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&lock);
    event.seq = ++newest;
    ring[(event.seq - 1) % HISTORY] = event;
    if (!strcmp(event.event,"lap")) laps[lap_cursor++ % 8]=event;
    portEXIT_CRITICAL(&lock);
}

void test_log_network(const char *state, int value)
{
    append_event((event_t){.event = "network", .state = state, .reason = "", .value = value});
}

void test_log_ir(const char *event, const car_status_t *s, const char *raw, bool bound)
{
    event_t e={.event=event,.state="target",.reason="",.accepted=bound,
        .direction=(!strcmp(event,"ir_ack") || !strcmp(event,"ir_rx")) && !bound ? 0 : s->ir_side,
        .run=s->patch_run,.attempt=s->ir_attempt,
        .tx_ms=s->ir_tx_ms,.lap=s->ir_lap,.addr=s->ir_addr};
    snprintf(e.ir_raw,sizeof(e.ir_raw),"%s",raw);
    append_event(e);
}

void test_log_state(const car_status_t *s)
{
    static const char *last_state, *last_notice;
    static uint32_t last_ms;
    static unsigned last_lap;
    static uint32_t lap_epoch;
    if (s->competition!=1 || lap_epoch!=s->path_epoch) {
        last_lap=0;
        lap_epoch=s->path_epoch;
    }
    if (s->competition==1 && s->lap_count<=sizeof(s->lap_ms)/sizeof(s->lap_ms[0]) && s->lap_count>last_lap) {
        unsigned i=s->lap_count-1;
        append_event((event_t){.event="lap",.state="race",.reason="",.accepted=true,
            .value=(int)(s->lap_ms[i]-(i?s->lap_ms[i-1]:0)),.direction=(int)i+1,
            .requested=s->requested_speed,.map_id=s->course_id,.ai=s->track_ai,
            .ticks={s->ticks[0],s->ticks[1]}});
        last_lap=s->lap_count;
    }
    static unsigned last_drift, last_speed, last_phase, last_patch;
    static bool last_ai, levels_ready, last_tail, last_rejoin;
    static int32_t last_ticks[2];
    static uint8_t last_imu, last_fault;
    static uint8_t levels, phase_changes;
    if (levels_ready) phase_changes |= levels ^ s->encoder_levels;
    levels = s->encoder_levels;
    levels_ready = true;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    bool transition = !last_state || strcmp(last_state, s->state) || strcmp(last_notice, s->notice) ||
        last_ai != s->track_ai || last_speed != s->track_speed || last_phase != s->course_phase ||
        last_drift!=s->drift_phase || last_patch!=s->last_patch || last_tail!=s->tail_active || last_rejoin!=s->pivot_rejoin;
    bool idle = !strcmp(s->state,"idle");
    bool changed_imu = last_imu!=s->imu_state || last_fault!=s->imu_fault;
    bool moved = last_ticks[0]!=s->ticks[0] || last_ticks[1]!=s->ticks[1];
    if (!transition && ((idle && !moved && !changed_imu) ||
        now-last_ms < (idle ? 500U : changed_imu || s->tail_active ? 50U : (s->uturn_side || s->turn_error || s->competition==1) ? 100U : SAMPLE_MS))) return;
    last_imu=s->imu_state; last_fault=s->imu_fault;
    last_ticks[0]=s->ticks[0]; last_ticks[1]=s->ticks[1];
    last_drift=s->drift_phase;
    last_tail=s->tail_active; last_rejoin=s->pivot_rejoin;
    last_ai = s->track_ai;
    last_speed = s->track_speed;
    last_phase = s->course_phase;
    last_patch = s->last_patch;
    last_state = s->state;
    last_notice = s->notice;
    last_ms = now;
    uint8_t changed = phase_changes;
    phase_changes = 0;
    append_event((event_t){
        .pivot_rejoin=s->pivot_rejoin, .phase_changes = changed, .imu_state=s->imu_state, .imu_fault=s->imu_fault,
        .event = transition ? "state" : "sample", .state = s->state, .reason = s->notice,
        /* State/sample fields only. Command value/direction stay unchanged. */
        .turn_error=s->turn_error,.gz=s->imu_state==2 ? s->yaw_rate : -9999, .map_id=s->course_id, .value = s->measured_mm_s, .direction = s->map_loss_reason,
        .requested = s->requested_speed, .phase = s->course_phase, .mm = (s->course_mode & (TRACK_LEARN|TRACK_VERIFY)) ? s->course_mm : s->course_position_mm,
        .flags = s->track_preview_slow | (s->track_rejoining<<1) | (s->track_ai_used<<2) |
                 (s->track_differential<<3) | (s->map_control<<4) | (s->track_odometry<<5) |
                 (s->tail_active<<6) | (s->track_ai_inferred<<7) | (s->capture_laps<<8) | ((unsigned)s->isolated_edges<<16) |
                 ((unsigned)(s->nav_direction<0)<<10) | ((unsigned)(s->nav_direction!=0)<<11) |
                 ((unsigned)s->last_patch<<12) | ((unsigned)s->drift_phase<<14) | ((unsigned)s->nav_confidence<<24),
        .accepted = s->servo_pwm_ok, .ai = s->track_ai, .speed = s->track_speed, .raw = s->raw_track, .track = s->track, .line = s->line_mask,
        .ticks = {s->ticks[0],s->ticks[1]}, .steer = s->steer_us, .pan = s->pan_us, .left = s->duty_pct[0], .right = s->duty_pct[1],
        .steer_read = s->steer_read_us, .pan_read = s->pan_read_us,
    });
}

void test_log_command(test_action_t action, int value, int direction, bool accepted)
{
    static const char *const names[] = {"idle","stop","move","track","keep","steer","pan","ir","race","target","speed"};
    if ((unsigned)action < sizeof(names) / sizeof(names[0])) {
        append_event((event_t){
            .event = "command", .state = names[action], .reason = accepted ? "" : "command_rejected",
            .value = value, .direction = direction, .accepted = accepted,
            .ai = (action == TEST_TRACK || action == TEST_RACE) && (direction & TRACK_AI),
        });
    }
}

static event_t read_event(uint32_t after)
{
    event_t event = {0};
    portENTER_CRITICAL(&lock);
    if (after < newest) {
        uint32_t oldest = newest > HISTORY ? newest - HISTORY + 1 : 1;
        uint32_t want = after + 1 < oldest ? oldest : after + 1;
        event = ring[(want - 1) % HISTORY];
        if (after+1<oldest) {
            for (unsigned i=0;i<8;i++) {
                if (laps[i].seq>after && laps[i].seq<event.seq) event=laps[i];
            }
        }
    }
    portEXIT_CRITICAL(&lock);
    return event;
}

size_t test_log_wire(uint32_t after,uint32_t *sequence,char *out,size_t capacity)
{
    if (capacity<TEST_LOG_LINE_CAPACITY+2) return 0;
    event_t e=read_event(after);
    if (!e.seq) return 0;
    uint16_t bytes=0;
    if (!strncmp(e.event,"ir_",3)) {
        // Preserve the existing specialized event schema.
        bytes=test_log_next(after,sequence,out+2,capacity-2);
        if (!bytes) return 0;
    } else {
        wire_t w={out+2,0,capacity-2};
        wire_put(&w,"E",1);
        wire_text(&w,e.event);
        wire_text(&w,e.state);
        wire_text(&w,e.reason);
        const uint32_t fields[]={e.seq,e.ms,e.accepted,e.ai,e.speed,e.value,e.direction,
            e.raw,e.track,e.line,e.imu_state,e.imu_fault,e.phase_changes,e.requested,
            e.phase,e.flags,e.mm,e.map_id,e.gz,e.turn_error,e.pivot_rejoin,e.steer,e.pan,
            e.steer_read,e.pan_read,e.ticks[0],e.ticks[1]};
        const float duty[]={e.left,e.right};
        wire_put(&w,fields,sizeof(fields));
        wire_put(&w,duty,sizeof(duty));
        bytes=wire_size(w);
        if (!bytes) return 0;
        *sequence=e.seq;
    }
    memcpy(out,&bytes,2);
    return bytes+2;
}

size_t test_log_next(uint32_t after, uint32_t *sequence, char *out, size_t capacity)
{
    event_t event=read_event(after);
    if (!event.seq) return 0;

    if (!strncmp(event.event,"ir_",3)) {
        int n=snprintf(out,capacity,
            "{\"seq\":%" PRIu32 ",\"ms\":%" PRIu32 ",\"event\":\"%s\","
            "\"run\":%" PRIu32 ",\"attempt\":%" PRIu32 ",\"lap\":%u,"
            "\"side\":%d,\"addr\":%u,\"raw\":\"%s\",\"bound\":%s,\"tx_ms\":%" PRIu32 "}\n",
            event.seq,event.ms,event.event,event.run,event.attempt,event.lap,
            event.direction,event.addr,event.ir_raw,event.accepted?"true":"false",event.tx_ms);
        if(n<0 || (size_t)n>=capacity)return 0;
        *sequence=event.seq;
        return (size_t)n;
    }
    int count = snprintf(out, capacity,
        "{\"seq\":%" PRIu32 ",\"ms\":%" PRIu32 ",\"event\":\"%s\",\"state\":\"%s\",\"reason\":\"%s\","
        "\"ok\":%s,\"ai\":%s,\"speed\":%u,\"value\":%d,\"direction\":%d,\"raw\":%u,\"track\":%u,\"line\":%u,"
        "\"imu\":[%u,%u],\"ep\":%u,\"req\":%u,\"phase\":%u,\"flags\":%u,\"mm\":%u,\"map\":%u,\"gz\":%d,\"turn_err\":%d,\"rejoin\":%d,\"steer_us\":%d,\"pan_us\":%d,\"servo_read\":[%u,%u],\"duty\":[%.1f,%.1f],\"ticks\":[%" PRId32 ",%" PRId32 "]}\n",
        event.seq, event.ms, event.event, event.state, event.reason, event.accepted ? "true" : "false", event.ai ? "true" : "false", (unsigned)event.speed,
        event.value, event.direction, (unsigned)event.raw, (unsigned)event.track, (unsigned)event.line,
        (unsigned)event.imu_state, (unsigned)event.imu_fault, (unsigned)event.phase_changes, event.requested, event.phase, event.flags, event.mm, event.map_id,
        event.gz, event.turn_error, event.pivot_rejoin, event.steer, event.pan, event.steer_read, event.pan_read, event.left, event.right, event.ticks[0], event.ticks[1]);
    // One unusually long event must never block all live relay updates.
    if (count >= TEST_LOG_LINE_CAPACITY) {
        count=snprintf(out,capacity,
            "{\"seq\":%" PRIu32 ",\"ms\":%" PRIu32 ",\"event\":\"%s\",\"state\":\"%s\",\"reason\":\"%s\","
            "\"ok\":%s,\"raw\":%u,\"track\":%u,\"gz\":%d,\"mm\":%u,\"ticks\":[%" PRId32 ",%" PRId32 "]}\n",
            event.seq,event.ms,event.event,event.state,event.reason,event.accepted?"true":"false",
            (unsigned)event.raw,(unsigned)event.track,event.gz,event.mm,event.ticks[0],event.ticks[1]);
    }
    if (count < 0 || (size_t)count >= capacity) {
        return 0;
    }
    *sequence = event.seq;
    return (size_t)count;
}

esp_err_t test_log_http_get(httpd_req_t *request)
{
    httpd_resp_set_type(request, "application/x-ndjson; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    char row[TEST_LOG_LINE_CAPACITY];
    uint32_t sequence = 0;
    /* Bound the work even if the control task continues to publish new events. */
    for (unsigned i = 0; i < HISTORY; ++i) {
        size_t bytes = test_log_next(sequence, &sequence, row, sizeof(row));
        if (!bytes) {
            break;
        }
        if (httpd_resp_send_chunk(request, row, bytes) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    return httpd_resp_send_chunk(request, NULL, 0);
}
