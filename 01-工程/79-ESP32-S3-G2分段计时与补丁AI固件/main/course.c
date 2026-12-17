#include "course.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"

typedef struct {
    int8_t turn, steer;
    uint8_t mask, quality;
    uint16_t elapsed_ms;
} course_bin_t;

static course_bin_t capture[2 * COURSE_MAX_BINS];
static portMUX_TYPE upload_lock = portMUX_INITIALIZER_UNLOCKED;
static unsigned upload_mode, upload_count, upload_good;
static uint32_t upload_epoch, upload_id;
static bool capture_busy, upload_reading;
static unsigned upload_status;

bool course_record_available(void)
{
    portENTER_CRITICAL(&upload_lock);
    bool available = !upload_mode && !capture_busy && !upload_reading;
    portEXIT_CRITICAL(&upload_lock);
    return available;
}

unsigned course_upload_status(void)
{
    portENTER_CRITICAL(&upload_lock);
    unsigned status = upload_status;
    portEXIT_CRITICAL(&upload_lock);
    return status;
}

static int nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool parse_marks(const char *text, course_profile_t *p)
{
    if (!p->verified) return false;
    unsigned length = p->count * COURSE_BIN_MM;
    char *end;
    if (!strncmp(text, "-1", 2)) end = (char *)(text + 2);
    else {
        if (*text < '0' || *text > '9') return false;
        unsigned long start = strtoul(text, &end, 10);
        if (start >= length) return false;
        p->start_mm = start;
        p->marked = true;
    }
    if (!strncmp(end, ":v", 2)) {
        end += 2;
        if (strcspn(end, ":") != 2 * p->count) return false;
        for (unsigned i = 0; i < p->count; ++i) {
            int high = nibble(*end++);
            int low = nibble(*end++);
            if (high < 0 || low < 0) return false;
            p->reference_speed[i] = 16 * high + low;
        }
    }
    while (*end) {
        if (*end != ':' || p->patch_count >= 3) return false;
        char kind = end[1];
        if (!kind || !strchr("?ABC", kind) || end[2] < '0' || end[2] > '9') return false;
        unsigned long mm = strtoul(end + 2, &end, 10);
        if (mm >= length) return false;
        p->patches[p->patch_count].kind = kind;
        p->patches[p->patch_count++].mm = mm;
    }
    return true;
}

bool course_profile_parse(const char *body, course_profile_t *profile)
{
    *profile = (course_profile_t){0};
    if (!*body || !strcmp(body, "0")) return true;
    char *end;
    if (*body < '1' || *body > '9') return false;
    unsigned long id = strtoul(body, &end, 10);
    if (!id || id > UINT32_MAX || *end != ',' ||
        (end[1] != '0' && end[1] != '1') || end[2] != ',') return false;
    const char *data = end + 3;
    size_t size = strcspn(data, ":");
    if (!*data && end[1] == '0') {
        profile->id = id;
        return true;
    }
    if (size % 4 || size / 4 < 30 || size / 4 > COURSE_MAX_BINS) return false;
    profile->id = id;
    profile->verified = end[1] == '1';
    profile->count = size / 4;
    for (unsigned i = 0; i < profile->count; ++i) {
        int digits[4];
        for (unsigned j = 0; j < 4; ++j) {
            digits[j] = nibble(data[4 * i + j]);
            if (digits[j] < 0) return false;
        }
        profile->turn[i] = (int8_t)(16 * digits[0] + digits[1]);
        profile->steer[i] = (int8_t)(16 * digits[2] + digits[3]);
        if (abs(profile->turn[i]) > 100 || abs(profile->steer[i]) > 100) return false;
    }
    return !data[size] || parse_marks(data + size + 1, profile);
}

void course_start(course_run_t *run, unsigned flags, uint32_t epoch)
{
    *run = (course_run_t){.mode = flags & (TRACK_LEARN | TRACK_VERIFY | TRACK_MAP), .epoch = epoch};
    if (run->mode & (TRACK_LEARN | TRACK_VERIFY)) {
        portENTER_CRITICAL(&upload_lock);
        capture_busy = !upload_reading && !upload_mode;
        run->capturing = capture_busy;
        if (capture_busy) upload_status = 0;
        portEXIT_CRITICAL(&upload_lock);
    }
}

static void locate(course_run_t *r, const course_profile_t *p)
{
    unsigned width = r->history_count;
    /* The cursor is the last completed bin, even during history warm-up.
       Otherwise the bounded prior lags by 70 cm at the first rematch. */
    unsigned prediction = (r->cursor + 1) % p->count;
    /* After a short swing, use a shorter clean history only for local
       odometry re-lock. Do not weaken global matching from an unknown start. */
    bool local = r->phase == COURSE_DEGRADED && r->mode == TRACK_MAP &&
                 (r->loss_reason == MAP_LOSS_SWING || r->loss_reason == MAP_LOSS_EDGE ||
                  r->loss_reason == MAP_LOSS_BLANK) && r->matched_distance > 0 &&
                 r->total_mm - r->matched_distance < 1500;
    if (width < (local ? 5U : 8U) || r->bad_odom_s > 0 || r->outer_s > 0.025f || r->loss_s > 0.015f ||
        (r->swings >= 2 && r->swing_age_s < 0.12f)) {
        r->cursor = prediction;
        r->matches = 0;
        return;
    }
    unsigned best = UINT32_MAX, second = UINT32_MAX, index = 0;
    int signal = 0;
    for (unsigned j = 0; j < width; ++j) {
        unsigned h = (r->count - 1 - j) % COURSE_HISTORY;
        if (r->history[h]) signal += abs(r->turn_history[h]);
    }
    if (signal < 48 && !local) {
        r->cursor = prediction;
        r->matches = 0;
        return;
    }

    unsigned scores[COURSE_MAX_BINS];
    for (unsigned i = 0; i < p->count; ++i) {
        unsigned score = 0;
        for (unsigned j = 0; j < width; ++j) {
            unsigned h = (r->count - 1 - j) % COURSE_HISTORY;
            unsigned bin = (i + p->count - j) % p->count;
            score += abs(r->turn_history[h] - p->turn[bin]);
            if (r->history[h]) score += abs(r->steer_history[h] - p->steer[bin]) / 4;
        }
        scores[i] = score;
        if (score < best) {
            best = score;
            index = i;
        }
    }
    for (unsigned i = 0; i < p->count; ++i) {
        unsigned distance = i > index ? i - index : index - i;
        if (distance > 2 && distance + 2 < p->count && scores[i] < second) second = scores[i];
    }
    unsigned hypothesis = ((r->matches ? r->candidate : r->cursor) + 1) % p->count;
    unsigned error = hypothesis > index ? hypothesis - index : index - hypothesis;
    bool continuous = error <= 1 || error + 1 >= p->count;
    /* Similar opposite corners can have indistinguishable signatures.
       Keep the last trusted odometry phase as a bounded local prior. */
    bool prior = r->phase == COURSE_DEGRADED && r->matched_distance > 0 &&
                 r->total_mm - r->matched_distance < 2200 && r->bad_odom_s < 0.04f;
    /* Test a bounded phase correction after edge/blank loss. Require
       repeated agreement before handing control back to the map. */
    unsigned nearby = prediction;
    if (prior && local && signal>=48) {
        unsigned prev=(prediction+p->count-1)%p->count, next=(prediction+1)%p->count;
        if (scores[prev]+3*width<scores[nearby]) nearby=prev;
        if (scores[next]+3*width<scores[nearby]) nearby=next;
    }
    if (prior && scores[nearby] <= best + 4*width && scores[nearby] <= 14*width) {
        index = nearby;
        unsigned delta = (index + p->count - hypothesis)%p->count;
        continuous = !r->matches || delta<=1 || delta==p->count-1;
        best = scores[index];
    } else prior = false;
    if ((prior && (!local || best <= 13*width)) ||
        (signal >= 48 && width >= 8 && best <= 18 * width && second > best + 3 * width)) {
        r->matches = continuous ? r->matches + 1 : 1;
        r->candidate = index;
        if (r->matches >= 3) {
            r->cursor = index;
            /* Evidence gathered while line control was steering must not
               invalidate the new lock on its very first observation. */
            r->swings = r->disagreement_mm = 0;
            r->side = r->pending_side = 0;
            r->swing_age_s = r->side_s = 0;
            r->outer_mm = r->outer_s = r->loss_s = r->loss_mm = 0;
            r->phase = COURSE_LOCKED;
            r->confirmed_mm += COURSE_BIN_MM;
            r->matched_distance = r->total_mm;
            return;
        }
    } else {
        r->matches = 0;
    }
    r->cursor = prediction;
}

static void lose_lock(course_run_t *r, uint8_t reason)
{
    r->loss_reason = reason;
    r->phase = COURSE_DEGRADED;
    r->matches = 0;
    r->history_count = 0;
    r->swings = 0;
    r->disagreement_mm = 0;
    r->side = 0;
}

/* A rounded rectangle often repeats after HALF a lap. Find two opposed
   straights with a loaded corner on either side of each straight. Normalize
   turn scale independently on each traversal (tyre slip changes its gain).
   Use sums only, without trig, allocation or a search in the 5 ms loop. */
static bool loop_shape(unsigned first, unsigned n, int *sum)
{
    int net=0, magnitude=0, flat=0, peak=0;
    unsigned quality=0;
    for (unsigned i=0;i<n;++i) {
        course_bin_t v=capture[first+i];
        net+=v.turn;
        magnitude+=abs(v.turn);
        quality+=v.quality;
        flat+=abs(v.turn)<=12;
        peak+=abs(v.turn)>=22;
    }
    *sum=net;
    if (abs(net)<1400 || abs(net)>3000 || abs(net)*10<6*magnitude ||
        flat*7<(int)n || peak*6<(int)n || quality<80*n) return false;
    int best=0;
    /* Integrated half-lap yaw must be close to 180 degrees at two
       opposing flats. Require actual turning between those flats. */
    unsigned half=n/2;
    int arc=0;
    for (unsigned i=0;i<half;++i) arc+=capture[first+i].turn;
    int streak=0;
    for (unsigned i=0;i<n;++i) {
        int a=capture[first+i].turn, b=capture[first+(i+half)%n].turn;
        if (abs(a)<=15 && abs(b)<=15 && abs(2*arc-net)*100<=25*abs(net)) {
            ++streak;
            if (streak>best) best=streak;
        } else streak=0;
        arc+=b-a;
    }
    return best>=3;
}

static int period_cost(unsigned period, unsigned count)
{
    /* Use a three-bin window to suppress encoder quantisation and
       a single steering correction. Keep the straight/turn transitions. */
    int error=0;
    for (unsigned i=1;i+period+1<count;++i) {
        int a=0,b=0;
        for (unsigned j=i-1;j<=i+1;++j) {
            a+=capture[j].turn;
            b+=capture[j+period].turn;
        }
        error+=abs(a-b);
    }
    return error*10/(3*(int)(count-period-2));
}

static void check_closure(course_run_t *r, const course_profile_t *p, int turn)
{
    r->signed_turn+=turn;
    unsigned total=r->count, reference=p->count;
    if (r->complete || total<30 || total>2*COURSE_MAX_BINS) return;
    int a,b;
    if (!r->progress_laps && total<=COURSE_MAX_BINS &&
        (reference ? total>=reference : abs(r->signed_turn)>=(r->signed_turn<0 ? 1600 : 1850)) &&
        loop_shape(0,total,&a)) r->progress_laps=1; /* provisional only */
    if (total<60 || (total&1)) return;
    unsigned n=total/2;
    if (reference && (n*100<reference*94 || n*100>reference*110)) return;
    if (!loop_shape(0,n,&a) || !loop_shape(n,n,&b) ||
        (a<0)!=(b<0) || abs(a-b)*100>32*abs(a)) return;
    int cost=period_cost(n,total);
    if (cost>155) return;
    unsigned best=n;
    int low=cost;
    unsigned span=n/10;
    if (span>12) span=12;
    for (unsigned k=n-span;k<=n+span && k<=COURSE_MAX_BINS;++k) {
        if (k<30) continue;
        int score=period_cost(k,total);
        if (score<low) {low=score; best=k;}
    }
    /* Several consecutive estimates must converge on the same period.
       Don't accept an early match while a better longer lag is visible. */
    if (abs((int)best-(int)r->estimated_lap)>2) r->match_votes=0;
    r->estimated_lap=best;
    ++r->match_votes;
    if (best>n || low+13<cost || (reference && n+1<reference)) return;
    if (r->match_votes<2 && n<COURSE_MAX_BINS && cost>65) return;
    r->lap_bins=n;
    r->progress_laps=2;
    r->complete=true;
}

static void finish_bin(course_run_t *r, const course_profile_t *p)
{
    float fraction = r->bin_good / r->bin_mm;
    int turn = lroundf(fmaxf(-100, fminf(100, 230 * r->bin_turn / r->bin_mm)));
    int steer = lroundf(fmaxf(-100, fminf(100, 100 * r->bin_steer / r->bin_mm)));
    unsigned slot = r->count % COURSE_HISTORY;
    r->turn_history[slot] = turn;
    r->steer_history[slot] = steer;
    r->history[slot] = fraction >= 0.70f;
    if (r->capturing && r->count < 2 * COURSE_MAX_BINS) {
        /* Record the most frequent optical width by distance, not a single end sample. */
        unsigned width = 0;
        for (unsigned i = 1; i <= 8; ++i)
            if (r->width_mm[i] > r->width_mm[width]) width = i;
        capture[r->count] = (course_bin_t){turn, steer, r->width_mask[width],
            lroundf(100 * fraction), lroundf(fminf(65535, 1000 * r->bin_time))};
    }
    ++r->count;
    if (r->capturing) {
        check_closure(r, p, turn);
        if (!r->complete && r->count >= 2 * COURSE_MAX_BINS) r->invalid = true;
    }
    if (r->history_count < COURSE_HISTORY) ++r->history_count;
    if (p->count && r->mode & (TRACK_VERIFY | TRACK_MAP)) {
        if (r->phase != COURSE_LOCKED) {
            if (fraction >= 0.70f) locate(r, p);
            else {
                r->cursor = (r->cursor + 1) % p->count;
                r->matches = 0;
            }
        } else {
            r->cursor = (r->cursor + 1) % p->count;
            /* Correct at most one bin when a bend consistently arrives
               early/late. Ignore single-sensor drift on straight segments. */
            if (fraction >= 0.78f && r->history_count >= 8 && !(r->count % 4)) {
                int costs[3] = {0};
                for (unsigned j=0;j<8;++j) {
                    unsigned h=(r->count-1-j)%COURSE_HISTORY;
                    if (!r->history[h]) continue;
                    for (unsigned k=0;k<3;++k)
                        costs[k] += abs(r->turn_history[h]-p->turn[(r->cursor+p->count-1+k-j)%p->count]);
                }
                if (costs[0]+36<costs[1] && costs[0]<costs[2]) r->cursor=(r->cursor+p->count-1)%p->count;
                else if (costs[2]+36<costs[1]) r->cursor=(r->cursor+1)%p->count;
            }
            /* High-speed wheel slip and optical offset must not rewrite the map.
               Only an extended disagreement invalidates the current lock. */
            int expected = p->turn[r->cursor];
            /* Do not wait 1.7 m through a mapped bend if several consecutive
               reliable bins show a turn in the wrong direction or no turn. */
            int mismatch = abs(turn - expected);
            if (fraction >= 0.75f && mismatch >= 32) {
                r->disagreement_mm += COURSE_BIN_MM;
                if (r->disagreement_mm >= 400) lose_lock(r,MAP_LOSS_TURN);
            } else if (fraction >= 0.75f) {
                r->disagreement_mm = 0;
                r->matched_distance = r->total_mm;
                r->confirmed_mm += COURSE_BIN_MM;
            }
        }
        if (r->phase == COURSE_LOCKED && r->total_mm - r->matched_distance > 1700) lose_lock(r,MAP_LOSS_STALE);
    }
    memset(r->width_mm, 0, sizeof(r->width_mm));
    r->bin_time = 0;
    r->bin_mm = r->bin_good = r->bin_turn = r->bin_steer = 0;
}

static void observe_position(course_run_t *r, line_observation_t optics, bool odometry, float dt, float traveled)
{
    r->bad_odom_s = odometry ? 0 : r->bad_odom_s + dt;
    r->loss_s = optics.mask ? fmaxf(0, r->loss_s - 2 * dt) : r->loss_s + dt;
    r->loss_mm = optics.mask ? fmaxf(0, r->loss_mm - 2 * traveled) : r->loss_mm + traveled;
    /* Repeated full swings can cross the center too often for edge dwell alone. */
    int side = optics.mask && fabsf(optics.center) >= 1.5f ? (optics.center > 0 ? 1 : -1) : 0;
    if (side != r->pending_side) {
        r->pending_side = side;
        r->side_s = 0;
    }
    r->side_s += dt;
    r->swing_age_s += dt;
    if (r->swing_age_s > 0.30f) {
        r->swings = 0;
        r->side = 0;
    }
    if (side && r->side_s >= 0.014f) {
        if (r->side && r->side != side) ++r->swings;
        r->side = side;
        r->swing_age_s = 0;
    }
    bool outside = !optics.mask || fabsf(optics.center) >= 2.15f;
    r->outer_s = outside ? r->outer_s + dt : fmaxf(0, r->outer_s - 2 * dt);
    r->outer_mm = outside ? r->outer_mm + traveled : fmaxf(0, r->outer_mm - 2 * traveled);
    if (r->phase != COURSE_LOCKED) {
        if (r->bad_odom_s>=0.08f) r->matched_distance=0;
        return;
    }
    if (r->bad_odom_s >= 0.18f) lose_lock(r, MAP_LOSS_ODOMETRY);
    else if (r->swings >= 3) lose_lock(r, MAP_LOSS_SWING);
    else if (r->loss_s >= (r->mode == TRACK_MAP ? 0.110f : 0.30f) || r->loss_mm >= 260)
        lose_lock(r, MAP_LOSS_BLANK);
    else if (r->outer_s >= 0.25f || r->outer_mm >= 230) lose_lock(r, MAP_LOSS_EDGE);
}

static void map_target(const course_run_t *r, const course_profile_t *p,
                       float speed_mm_s, course_guidance_t *g)
{
    /* Recorded steering already includes lead at learning speed. Predict the
       extra travel during actuator lag and interpolate in distance, not time. */
    unsigned current = (r->cursor + 1) % p->count;
    unsigned next = (current + 1) % p->count;
    float fraction = r->bin_mm / COURSE_BIN_MM;
    float reference = 10 * (p->reference_speed[current] * (1 - fraction) +
                            p->reference_speed[next] * fraction);
    float extra = fmaxf(0, speed_mm_s - reference);
    float ahead_mm = 18 + fminf(155, extra * 0.075f);
    float offset = 0.5f + (r->bin_mm + ahead_mm) / COURSE_BIN_MM;
    unsigned whole = (unsigned)offset;
    unsigned first = (r->cursor + whole) % p->count;
    unsigned second = (first + 1) % p->count;
    float ratio = offset - whole;
    float turn = p->turn[first] + ratio * (p->turn[second] - p->turn[first]);
    float steer = p->steer[first] + ratio * (p->steer[second] - p->steer[first]);
    /* Remove short steering spikes in the learned lap. Keep constant
       curvature and the distance phase of the original interpolation. */
    unsigned before = (first + p->count - 1) % p->count, after = (second + 1) % p->count;
    float weight = 0.20f * fminf(1, extra / 380);
    float neighbors = (1-ratio)*(p->steer[before]+p->steer[second]) +
                      ratio*(p->steer[first]+p->steer[after]);
    steer += weight*(neighbors-2*steer);
    g->curvature = turn / 230;
    float fast = fminf(1, extra / 720);
    /* Taper out straight-line filtering continuously as curvature rises. */
    float straight = fminf(1, fmaxf(0, (16 - fabsf(turn)) / 10));
    /* Old profiles contain 8-20% steering even with near-zero measured
       curvature. Do not replay their trim around the new mechanical neutral. */
    float trim = fminf(8, fmaxf(-8, 0.35f*steer));
    steer += (0.78f+0.22f*fast) * straight * (trim - steer);
    g->steer = steer * 0.01f;
    if (fabsf(g->steer) < 0.09f && fabsf(turn) >= 16) g->steer = 0.003f * turn;
}

course_guidance_t course_guidance(course_run_t *r, const course_profile_t *p,
                                  unsigned speed, bool tail, bool odometry, float dt,
                                  float traveled, float wheel_delta, line_observation_t optics,
                                  float steer, float speed_mm_s)
{
    course_guidance_t g = {.speed = speed};
    // No course selected: only advance the entry pulse. A dropout must
    // cancel the pulse even when tail is vetoed for that tick.
    if (!r->mode) {
        if (odometry && traveled>0)
            r->tail_cool_mm=fmaxf(0,r->tail_cool_mm-traveled);
        if (!tail && !r->tail_armed && !r->tail_inside && !r->tail_entry_s) return g;
        return course_tail(r,g,tail,odometry,dt,optics,steer,speed_mm_s,false);
    }
    if (!r->phase && (r->mode & (TRACK_VERIFY | TRACK_MAP))) {
        if (r->mode==TRACK_VERIFY)
            for (unsigned i=0;i<p->count;i++) r->reference_turn+=p->turn[i];
        r->phase = COURSE_LOCATING;
        if ((r->mode == TRACK_VERIFY && p->count) || (r->mode == TRACK_MAP && p->marked && p->verified && p->count)) {
            unsigned start = r->mode == TRACK_VERIFY ? 0 : p->start_mm;
            r->cursor = (start / COURSE_BIN_MM + p->count - 1) % p->count;
            r->bin_mm = start % COURSE_BIN_MM;
            r->phase = COURSE_LOCKED;
        }
    }
    uint8_t mask = optics.mask;
    if (r->mode & (TRACK_MAP | TRACK_VERIFY)) {
        observe_position(r, optics, odometry, dt, odometry ? traveled : 0);
    }
    if (r->capturing && traveled <= 0 && r->total_mm > 0) r->bin_time += dt;
    if (odometry && traveled > 0) {
        r->good_mm += mask ? traveled : 0;
        bool reliable = mask && (r->mode != TRACK_MAP || fabsf(optics.center) < 2.15f);
        float remaining = traveled;
        while (remaining > 0.0001f) {
            float room = COURSE_BIN_MM - r->bin_mm;
            float step = fminf(remaining, room);
            r->total_mm += step;
            r->bin_mm += step;
            r->bin_turn += wheel_delta * step / traveled;
            r->bin_steer += steer * step;
            r->bin_good += reliable ? step : 0;
            if (r->capturing) {
                r->bin_time += dt * step / traveled;
                unsigned width = __builtin_popcount((unsigned)mask);
                r->width_mm[width] += step;
                r->width_mask[width] = mask;
            }
            remaining -= step;
            if (step >= room) finish_bin(r, p);
        }
        r->tail_cool_mm = fmaxf(0, r->tail_cool_mm - traveled);
    }
    if (r->mode == TRACK_LEARN) g.speed = 30;
    if (r->mode == TRACK_VERIFY) {
        /* A reverse validation can start at either end of a straight.
           Do not inject forward steering on the opposite lap. */
        if (abs(r->signed_turn)>135 && (int64_t)r->reference_turn*r->signed_turn<0)
            r->reverse_verify=true;
        g.speed = 50;
        if (!r->reverse_verify && p->count && r->phase == COURSE_LOCKED && odometry) {
            map_target(r,p,speed_mm_s,&g);
            g.assist = true;
        }
    }
    if (r->mode == TRACK_MAP) {
        g.locked = p->count && p->verified && r->phase == COURSE_LOCKED;
        if (g.locked) map_target(r, p, speed_mm_s, &g);
        else g.speed = speed < 50 ? speed : 50;
    }

    return course_tail(r,g,tail,odometry,dt,optics,steer,speed_mm_s,false);
}

course_guidance_t course_tail(course_run_t *r, course_guidance_t g, bool tail, bool odometry,
    float dt, line_observation_t optics, float steer, float speed_mm_s, bool race_nav)
{
    uint8_t mask=optics.mask;
    /* One direction-consistent pulse per bend, armed only after real
       steering and optical displacement agree. Wait for a settled exit. */
    bool live_turn = (!r->mode || race_nav) && fabsf(steer)>=0.29f && steer*optics.center>=0.34f
                     && fabsf(optics.center)>=1.5f;
    bool map_turn = (g.locked || (race_nav && g.blend>.75f && g.curvature*steer>0.008f))
                     && fabsf(g.curvature)>=18.0f/230;
    int side=(map_turn ? g.curvature : steer)>0 ? 1 : -1;
    bool available=tail && mask && odometry && g.speed>=70 && speed_mm_s>=420 &&
                   (!map_turn || (side*optics.center >= -0.55f && side*steer >= -0.08f));
    if (available && (live_turn || map_turn)) {
        if (!r->tail_armed && side!=r->tail_side) {
            r->tail_side=side;
            r->tail_entry_s=0;
        }
        r->tail_entry_s+=dt;
        r->tail_reset_s=0;
    } else {
        r->tail_entry_s=0;
        if (mask && fabsf(optics.center)<=1 && fabsf(steer)<0.26f) r->tail_reset_s+=dt;
        else r->tail_reset_s=0;
        if (r->tail_reset_s>=0.10f) r->tail_inside=false;
    }
    /* On the uncharted track wait for sustained load through a taped
       joint. A locked bend already has independent curvature evidence. */
    float entry_delay = map_turn ? 0.020f : 0.030f;
    // A mild correction on an exit must not spend the next bend's
    // 520 mm cooldown. Keep original timing for edges and mapped arcs.
    if (!map_turn && fabsf(optics.center)<2.45f) entry_delay=.115f;
    if (!r->tail_inside && !r->tail_armed && r->tail_entry_s>=entry_delay && r->tail_cool_mm<=0) {
        r->tail_inside=r->tail_armed=true;
        r->tail_age=0;
        r->tail_cool_mm=520;
    }
    if (r->tail_armed) {
        r->tail_age+=dt;
        float t=r->tail_age;
        if (!available || t>=0.19f || (!map_turn && r->tail_side*optics.center<1.0f) ||
            (map_turn && side!=r->tail_side)) r->tail_armed=false;
        else g.split=r->tail_side*0.19f*fminf(1.0f,fminf(t/0.040f,(0.19f-t)/0.085f));
    }
    return g;
}

unsigned course_position(const course_run_t *r, const course_profile_t *p)
{
    if (!p->count || r->phase != COURSE_LOCKED) return 0;
    return ((r->cursor + 1) * COURSE_BIN_MM + (unsigned)r->bin_mm) % (p->count * COURSE_BIN_MM);
}

char course_upcoming(const course_run_t *r, const course_profile_t *p, unsigned *ahead_mm)
{
    if (r->phase != COURSE_LOCKED || !p->count) return 0;
    unsigned length = p->count * COURSE_BIN_MM;
    unsigned position = course_position(r, p);
    unsigned nearest = length;
    char kind = 0;
    for (unsigned i = 0; i < p->patch_count; ++i) {
        unsigned distance = (p->patches[i].mm + length - position) % length;
        if (distance < nearest) {
            nearest = distance;
            kind = p->patches[i].kind;
        }
    }
    if (kind) *ahead_mm = nearest;
    return kind;
}

void course_finish(course_run_t *r, const course_profile_t *p, bool clean)
{
    if (!r->capturing) return;
    /* Transfer the entire measured prefix, including manual stops.
       The server can trim extra distance and isolate damaged laps. */
    bool geometry_ok = r->count >= 30 && r->count <= 2*COURSE_MAX_BINS;
    bool verification = r->mode == TRACK_VERIFY && p->id;
    portENTER_CRITICAL(&upload_lock);
    if (clean && geometry_ok && (r->mode == TRACK_LEARN || verification)) {
        upload_status = 1;
        upload_mode = r->mode;
        upload_epoch = r->epoch;
        upload_id = p->id;
        upload_count = r->count;
        upload_good = lroundf(100 * r->good_mm / r->total_mm);
    } else upload_status = 3;
    capture_busy = false;
    portEXIT_CRITICAL(&upload_lock);
    r->capturing = false;
}

size_t course_upload_read(char *out, size_t capacity, uint32_t *epoch)
{
    portENTER_CRITICAL(&upload_lock);
    bool available = upload_mode && !capture_busy && !upload_reading;
    if (available) upload_reading = true;
    portEXIT_CRITICAL(&upload_lock);
    if (!available) return 0;
    size_t used = snprintf(out, capacity, "%lu,%u,%lu,%u,%02u,5\n", (unsigned long)upload_epoch,
                           upload_mode, (unsigned long)upload_id, upload_count, upload_good);
    if (used < capacity) {
        for (unsigned i = 0; i < upload_count; ++i) {
            course_bin_t b = capture[i];
            int bytes = snprintf(out + used, capacity - used, "%02x%02x%02x%02x%04x",
                                 (unsigned)(uint8_t)b.turn, (unsigned)(uint8_t)b.steer,
                                 (unsigned)b.mask, (unsigned)b.quality, (unsigned)b.elapsed_ms);
            if (bytes < 0 || (size_t)bytes >= capacity - used) {
                used = capacity;
                break;
            }
            used += bytes;
        }
    }
    *epoch = upload_epoch;
    portENTER_CRITICAL(&upload_lock);
    upload_reading = false;
    portEXIT_CRITICAL(&upload_lock);
    return used < capacity ? used : 0;
}

void course_upload_ack(uint32_t epoch, bool accepted)
{
    portENTER_CRITICAL(&upload_lock);
    if (upload_mode && upload_epoch == epoch) {
        upload_mode = 0;
        upload_status = accepted ? 2 : 3;
    }
    portEXIT_CRITICAL(&upload_lock);
}
