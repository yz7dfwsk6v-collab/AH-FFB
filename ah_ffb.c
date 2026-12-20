/*
 * AH-FFB v1.66 - Aces High III -> force feedback stick bridge
 *
 * Listens to the Aces High "Output flight data" stream (UDP, 127.0.0.1:556 by default),
 * works out what the air is doing to the aircraft, and plays it on a DirectInput
 * force feedback stick: stick weight from dynamic pressure, G force against the pull,
 * air damping, stall buffet, skid lean, runway rumble, and a control lock in fast dives.
 *
 * It does not read or write game memory and sends nothing to the game.
 * Two optional buttons read the game's controller map files (settings\*.jsm):
 * "Check controls" lists them, "Copy controls to VR" copies them to VR_*.jsm after a backup.
 *
 * One .exe, no installer. Uses only Windows' own DirectInput, Winsock, GDI and shell.
 * Network: one UDP socket bound to loopback for receiving. Nothing is ever sent.
 *
 * Packet: 21 comma-separated numbers per line, about 100 per second.
 * Format per the developer's flightdata.txt (Aces High folder):
 *  [0] format version (hex 30309)  [1] clock s  [2] SimType (1 = plane)  [3,4,5] position ft (4 = altitude; 3 and 5 always 0)
 *  [6,7,8] velocity ft/s (7 = up)
 *  [9,10,11] accel ft/s2  [12] bank  [13] pitch  [14] heading (deg)  [15-17] rates
 *
 * MIT License. See LICENSE.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>

#define D2R 0.017453292519943295
/* Build name, written at the top of every log. A developer build (-DAHFFB_DEV) only adds logging:
   the debug trace starts switched on, and a second file records what the lock logic decided on every tick.
   It never changes a force. */
#ifndef AHFFB_BUILD
#define AHFFB_BUILD "v1.66"
#endif
#ifdef AHFFB_DEV
#define DEV_ON 1
#else
#define DEV_ON 0
#endif
typedef struct {
    double master, q_ref, min_s, max_s, roll_ratio, g_gain, smooth;
    double damper, aoa_start, aoa_full, buffet, mach_start, mach_full;
    double skid_gain, skid_max, bob_gain, bob_max, rumble, lock;
    int skid_invert;
} Cfg;
typedef struct { int ok, flying, id; double t, alt, mph, q, nz, ny, aoa, mach, vs, bank, pitch, hdg; } Sample;
typedef struct { double pitch, roll, damp, damp_p, buf_mag, buf_hz, skid, bob, comp; int dead; } Feel;
typedef struct { double conf, last_t, thump, sink; int on; } Ground;
/* Elevator authority, learned from the game itself: how much angle of attack the plane gives per unit of stick.
   Aces High cuts that as the controls load up or lock (compressibility), so when the ratio collapses,
   the game has locked the stick - whatever the plane, whatever the speed. */
#define AUTH_NB 40
#define AUTH_QSTEP 20.0
typedef struct { double an, qn, kref, a, hist[32], tab[AUTH_NB], used, low, meas_t, idle_t; int hi, tabn[AUTH_NB], tgood[AUTH_NB], measuring, kn, dead; } Auth;

static void cfg_defaults(Cfg *c) {
    c->master = 1.0; c->q_ref = 450; c->min_s = 0.08; c->max_s = 0.90; c->roll_ratio = 0.65; c->g_gain = 0.15; c->smooth = 0.15;
    c->damper = 0.30; c->aoa_start = 12; c->aoa_full = 16; c->buffet = 0.35; c->mach_start = 0.67; c->mach_full = 0.74;
    c->skid_gain = 0.5; c->skid_max = 0.25; c->bob_gain = 0.15; c->bob_max = 0.60; c->rumble = 0.10; c->lock = 1.0; c->skid_invert = 0;
}
static double mph_to_q(double mph);
/* feel tiers: 0 Gentle, 1 Smooth, 2 Full */
static const char *TIER_NAME[3] = { "Gentle", "Smooth", "Full" };
static void cfg_tier(Cfg *c, int tier) {
    static const double T[3][13] = {
        /* master  full-weight mph  max   g_gain  G/G   Gmax  shake  damp  skid/G skidmax rumble roll  lock */
        { 0.60,    480,             0.70, 0.10,   0.08, 0.35, 0.20,  0.20, 0.30,  0.15,   0.05,  0.60, 0.50 },
        { 0.85,    430,             0.85, 0.15,   0.13, 0.50, 0.30,  0.30, 0.50,  0.25,   0.10,  0.65, 0.75 },
        { 1.00,    340,             1.00, 0.25,   0.32, 1.00, 0.60,  0.40, 0.90,  0.40,   0.22,  0.75, 1.00 } };
    const double *t = T[tier < 0 ? 0 : tier > 2 ? 2 : tier];
    c->master = t[0]; c->q_ref = mph_to_q(t[1]); c->max_s = t[2]; c->g_gain = t[3]; c->bob_gain = t[4]; c->bob_max = t[5];
    c->buffet = t[6]; c->damper = t[7]; c->skid_gain = t[8]; c->skid_max = t[9]; c->rumble = t[10]; c->roll_ratio = t[11]; c->lock = t[12];
}
static double clamp(double x, double a, double b) { return x < a ? a : x > b ? b : x; }
static double mph_to_q(double mph) { double v = mph / 0.6818; return 0.5 * 0.0023769 * v * v; }

static Sample parse_line(const char *s) {
    Sample r; double v[21]; int n = 0, i; char *end;
    memset(&r, 0, sizeof r);
    while (n < 21) { v[n] = strtod(s, &end); if (end == s) break; n++; s = end; if (*s == ',') s++; else break; }
    if (n < 15) return r;
    double h = v[14] * D2R, th = v[13] * D2R, ph = v[12] * D2R;
    double f[3]  = { -sin(h) * cos(th), sin(th),  cos(h) * cos(th) };      /* body axes in world coords, y up */
    double u0[3] = {  sin(h) * sin(th), cos(th), -cos(h) * sin(th) };
    double r0[3] = {  cos(h), 0, sin(h) };
    double u[3], rt[3];
    for (i = 0; i < 3; i++) { u[i] = u0[i] * cos(ph) + r0[i] * sin(ph); rt[i] = r0[i] * cos(ph) - u0[i] * sin(ph); }
    double vel[3] = { v[6], v[7], v[8] }, sf[3] = { v[9], v[10] + 32.174, v[11] };
    double vf = 0, vu = 0, nz = 0, ny = 0, sp;
    for (i = 0; i < 3; i++) { vf += vel[i] * f[i]; vu += vel[i] * u[i]; nz += sf[i] * u[i]; ny += sf[i] * rt[i]; }
    sp = sqrt(vel[0]*vel[0] + vel[1]*vel[1] + vel[2]*vel[2]);
    double alt = clamp(v[4], 0, 36000), tr = 1 - 6.8756e-6 * alt;
    r.ok = 1; r.id = (int)v[0]; r.t = v[1]; r.flying = v[2] == 1; r.alt = v[4]; r.mph = sp * 0.6818; r.vs = v[7];
    r.q = 0.5 * 0.0023769 * pow(tr, 4.2561) * sp * sp;
    r.mach = sp / (1116.45 * sqrt(tr));
    r.nz = nz / 32.174; r.ny = ny / 32.174;
    r.aoa = sp > 60 ? atan2(-vu, vf) / D2R : 0;
    r.bank = v[12]; r.pitch = v[13]; r.hdg = v[14];
    return r;
}

/* wheels on the ground? no height-above-ground in the data, so: slow, and not moving up or down at all */
static void ground_update(Ground *g, const Sample *s) {
    double dt = s->t - g->last_t; g->last_t = s->t;
    if (dt <= 0 || dt > 0.5) dt = 0.01;
    int still = s->flying && s->mph < 150 && fabs(s->vs) < 0.8;
    if (still) g->conf += dt; else { g->conf = 0; g->sink = s->vs < -1.2 ? -s->vs : 0; }
    if (fabs(s->vs) > 4) g->on = 0;
    if (g->sink > 2.5 && g->conf > 0.2 && s->mph > 40) { g->thump = clamp(g->sink / 12.0, 0.25, 1.0); g->sink = 0; }   /* touchdown */
    if (!g->on && g->conf > 1.0) g->on = 1;
    if (!s->flying) { g->on = 0; g->conf = 0; }
    g->thump *= exp(-dt / 0.12);
}

/* Which way is "pull" on this stick? Standard is: pulling raises the pitch axis value. Check it once against the
   flying (stick moves and G moves together), using changes around their running averages so a stick that rests
   off-centre cannot fool it. Decide once on strong evidence, then never change for the rest of the run. */
typedef struct { double ybar, nbar, ys, ns, ev, evmin, evmax; int init, decided, pull; } PullLearn;
static void pull_update(PullLearn *p, const Sample *s, double y_norm, int ground, double dt) {
    double k;
    if (!p->pull) p->pull = 1;
    if (p->decided || !s->flying || ground || s->mph < 180 || fabs(s->aoa) > 12) return;
    if (!p->init) { p->ybar = p->ys = y_norm; p->nbar = p->ns = s->nz; p->init = 1; }
    /* v1.66: smooth both over half a second first. The aircraft answers the stick about 0.2 s late, so a fast
       wiggle used to read as "opposite"; and below 180 mph it answers too slowly to judge at all. */
    k = dt / 0.5; p->ys += (y_norm - p->ys) * k; p->ns += (s->nz - p->ns) * k;
    p->ybar += (p->ys - p->ybar) * dt / 8.0; p->nbar += (p->ns - p->nbar) * dt / 8.0;
    p->ev += (p->ys - p->ybar) * clamp(p->ns - p->nbar, -3, 3) * dt * 10;
    if (p->ev < p->evmin) p->evmin = p->ev;
    if (p->ev > p->evmax) p->evmax = p->ev;
    /* standard direction is confirmed on normal evidence; reversing it needs five times as much */
    if (p->ev > 6) { p->pull = 1; p->decided = 1; }
    else if (p->ev < -30) { p->pull = -1; p->decided = 1; }
}
static void auth_reset(Auth *a) { memset(a, 0, sizeof *a); a->kref = 13; a->a = 1; a->used = 1; a->qn = 0; }
/* d = stick deflection toward "pull", -1..+1 */
static void auth_update(Auth *a, const Sample *s, double d, int ground, double dt) {
    int i, b; double trim, gain, inst, steady, r = dt / 0.02;
    a->hist[a->hi++ & 31] = d; a->measuring = 0;
    if (!s->flying || ground || s->mph < 100 || s->q < 15 || fabs(s->aoa) > 25) { a->used = 1; a->meas_t = 0; return; }
    steady = fabs(d - a->hist[(a->hi + 32 - (int)(0.3 / dt > 31 ? 31 : 0.3 / dt)) & 31]);
    if (fabs(d) < 0.06 && steady < 0.05 && fabs(s->aoa) < 12) {            /* hands neutral: this is the trimmed angle of attack */
        if (a->qn <= 0) { a->an = s->aoa; a->qn = s->q; }
        a->an += (s->aoa - a->an) * 0.06 * r; a->qn += (s->q - a->qn) * 0.06 * r;
    }
    b = (int)(s->q / AUTH_QSTEP); if (b >= AUTH_NB) b = AUTH_NB - 1;
    /* v1.66: measure on a pull only. Dive flaps and trim changes make you hold the stick forward in level flight,
       and that used to read as "stick moved, nothing happened" - a false lock. A real lock is one you pull against. */
    if (!(a->qn > 0 && d >= 0.30 && steady < 0.12 && s->aoa < 12.5 && s->aoa > -9)) a->meas_t = 0;
    if (a->qn > 0 && d >= 0.30 && steady < 0.12 && s->aoa < 12.5 && s->aoa > -9) {
        trim = -2.0 + (a->an + 2.0) * a->qn / s->q;                         /* 1 G trim angle scales with 1/q */
        gain = (s->aoa - trim) / d;
        if (s->q > 40 && s->q < 140) {                                      /* slow-speed band: learn what full authority looks like */
            a->kref += (gain - a->kref) * (gain > a->kref ? 0.03 : 0.004) * r; a->kref = clamp(a->kref, 6, 28); a->kn++;
        }
        inst = clamp(gain / a->kref, 0, 1.15);
        /* v1.66: a stick that is producing G is not locked, whatever the angle sums say. 2.25 G reads as at least half
           authority, 3.5 G as full. A real lock is a hard pull that gives almost nothing (0.3 to 0.5 G in the P-38 dive). */
        { double gf = clamp((s->nz - 1.0) / 2.5, 0, 1); if (inst < gf) inst = gf;
          gf = clamp((s->aoa - 2.0) / 6.0, 0, 1); if (inst < gf) inst = gf; }   /* nor is a wing already at a high angle (slow, mushing) */
        a->a += (inst - a->a) * 0.08 * r; a->measuring = 1; a->meas_t += dt; a->idle_t = 0;
        if (a->meas_t < 0.5) return;                                         /* half a second of steady evidence before believing it */
        /* Lost authority at a speed where the controls worked fine earlier (or faster)? That is not a speed lock:
           the elevator itself has stopped answering - shot off, torn off, jammed. The stick goes dead, not stiff. */
        a->low = a->a < 0.38 ? a->low + dt : 0;
        if (a->a > 0.6 && a->tgood[b] < 100000) a->tgood[b]++;
        if (!a->dead && a->low > 1.2 && fabs(d) > 0.5 && s->mph > 150) { for (i = (b > 0 ? b - 1 : 0); i < AUTH_NB; i++) if (a->tgood[i] > 80) { a->dead = 1; break; } }
        if (a->dead && a->a > 0.6) a->dead = 0;
        if (a->dead) { a->used = 1; return; }
        a->tab[b] += (clamp(a->a, 0, 1) - a->tab[b]) * (a->tabn[b] ? 0.05 * r : 1.0); if (a->tabn[b] < 100000) a->tabn[b]++;
        a->used = clamp(a->a, 0, 1);
    } else if (a->dead) { a->used = 1;
    } else {                                                                /* no stick input: use what this speed taught us earlier */
        /* No pull to measure with. Hold the last reading for a second, then let go: the lock is only ever
           what the game shows while you are pulling, never a memory of an earlier dive. */
        a->idle_t += dt;
        if (a->idle_t > 1.0) { a->used += (1.0 - a->used) * dt / 1.5; a->a += (a->used - a->a) * 0.05 * r; }
    }
}

static void target(const Cfg *c, const Sample *s, const Ground *g, const Auth *au, int fresh, Feel *t) {
    memset(t, 0, sizeof *t);
    t->pitch = c->min_s; t->roll = c->min_s * c->roll_ratio; t->buf_hz = 11;
    if (!fresh || !s->ok || !s->flying) return;
    double load = fmin(s->q / c->q_ref, 1.0);
    double base = c->min_s + (1 - c->min_s) * load;
    double gfac = clamp(1 + c->g_gain * (fabs(s->nz) - 1.0), 0.6, 3.0);
    t->pitch = fmin(base * gfac, c->max_s);
    t->roll  = fmin(base * c->roll_ratio, c->max_s);
    t->damp  = c->damper * load;
    t->bob   = clamp(c->bob_gain * (s->nz - 1.0), -c->bob_max, c->bob_max);
    double stall = 0, mach = 0, rum = 0, m = 0, mk = 0;
    if (s->mph > 70 && !g->on && c->aoa_full > c->aoa_start)
        stall = c->buffet * clamp((fabs(s->aoa) - c->aoa_start) / (c->aoa_full - c->aoa_start), 0, 1);
    /* Controls locking up, read from the game (see Auth). lockk: 0 = normal, 1 = the game has all but frozen the elevator.
       - pitch stiffness follows the lost authority, then pitch damping ramps to the stop: set in concrete
       - if it is happening at high Mach (compressibility), the stick is dragged forward as the nose tucks,
         and the buffet deepens from a fast buzz to a slow pounding */
    {
        double heavy = clamp(1.0 - au->used, 0, 1), lockk = clamp((0.45 - au->used) / 0.33, 0, 1);
        double mf = clamp((s->mach - 0.55) / 0.10, 0, 1), k = lockk * c->lock;
        mk = lockk * mf;
        t->comp   = lockk;
        t->pitch  = t->pitch + (1.0 - t->pitch) * heavy * c->lock;
        t->damp_p = k;
        t->bob    = clamp(t->bob + 0.55 * k * mf, -1.0, 1.0);
        if (mk > 0) mach = fmin(0.25 + 0.75 * mk, 1.0) * fmin(c->buffet * 1.6, 0.9) * (au->measuring ? 1.0 : 0.35);   /* pounding is for fighting the lock */
        if (au->dead) { t->dead = 1; t->pitch *= 0.30; t->bob *= 0.25; }     /* elevator gone: almost nothing on the pitch axis */
    }
    if (g->on && s->mph > 3) rum = c->rumble * clamp(s->mph / 60.0, 0.15, 1.0);
    if (stall > m) { m = stall; t->buf_hz = 11; }
    if (mach  > m) { m = mach;  t->buf_hz = 26 - 13 * mk; }
    if (rum   > m) { m = rum;   t->buf_hz = 7 + s->mph / 7.0; }
    if (g->thump > 0.05 && 0.5 * g->thump > m) { m = 0.5 * g->thump; t->buf_hz = 16; }
    t->buf_mag = m;
    if (s->mph > 60 && !g->on)
        t->skid = clamp(c->skid_gain * s->ny, -c->skid_max, c->skid_max) * (c->skid_invert ? -1 : 1);
}

/* ------------------------------------------------------------ controls check (shared: reads the game's .jsm / .kmp map files)
   A .jsm is plain text: device name, a counts line, then one block per control: its name, (for an axis) a
   calibration line, then one binding line per stick mode (4 modes), each "GROUP,FUNCTION[,..]". Number lines are skipped. */
#define CK_MAXB 9000
typedef struct { char dev[64], ctl[40], fn[40]; int mode, vr; } CkBind;
typedef struct { CkBind b[CK_MAXB]; int n; } CkSet;
static char ck_att[32][128]; static int ck_natt;          /* names of the controllers plugged in right now (empty = unknown, take all) */
static char ck_skipped[24][64]; static int ck_nskip;
typedef struct { char dev[64]; int btn, held; } CkMove;      /* controls the user moved during the listen window */
static CkMove ck_mv[24]; static int ck_nmv;
static int ck_ieq(const char *a, const char *b) { for (; *a && *b; a++, b++) if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return 0; return !*a && !*b; }
static int ck_plugged(const char *dev) { int i; if (!ck_natt) return 1; for (i = 0; i < ck_natt; i++) if (ck_ieq(ck_att[i], dev)) return 1; return 0; }
static int ck_is_bind(const char *l) {
    static const char *g[] = { "NOTUSED,", "AXIS,", "GLOBAL,", "PLANE,", "VIEW,", "GUNNER,", "VEHICLE,", "CHUTE,", NULL }; int i;
    for (i = 0; g[i]; i++) if (!strncmp(l, g[i], strlen(g[i]))) return 1;
    return 0;
}
static void ck_trim(char *s) { size_t n = strlen(s); while (n && (s[n-1] == '\r' || s[n-1] == '\n' || s[n-1] == ' ')) s[--n] = 0; }
/* all[] gets every mode line (NOTUSED too) so two files can be compared control by control */
static int ck_load(const char *path, int vr, CkSet *used, CkSet *all) {
    FILE *f = fopen(path, "r"); char l[256], dev[64] = "", ctl[40] = ""; int ln = 0, mode = 0;
    if (!f) return 0;
    while (fgets(l, sizeof l, f)) {
        ck_trim(l); ln++;
        if (ln == 1) { int i; snprintf(dev, sizeof dev, "%.63s", l);
            if (ck_ieq(dev, "Mouse") || !ck_plugged(dev)) { for (i = 0; i < ck_nskip; i++) if (!strcmp(ck_skipped[i], dev)) break;
                if (i == ck_nskip && ck_nskip < 24 && !ck_ieq(dev, "Mouse")) strcpy(ck_skipped[ck_nskip++], dev);
                fclose(f); return 0; }
            continue; }
        if (!l[0] || isdigit((unsigned char)l[0]) || l[0] == '-') continue;
        if (!ck_is_bind(l)) { snprintf(ctl, sizeof ctl, "%.39s", l); mode = 0; continue; }
        mode++;
        { char *c1 = strchr(l, ','), fn[40]; CkSet *dst[2]; int k; char *c2;
          if (!c1) continue;
          snprintf(fn, sizeof fn, "%.39s", c1 + 1); c2 = strchr(fn, ','); if (c2) *c2 = 0;
          dst[0] = strncmp(l, "NOTUSED", 7) ? used : NULL; dst[1] = all;
          for (k = 0; k < 2; k++) if (dst[k] && dst[k]->n < CK_MAXB) { CkBind *b = &dst[k]->b[dst[k]->n++];
              strcpy(b->dev, dev); strcpy(b->ctl, ctl); strcpy(b->fn, fn); b->mode = mode; b->vr = vr; } }
    }
    fclose(f); return 1;
}
typedef struct { char fn[40], key[48]; } CkKey;
static int ck_keys(const char *path, CkKey *k, int n, int max) {
    FILE *f = fopen(path, "r"); char l[256];
    if (!f) return n;
    while (fgets(l, sizeof l, f) && n < max) { char *c; ck_trim(l); c = strchr(l, ','); if (!c) continue; *c = 0;
        snprintf(k[n].fn, sizeof k[n].fn, "%.39s", l); { char *p = c + 1, *o = k[n].key; for (; *p && o - k[n].key < 46; p++) { if (!strncmp(p, "KEY_", 4)) { p += 3; continue; } *o++ = (*p == ',') ? '+' : *p; } *o = 0; } n++; }
    fclose(f); return n;
}
static const char *ck_key(const CkKey *k, int n, const char *fn) { int i; for (i = 0; i < n; i++) if (!strcmp(k[i].fn, fn)) return k[i].key; return NULL; }
/* what a pilot wants under a finger; any one function in the list counts. '!' = flag loudly when missing */
static const struct { const char *label, *fns; } CK_NEED[] = {
    { "!Pitch axis", "PITCH" }, { "!Roll axis", "ROLL" }, { "!Rudder axis", "YAW" }, { "!Throttle", "THROTTLE_1 THROTTLE THROTTLE_2" },
    { "!Fire guns", "FIRE_ALL_GUNS FIRE_PRIMARY" }, { "!Fire bombs / rockets", "FIRE_SECONDARY" }, { "Pick bomb / rocket", "SELECT_SECONDARY" },
    { "!Flaps down", "LOWER_FLAP" }, { "!Flaps up", "RAISE_FLAP" }, { "!Dive brake / dive flaps", "TOGGLE_DIVE_BRAKE" },
    { "!Landing gear", "TOGGLE_GEAR RAISE_GEAR LOWER_GEAR" }, { "!Wheel brakes", "LEFT_BRAKE RIGHT_BRAKE WHEEL_BRAKE LEFT_WHEEL_BRAKE" },
    { "Elevator trim up", "TRIM_ELEV_UP" }, { "Elevator trim down", "TRIM_ELEV_DOWN" }, { "Combat trim on/off", "TOGGLE_COMBAT_TRIM" },
    { "WEP (war emergency power)", "KF_ENG_WEP" }, { "Prop RPM up", "INCREASE_RPM" }, { "Prop RPM down", "DECREASE_RPM" },
    { "Engine start", "TOGGLE_ENG START_ALL_ENGS" }, { "Bomb doors", "OPEN_BOMB_DOORS" }, { "Zoom", "TOGGLE_ZOOM" }, { "Check six", "CHECK_6" },
    { "Autopilot level", "AUTO_PILOT_LEVEL" }, { "Bail out", "BAIL_OUT" }, { NULL, NULL } };
/* files[] = full paths of every .jsm in the settings folder; base(path) decides VR_ or not */
static int ck_report(const char *dir, char files[][300], int nf, const char *out) {
    static CkSet used, all; static CkKey keys[400]; int nk = 0, i, j, k, miss = 0, kb = 0, drift = 0; char p[400]; FILE *o = fopen(out, "w");
    static const char *kmp[] = { "PLANE.kmp", "GLOBAL.kmp", "VIEW.kmp", NULL };
    if (!o) return -1;
    used.n = all.n = 0; ck_nskip = 0;
    for (i = 0; i < nf; i++) { const char *b = strrchr(files[i], '\\'), *b2 = strrchr(files[i], '/'); if (b2 > b) b = b2; b = b ? b + 1 : files[i];
        if (!strncmp(b, "VR_oculus", 9) || !strncmp(b, "VR_OCULUS", 9)) continue;
        ck_load(files[i], !strncmp(b, "VR_", 3) || !strncmp(b, "vr_", 3), &used, &all); }
    for (i = 0; kmp[i]; i++) { snprintf(p, sizeof p, "%s/%s", dir, kmp[i]); nk = ck_keys(p, keys, nk, 400); }
    fprintf(o, "AH-FFB controls check\r\nFolder: %s\r\n\r\n", dir);

    if (ck_nmv) { fprintf(o, "0. WHAT YOU JUST MOVED (in order)\r\n\r\n");
        for (i = 0; i < ck_nmv; i++) { char ctl[24]; const char *fn = "nothing mapped"; snprintf(ctl, sizeof ctl, "Button %d", ck_mv[i].btn);
            for (j = 0; j < used.n; j++) if (!used.b[j].vr && used.b[j].mode == 1 && ck_ieq(used.b[j].dev, ck_mv[i].dev) && !strcmp(used.b[j].ctl, ctl)) { fn = used.b[j].fn; break; }
            fprintf(o, "  %d. %s / %s  ->  %s%s\r\n", i + 1, ck_mv[i].dev, ctl, fn, ck_mv[i].held ? "   (was already held when the listening started)" : ""); }
        fprintf(o, "\r\n  A two-way switch shows as two buttons, one for each side. A lever shows one button per notch.\r\n\r\n"); }
    fprintf(o, "1. WHAT IS UNDER YOUR HANDS (monitor maps, stick mode 1)\r\n");
    { char last[64] = ""; for (i = 0; i < used.n; i++) { CkBind *b = &used.b[i]; if (b->vr || b->mode != 1) continue;
        if (strcmp(last, b->dev)) { strcpy(last, b->dev); fprintf(o, "\r\n  %s\r\n", b->dev); }
        fprintf(o, "    %-18s %s\r\n", b->ctl, b->fn); } }

    fprintf(o, "\r\n2. IMPORTANT THINGS - WHERE ARE THEY?\r\n\r\n");
    for (i = 0; CK_NEED[i].label; i++) { const char *lab = CK_NEED[i].label; int loud = lab[0] == '!', found = 0; char fns[120], *t, where[400] = "";
        if (loud) lab++;
        strcpy(fns, CK_NEED[i].fns);
        for (t = strtok(fns, " "); t; t = strtok(NULL, " ")) for (j = 0; j < used.n; j++) { CkBind *b = &used.b[j];
            if (!b->vr && b->mode == 1 && !strcmp(b->fn, t) && strlen(where) < 300) { char one[120]; snprintf(one, sizeof one, "%s%s / %s", found ? ";  " : "", b->dev, b->ctl); strcat(where, one); found++; } }
        if (found) { fprintf(o, "  ok        %-26s %s\r\n", lab, where); continue; }
        { const char *key = NULL; strcpy(fns, CK_NEED[i].fns); for (t = strtok(fns, " "); t && !key; t = strtok(NULL, " ")) key = ck_key(keys, nk, t);
          if (key) { fprintf(o, "  %s %-26s keyboard only: %s\r\n", loud ? "KEYBOARD " : "keyboard ", lab, key); kb += loud; }
          else     { fprintf(o, "  %s %-26s not mapped anywhere\r\n", loud ? "MISSING  " : "missing  ", lab); miss += loud; } }
    }

    fprintf(o, "\r\n3. THINGS TO KNOW\r\n\r\n");
    { int n = 0; char w[300] = ""; for (j = 0; j < used.n; j++) { CkBind *b = &used.b[j]; if (!b->vr && b->mode == 1 && !strcmp(b->fn, "TOGGLE_DIVE_BRAKE")) { if (n && strlen(w) < 200) strcat(w, " and "); if (strlen(w) < 200) { strcat(w, b->ctl); } n++; } }
      if (n > 1) fprintf(o, "  - Dive brake is a TOGGLE on %d controls (%s). Each press flips it, so if those are the two ends\r\n    of one lever, the lever position and the brake can get out of step. One push button is safer.\r\n", n, w); }
    for (i = 0; i < ck_nskip; i++) fprintf(o, "  - %s has a map file but is not plugged in. Ignored.\r\n", ck_skipped[i]);
    if (!ck_natt) fprintf(o, "  - Could not tell which controllers are plugged in, so every map file is listed.\r\n");
    fprintf(o, "\r\n4. MONITOR vs VR\r\n\r\n");
    for (i = 0; i < all.n; i++) { CkBind *a = &all.b[i]; char other[40] = ""; int m1 = 0, nd = 0; const char *v1 = "";
        if (a->vr || a->mode != 1) continue;
        for (j = 0; j < all.n; j++) { CkBind *m = &all.b[j]; if (m->vr || strcmp(m->dev, a->dev) || strcmp(m->ctl, a->ctl)) continue;
            for (k = 0; k < all.n; k++) { CkBind *v = &all.b[k]; if (v->vr && v->mode == m->mode && !strcmp(v->dev, m->dev) && !strcmp(v->ctl, m->ctl)) {
                if (strcmp(v->fn, m->fn)) { nd++; if (m->mode == 1) { m1 = 1; v1 = v->fn; } else { char t[8]; snprintf(t, sizeof t, " %d", m->mode); strcat(other, t); } }
                break; } } }
        if (!nd) continue;
        drift++;
        if (m1) fprintf(o, "  DIFFERENT  %s / %s: monitor %s, VR %s\r\n", a->dev, a->ctl, a->fn, v1);
        else    fprintf(o, "  different  %s / %s (%s): same in mode 1, not the same in stick mode%s\r\n", a->dev, a->ctl, a->fn, other); }
    { char seen[24][64]; int ns = 0; for (i = 0; i < all.n; i++) { CkBind *a = &all.b[i]; int has = 0, s; if (a->vr) continue;
        for (s = 0; s < ns; s++) if (!strcmp(seen[s], a->dev)) break;
        if (s < ns || ns >= 24) continue;
        strcpy(seen[ns++], a->dev);
        for (k = 0; k < all.n; k++) if (all.b[k].vr && !strcmp(all.b[k].dev, a->dev)) { has = 1; break; }
        { int u = 0; for (k = 0; k < used.n; k++) if (!used.b[k].vr && !strcmp(used.b[k].dev, a->dev)) { u = 1; break; } if (!u) continue; }
        if (!has) { fprintf(o, "  NO VR MAP for %s - press Copy controls to VR\r\n", a->dev); drift++; } } }
    if (!drift) fprintf(o, "  Same. Every VR map matches its monitor map.\r\n");
    else fprintf(o, "\r\n  Capital DIFFERENT = not the same in the mode you normally fly in. Small = only in stick modes 2 to 4.\r\n  To line them up: quit Aces High, then press Copy controls to VR.\r\n");

    fprintf(o, "\r\nSUMMARY: %d important thing%s not mapped at all, %d on the keyboard only, %d monitor/VR difference%s.\r\n", miss, miss == 1 ? "" : "s", kb, drift, drift == 1 ? "" : "s");
    fclose(o); return miss * 10000 + kb * 100 + (drift > 99 ? 99 : drift);
}

#ifdef _WIN32
#define DIRECTINPUT_VERSION 0x0800
#include <winsock2.h>
#include <windows.h>
#include <commctrl.h>
#include <shellapi.h>
#include <shlobj.h>
#include <dinput.h>
#include <stdarg.h>
#include <time.h>

/* ------------------------------------------------------------ shared state */
static CRITICAL_SECTION g_cs;
static HWND g_wnd, g_hid;   /* g_hid: hidden window owned by the worker thread, for DirectInput */
static volatile int g_run = 1, g_forces = 1, g_recal = 0, g_record = 1, g_trace = DEV_ON, g_mark = 0;
static volatile long g_trace_n = 0;
#define ID_MARKSTK 290                     /* command id: marker dropped from the stick button */
static volatile int g_mbtn = -1;           /* developer build: stick button that drops a marker (-1 = none) */
static volatile unsigned char g_btns[128]; /* last button states read from the stick */
static Cfg g_cfg;                    /* live settings (GUI writes, worker reads) */
static int g_port = 556, g_selftest = 1;
static struct {
    Sample s; Feel f; int fresh, stick, sock_ok, calibrating, cal_ok, ground, plane, new_plane;
    char stick_name[128], msg[160];
    double sortie_s, max_g, min_g, top_mph, max_aoa, heat; int in_sortie, flights, resting;
} g_st;
static char g_dir[MAX_PATH], g_ini[MAX_PATH], g_sec[32] = "ffb";
static FILE *g_log;

static void LOG(const char *fmt, ...) {
    if (!g_log) return;
    va_list a; va_start(a, fmt); vfprintf(g_log, fmt, a); va_end(a); fflush(g_log);
}
static void set_msg(const char *m) { EnterCriticalSection(&g_cs); strncpy(g_st.msg, m, sizeof g_st.msg - 1); LeaveCriticalSection(&g_cs); LOG("%s\n", m); }

/* ------------------------------------------------------------ settings */
static double ini_get(const char *k, double def) {
    char b[64]; GetPrivateProfileStringA(g_sec, k, "", b, sizeof b, g_ini);
    if (!b[0]) GetPrivateProfileStringA("ffb", k, "", b, sizeof b, g_ini);
    return b[0] ? atof(b) : def;
}
static void ini_put(const char *sec, const char *k, double v) { char b[32]; snprintf(b, sizeof b, "%.4g", v); WritePrivateProfileStringA(sec, k, b, g_ini); }
static int g_tier = 2;
static void cfg_load(Cfg *c) {
    cfg_defaults(c);
    g_tier = (int)clamp(ini_get("tier", 2), 0, 2);
    cfg_tier(c, g_tier);
    c->aoa_start = ini_get("aoa_start", c->aoa_start); c->aoa_full = ini_get("aoa_full", c->aoa_full);        /* per-plane physics stay in the ini */
    c->mach_start = ini_get("mach_start", c->mach_start); c->mach_full = ini_get("mach_full", c->mach_full);
    c->skid_invert = (int)ini_get("skid_invert", 0);
}
static void cfg_save(const Cfg *c) {
    ini_put(g_sec, "tier", g_tier); ini_put(g_sec, "aoa_start", c->aoa_start); ini_put(g_sec, "aoa_full", c->aoa_full);
    ini_put(g_sec, "mach_start", c->mach_start); ini_put(g_sec, "mach_full", c->mach_full);
}

/* ------------------------------------------------------------ DirectInput */
static LPDIRECTINPUT8A g_di; static LPDIRECTINPUTDEVICE8A g_dev; static GUID g_guid; static int g_found;
static BOOL CALLBACK enum_cb(LPCDIDEVICEINSTANCEA d, LPVOID ref) {
    char low[260]; size_t i; (void)ref;
    strncpy(low, d->tszProductName, 259); low[259] = 0;
    for (i = 0; low[i]; i++) low[i] = (char)tolower((unsigned char)low[i]);
    int moza = strstr(low, "moza") || strstr(low, "ab9");
    if (!g_found || moza) {
        g_guid = d->guidInstance; g_found = 1;
        EnterCriticalSection(&g_cs); strncpy(g_st.stick_name, d->tszProductName, sizeof g_st.stick_name - 1); LeaveCriticalSection(&g_cs);
        if (moza) return DIENUM_STOP;
    }
    return DIENUM_CONTINUE;
}
static DWORD g_axes[2] = { DIJOFS_X, DIJOFS_Y };
static LONG d00[2] = {0, 0}, dPitch[2] = {0, 1}, dRoll[2] = {1, 0};
static DICONDITION spr[2], dmp[2]; static DIPERIODIC per; static DICONSTANTFORCE cfK, cfG;
static DIEFFECT eS, eD, eB, eK, eG;
static LPDIRECTINPUTEFFECT fS, fD, fB, fK, fG;
static int sgnX = 1, sgnY = 1, pull = 1;

static void base_effect(DIEFFECT *e, LONG *dir, void *params, DWORD size) {
    memset(e, 0, sizeof *e);
    e->dwSize = sizeof *e; e->dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
    e->dwDuration = INFINITE; e->dwGain = DI_FFNOMINALMAX; e->dwTriggerButton = DIEB_NOTRIGGER;
    e->cAxes = 2; e->rgdwAxes = g_axes; e->rglDirection = dir;
    e->cbTypeSpecificParams = size; e->lpvTypeSpecificParams = params;
}
static LPDIRECTINPUTEFFECT make(const GUID *g, DIEFFECT *e, const char *name) {
    LPDIRECTINPUTEFFECT fx = NULL;
    HRESULT hr = IDirectInputDevice8_CreateEffect(g_dev, g, e, &fx, NULL);
    LOG("  [%s] create %s -> 0x%08lX\n", SUCCEEDED(hr) ? "ok" : "FAIL", name, (unsigned long)hr);
    if (FAILED(hr)) return NULL;
    IDirectInputEffect_Start(fx, 1, 0);
    return fx;
}
static int g_cal_done; static DWORD g_hr_tick; static HRESULT g_hr_last, g_read_hr;
static int upd(LPDIRECTINPUTEFFECT fx, DIEFFECT *e) {
    HRESULT hr;
    if (!fx) return 1;
    hr = IDirectInputEffect_SetParameters(fx, e, DIEP_TYPESPECIFICPARAMS);
    if (SUCCEEDED(hr)) return 1;
    if (hr != g_hr_last || GetTickCount() - g_hr_tick > 1000) { g_hr_last = hr; g_hr_tick = GetTickCount(); LOG("  stick update failed: 0x%08lX\n", (unsigned long)hr); }
    return 0;
}
/* the game grabs the stick when you enter the cockpit; take it back and reload every effect, quietly */
static int reacquire_all(void) {
    LPDIRECTINPUTEFFECT fx[5] = { fS, fD, fB, fK, fG }; DIEFFECT *e[5] = { &eS, &eD, &eB, &eK, &eG }; int i, ok = 1;
    HRESULT hr;
    IDirectInputDevice8_Unacquire(g_dev);
    hr = IDirectInputDevice8_Acquire(g_dev);
    if (FAILED(hr)) { LOG("  could not take the stick back: 0x%08lX\n", (unsigned long)hr); return 0; }
    IDirectInputDevice8_SendForceFeedbackCommand(g_dev, DISFFC_SETACTUATORSON);
    for (i = 0; i < 5; i++) if (fx[i]) {
        hr = IDirectInputEffect_SetParameters(fx[i], e[i], DIEP_AXES | DIEP_DIRECTION | DIEP_DURATION | DIEP_GAIN | DIEP_TYPESPECIFICPARAMS | DIEP_START);
        if (FAILED(hr)) hr = IDirectInputEffect_Start(fx[i], 1, 0);
        if (FAILED(hr)) { ok = 0; LOG("  effect %d would not restart: 0x%08lX\n", i, (unsigned long)hr); }
    }
    return ok;
}
/* watchdog: the game can wipe or stop our effects (at spawn, or when the headset goes back on) without any
   error coming back. Twice a second, ask the stick what is really playing and put back whatever is not. */
static DWORD g_ffs_last = 0xFFFFFFFF; static int g_wd_runs, g_wd_off;
static void watchdog(void) {
    LPDIRECTINPUTEFFECT fx[5] = { fS, fD, fB, fK, fG }; DIEFFECT *e[5] = { &eS, &eD, &eB, &eK, &eG };
    DWORD ffs = 0, st; int i, n = 0, failed = 0; HRESULT hr = 0; static int held;
    if (SUCCEEDED(IDirectInputDevice8_GetForceFeedbackState(g_dev, &ffs))) {
        if (ffs != g_ffs_last) { g_ffs_last = ffs; LOG("  stick motor state 0x%08lX:%s%s%s%s%s\n", (unsigned long)ffs, (ffs & DIGFFS_EMPTY) ? " NO-EFFECTS-LOADED" : "", (ffs & DIGFFS_STOPPED) ? " stopped" : "", (ffs & DIGFFS_PAUSED) ? " PAUSED" : "", (ffs & DIGFFS_ACTUATORSOFF) ? " MOTORS-OFF" : "", (ffs & DIGFFS_ACTUATORSON) ? " motors-on" : ""); }
        if (ffs & DIGFFS_ACTUATORSOFF) IDirectInputDevice8_SendForceFeedbackCommand(g_dev, DISFFC_SETACTUATORSON);
        if (ffs & DIGFFS_PAUSED) IDirectInputDevice8_SendForceFeedbackCommand(g_dev, DISFFC_CONTINUE);
    }
    if (g_wd_off) return;
    for (i = 0; i < 5; i++) if (fx[i]) {
        st = 0; hr = IDirectInputEffect_GetEffectStatus(fx[i], &st);
        if (SUCCEEDED(hr) && (st & DIEGES_PLAYING)) continue;
        hr = IDirectInputEffect_SetParameters(fx[i], e[i], DIEP_AXES | DIEP_DIRECTION | DIEP_DURATION | DIEP_GAIN | DIEP_TYPESPECIFICPARAMS | DIEP_START);
        if (FAILED(hr)) hr = IDirectInputEffect_Start(fx[i], 1, 0);
        if (FAILED(hr)) failed++;
        n++;
    }
    if (failed) {                                   /* somebody else holds the stick (the game does, in the tower): just wait */
        if (!held) { held = 1; LOG("  another program is holding the stick (0x%08lX) - waiting for it\n", (unsigned long)hr); }
        g_wd_runs = 0; return; }
    if (held) { held = 0; LOG("  stick is ours again\n"); }
    if (!n) { g_wd_runs = 0; return; }
    g_wd_runs++;
    if (g_wd_runs <= 3 || g_wd_runs % 20 == 0) LOG("  watchdog: %d effects were not playing - restarted (last result 0x%08lX)\n", n, (unsigned long)hr);
    if (g_wd_runs > 120) { g_wd_off = 1; LOG("  watchdog: this stick never reports effects as playing - status check off, timed restarts stay on\n"); }
}
static void stick_close(void) {
    LPDIRECTINPUTEFFECT *all[5] = { &fS, &fD, &fB, &fK, &fG }; int i;
    for (i = 0; i < 5; i++) if (*all[i]) { IDirectInputEffect_Stop(*all[i]); IDirectInputEffect_Release(*all[i]); *all[i] = NULL; }
    if (g_dev) { IDirectInputDevice8_Unacquire(g_dev); IDirectInputDevice8_Release(g_dev); g_dev = NULL; }
    EnterCriticalSection(&g_cs); g_st.stick = 0; LeaveCriticalSection(&g_cs);
}
static int stick_open(void) {
    int i; DIPROPDWORD pd;
    g_found = 0;
    IDirectInput8_EnumDevices(g_di, DI8DEVCLASS_GAMECTRL, enum_cb, NULL, DIEDFL_ATTACHEDONLY | DIEDFL_FORCEFEEDBACK);
    if (!g_found) return 0;
    if (FAILED(IDirectInput8_CreateDevice(g_di, &g_guid, &g_dev, NULL))) { g_dev = NULL; return 0; }
    IDirectInputDevice8_SetDataFormat(g_dev, &c_dfDIJoystick2);
    if (FAILED(IDirectInputDevice8_SetCooperativeLevel(g_dev, g_hid, DISCL_EXCLUSIVE | DISCL_BACKGROUND))) {
        set_msg("Stick is busy - turn OFF force feedback inside Aces High"); stick_close(); return 0; }
    pd.diph.dwSize = sizeof pd; pd.diph.dwHeaderSize = sizeof pd.diph; pd.diph.dwObj = 0; pd.diph.dwHow = DIPH_DEVICE;
    pd.dwData = DIPROPAUTOCENTER_OFF; IDirectInputDevice8_SetProperty(g_dev, DIPROP_AUTOCENTER, &pd.diph);
    pd.dwData = DI_FFNOMINALMAX;      IDirectInputDevice8_SetProperty(g_dev, DIPROP_FFGAIN, &pd.diph);
    if (FAILED(IDirectInputDevice8_Acquire(g_dev))) { set_msg("Stick is busy - turn OFF force feedback inside Aces High"); stick_close(); return 0; }
    IDirectInputDevice8_SendForceFeedbackCommand(g_dev, DISFFC_RESET);
    IDirectInputDevice8_SendForceFeedbackCommand(g_dev, DISFFC_SETACTUATORSON);
    memset(spr, 0, sizeof spr); memset(dmp, 0, sizeof dmp); memset(&per, 0, sizeof per); cfK.lMagnitude = cfG.lMagnitude = 0;
    for (i = 0; i < 2; i++) spr[i].dwPositiveSaturation = spr[i].dwNegativeSaturation = dmp[i].dwPositiveSaturation = dmp[i].dwNegativeSaturation = DI_FFNOMINALMAX;
    per.dwPeriod = 90000;
    base_effect(&eS, d00, spr, sizeof spr); base_effect(&eD, d00, dmp, sizeof dmp);
    base_effect(&eB, dPitch, &per, sizeof per); base_effect(&eK, dRoll, &cfK, sizeof cfK); base_effect(&eG, dPitch, &cfG, sizeof cfG);
    LOG("Stick: %s\n", g_st.stick_name);
    fS = make(&GUID_Spring, &eS, "spring");
    if (!fS) { set_msg("Stick refused the spring effect"); stick_close(); return 0; }
    fD = make(&GUID_Damper, &eD, "damper"); fB = make(&GUID_Sine, &eB, "buffet");
    fK = make(&GUID_ConstantForce, &eK, "skid"); fG = make(&GUID_ConstantForce, &eG, "G-force");
    EnterCriticalSection(&g_cs); g_st.stick = 1; LeaveCriticalSection(&g_cs);
    return 1;
}
/* returns 1 only when the position is a real reading; x,y are left alone when it is not */
static int read_pos(LONG *x, LONG *y) {
    DIJOYSTATE2 js; HRESULT hr; memset(&js, 0, sizeof js);
    IDirectInputDevice8_Poll(g_dev); hr = IDirectInputDevice8_GetDeviceState(g_dev, sizeof js, &js);
    if (FAILED(hr)) { IDirectInputDevice8_Acquire(g_dev); IDirectInputDevice8_Poll(g_dev); hr = IDirectInputDevice8_GetDeviceState(g_dev, sizeof js, &js); }
    g_read_hr = hr;
    if (FAILED(hr)) return 0;
    *x = js.lX; *y = js.lY; { int i; for (i = 0; i < 128; i++) g_btns[i] = js.rgbButtons[i]; } return 1;
}
static void set_spring(double k) { int i; for (i = 0; i < 2; i++) spr[i].lPositiveCoefficient = spr[i].lNegativeCoefficient = (LONG)(k * DI_FFNOMINALMAX); upd(fS, &eS); }
/* gentle startup: ease the stick to centre, stir it once in a slow circle, and learn from the
   circle which way a + push moves this stick. No bangs. */
static void calibrate(void) {
    LONG x0, y0, x, y; int ok = 0, i, N = 90; double cx = 0, cy = 0, travel = 0;
    EnterCriticalSection(&g_cs); g_st.calibrating = 1; LeaveCriticalSection(&g_cs);
    for (i = 1; i <= 30; i++) { set_spring(0.22 * i / 30.0); Sleep(25); }          /* soft ramp to centre */
    Sleep(500);
    x0 = y0 = x = y = 32767;
    if (!read_pos(&x0, &y0)) {
        LOG("Calibration stopped: cannot read the stick position (0x%08lX)\n", (unsigned long)g_read_hr);
        EnterCriticalSection(&g_cs); g_st.calibrating = 0; g_st.cal_ok = g_cal_done; LeaveCriticalSection(&g_cs);
        set_msg("Cannot read the stick - reconnecting..."); stick_close(); return; }
    for (i = 0; i <= N && g_run; i++) {
        double a = 2 * 3.14159265 * i / N, env = sin(3.14159265 * i / N);            /* fade in, fade out */
        double fx = 0.16 * env * cos(a), fy = 0.16 * env * sin(a);
        cfK.lMagnitude = (LONG)(fx * DI_FFNOMINALMAX); cfG.lMagnitude = (LONG)(fy * DI_FFNOMINALMAX);
        upd(fK, &eK); upd(fG, &eG); Sleep(20);
        read_pos(&x, &y);
        cx += fx * (x - x0); cy += fy * (y - y0); travel += abs(x - x0) + abs(y - y0);
    }
    cfK.lMagnitude = cfG.lMagnitude = 0; upd(fK, &eK); upd(fG, &eG);
    if (fabs(cy) > 2000 && fG) { sgnY = cy > 0 ? 1 : -1; ok |= 1; }
    if (fabs(cx) > 2000 && fK) { sgnX = cx > 0 ? 1 : -1; ok |= 2; }
    LOG("Calibration: rest X %ld Y %ld, circle score pitch %+.0f roll %+.0f, travel %.0f -> signs %+d %+d (%s)\n", (long)x0, (long)y0, cy, cx, travel / N, sgnY, sgnX, ok == 3 ? "ok" : "NOT SEEN");
    if (ok == 3) g_cal_done = 1;
    EnterCriticalSection(&g_cs); g_st.calibrating = 0; g_st.cal_ok = (ok == 3); LeaveCriticalSection(&g_cs);
    set_msg(ok == 3 ? "Ready" : "Stick did not move in the circle - press Recalibrate with HANDS OFF");
}

/* ------------------------------------------------------------ flight recorder */
static FILE *g_rec; static char g_rec_name[64]; static double g_rec_t0, g_rec_last; static time_t g_rec_wall;
static void rec_start(const Sample *s) {
    char p[MAX_PATH]; struct tm *tm;
    snprintf(p, sizeof p, "%sflights", g_dir); CreateDirectoryA(p, NULL);
    g_rec_wall = time(NULL); tm = localtime(&g_rec_wall);
    strftime(g_rec_name, sizeof g_rec_name, "flight_%Y%m%d_%H%M%S.csv", tm);
    snprintf(p, sizeof p, "%sflights\\%s", g_dir, g_rec_name);
    g_rec = fopen(p, "w"); g_rec_t0 = s->t; g_rec_last = -1;
    if (g_rec) fprintf(g_rec, "t_s,plane_id,mph,alt_ft,g,side_g,aoa_deg,mach,vs_fps,pitch_deg,bank_deg,heading_deg,on_ground,stick_weight,g_force,buffet,stick_pull,stick_roll,authority,locked,elevator_dead\n");
}
static void rec_row(const Sample *s, const Feel *f, int ground, double dpull, double droll, const Auth *au) {
    if (!g_rec || s->t - g_rec_last < 0.1) return;
    g_rec_last = s->t;
    fprintf(g_rec, "%.1f,%d,%.0f,%.0f,%.2f,%.2f,%.1f,%.3f,%.1f,%.1f,%.1f,%.1f,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n", s->t - g_rec_t0, s->id, s->mph, s->alt,
            s->nz, s->ny, s->aoa, s->mach, s->vs, s->pitch, s->bank, s->hdg, ground, f->pitch, f->bob, f->buf_mag, dpull, droll, au->used, f->comp, f->dead);
}
static void rec_stop(const Sample *last, const char *how) {
    char p[MAX_PATH], d[32]; FILE *lb; int isnew;
    if (!g_rec) return;
    fclose(g_rec); g_rec = NULL;
    snprintf(p, sizeof p, "%sflights\\logbook.csv", g_dir);
    isnew = GetFileAttributesA(p) == INVALID_FILE_ATTRIBUTES;
    if ((lb = fopen(p, "a"))) {
        if (isnew) fprintf(lb, "date,plane_id,minutes,top_mph,max_g,min_g,max_aoa,ended,file\n");
        strftime(d, sizeof d, "%Y-%m-%d %H:%M", localtime(&g_rec_wall));
        EnterCriticalSection(&g_cs);
        fprintf(lb, "%s,%d,%.1f,%.0f,%.1f,%.1f,%.1f,%s,%s\n", d, last->id, g_st.sortie_s / 60, g_st.top_mph, g_st.max_g, g_st.min_g, g_st.max_aoa, how, g_rec_name);
        g_st.flights++;
        LeaveCriticalSection(&g_cs);
        fclose(lb);
    }
    LOG("Sortie saved: %s (%s)\n", g_rec_name, how);
}

/* ------------------------------------------------------------ debug trace: every raw packet, untouched */
static FILE *g_tr; static int g_tr_mark;
static char g_tr_name[64], g_sf_name[64];   /* names of the trace and state files open right now */
static FILE *g_sf;   /* developer build: one row per tick of what the lock logic saw and decided, and what was sent to the stick */
static void trace_open(void) {
    char p[MAX_PATH], n[64]; time_t now = time(NULL);
    if (DEV_ON) {
        snprintf(p, sizeof p, "%sflights", g_dir); CreateDirectoryA(p, NULL);
        strftime(n, sizeof n, "state_%Y%m%d_%H%M%S.csv", localtime(&now));
        strcpy(g_sf_name, n);
        snprintf(p, sizeof p, "%sflights\\%s", g_dir, n);
        if ((g_sf = fopen(p, "w"))) {
            fprintf(g_sf, "# AH-FFB " AHFFB_BUILD "  developer capture. pc_ms matches the trace file started at the same second.\n");
            fprintf(g_sf, "pc_ms,mark,game_t,flying,ground,mph,alt_ft,mach,q,g,aoa,stick_x,stick_y,stick_read_ok,pull_dir,pull_decided,pull_evidence,stick_pull,"
                          "auth_used,auth_raw,measuring,meas_s,low_s,idle_s,kref,trim_aoa,trim_q,elevator_dead,lock,why,"
                          "tier,forces_on,motor_guard,motor_heat,out_spring_roll,out_spring_pitch,out_damp,out_damp_pitch,out_shake,out_shake_period_us,out_skid,out_gforce,buttons_hex\n");
        }
        LOG("State file started: %s\n", n);
    }
    snprintf(p, sizeof p, "%sflights", g_dir); CreateDirectoryA(p, NULL);
    strftime(n, sizeof n, "trace_%Y%m%d_%H%M%S.csv", localtime(&now));
    strcpy(g_tr_name, n);
    snprintf(p, sizeof p, "%sflights\\%s", g_dir, n);
    g_tr = fopen(p, "w"); g_trace_n = 0; g_tr_mark = g_mark;
    if (g_tr) fprintf(g_tr, "pc_ms,mark,stick_x,stick_y,weight,g_force,shake,skid,ground,f0,f1,f2,f3,f4,f5,f6,f7,f8,f9,f10,f11,f12,f13,f14,f15,f16,f17,f18,f19,f20\n");
    LOG("Trace started: %s\n", n);
}
static void trace_close(void) { if (g_sf) { fclose(g_sf); g_sf = NULL; g_sf_name[0] = 0; } if (g_tr) { g_tr_name[0] = 0; fclose(g_tr); g_tr = NULL; LOG("Trace stopped: %ld packets\n", g_trace_n); } }
/* why the authority figure is what it is, in the same order auth_update decides it */
static const char *auth_why(const Auth *a, const Sample *s, int ground, int have_stick) {
    if (!have_stick) return "no-stick-reading";
    if (!s->flying) return "not-flying";
    if (ground) return "on-ground";
    if (s->mph < 100 || s->q < 15) return "too-slow-to-judge";
    if (fabs(s->aoa) > 25) return "aoa-out-of-range";
    if (a->measuring) return a->meas_t < 0.5 ? "pulling-waiting-half-second" : a->dead ? "pulling-elevator-dead" : "pulling-measured";
    if (a->dead) return "elevator-dead";
    if (a->qn <= 0) return "no-trim-reading-yet";
    return a->idle_t > 1.0 ? "no-pull-letting-go" : "no-pull-holding-last";
}
static void trace_line(const char *line, int len, LONG x, LONG y, const Feel *f, int ground) {
    if (!g_tr || len < 10) return;
    fprintf(g_tr, "%lu,%d,%ld,%ld,%.3f,%.3f,%.3f,%.3f,%d,%.*s\n", (unsigned long)GetTickCount(), g_tr_mark, (long)x, (long)y, f->pitch, f->bob, f->buf_mag, f->skid, ground, len, line);
    g_trace_n++;
}

/* ------------------------------------------------------------ developer build: send finished sorties to GitHub
   Uses the Git already installed and signed in on this PC, so the app stores no credential and opens no
   network connection of its own. Nothing here exists in a release build. It runs on its own thread and never
   touches a force. The flights folder becomes a Git folder pointing at the repository named in ah_ffb.ini:
       [upload]
       repo=https://github.com/<owner>/<private repository>.git
   Without that line (and without an existing flights\.git) the uploader stays off. */
#ifdef AHFFB_DEV
static HANDLE g_up_ev;
static void up_request(void) { if (g_up_ev) SetEvent(g_up_ev); }
/* run "git <args>" in the flights folder, hidden, output appended to upload.log. Returns its exit code,
   -1 if Git could not be started, -2 if it ran past the time limit and was stopped. */
static int up_run(const char *args, DWORD limit_ms) {
    char cmd[1200], dir[MAX_PATH], lg[MAX_PATH]; STARTUPINFOA si; PROCESS_INFORMATION pi; SECURITY_ATTRIBUTES sa; HANDLE out; DWORD code = 0, w;
    snprintf(cmd, sizeof cmd, "git %s", args); snprintf(dir, sizeof dir, "%sflights", g_dir); snprintf(lg, sizeof lg, "%supload.log", g_dir);
    memset(&sa, 0, sizeof sa); sa.nLength = sizeof sa; sa.bInheritHandle = TRUE;
    out = CreateFileA(lg, FILE_APPEND_DATA, FILE_SHARE_READ | FILE_SHARE_WRITE, &sa, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if (out != INVALID_HANDLE_VALUE) { char h[1300]; DWORD n; snprintf(h, sizeof h, "\r\n> %s\r\n", cmd); WriteFile(out, h, (DWORD)strlen(h), &n, NULL); }
    memset(&si, 0, sizeof si); si.cb = sizeof si; si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = si.hStdError = out != INVALID_HANDLE_VALUE ? out : NULL; si.hStdInput = NULL;
    if (!CreateProcessA(NULL, cmd, NULL, NULL, TRUE, CREATE_NO_WINDOW, NULL, dir, &si, &pi)) { if (out != INVALID_HANDLE_VALUE) CloseHandle(out); return -1; }
    w = WaitForSingleObject(pi.hProcess, limit_ms);
    if (w != WAIT_OBJECT_0) { TerminateProcess(pi.hProcess, 1); code = (DWORD)-2; } else GetExitCodeProcess(pi.hProcess, &code);
    CloseHandle(pi.hThread); CloseHandle(pi.hProcess); if (out != INVALID_HANDLE_VALUE) CloseHandle(out);
    return (int)code;
}
static DWORD WINAPI up_thread(LPVOID arg) {
    char fl[MAX_PATH], p[MAX_PATH], q[MAX_PATH], url[300], cmd[900]; int told = 0, rc; (void)arg;
    snprintf(fl, sizeof fl, "%sflights", g_dir);
    SetEnvironmentVariableA("GIT_TERMINAL_PROMPT", "0");            /* never sit waiting for a typed password */
    for (;;) {
        WaitForSingleObject(g_up_ev, INFINITE);
        if (!g_run) break;
        Sleep(1500);                                                 /* let the worker finish closing the sortie's files */
        CreateDirectoryA(fl, NULL);
        snprintf(p, sizeof p, "%s\\.git", fl);
        if (GetFileAttributesA(p) == INVALID_FILE_ATTRIBUTES) {      /* flights is not a Git folder yet: set it up from the ini, once */
            GetPrivateProfileStringA("upload", "repo", "", url, sizeof url, g_ini);
            if (!url[0] || strchr(url, '"')) { if (!told) { told = 1; LOG("Upload: off (no [upload] repo= line in ah_ffb.ini)\n"); } continue; }
            if ((rc = up_run("init", 60000)) != 0) { LOG("Upload: could not start Git (%d). Is Git installed?\n", rc); continue; }
            up_run("symbolic-ref HEAD refs/heads/main", 60000);
            snprintf(cmd, sizeof cmd, "remote add origin \"%s\"", url); up_run(cmd, 60000);
            LOG("Upload: flights folder linked to %s\n", url);
        }
        /* leave out the files still being written, and anything too big for GitHub (100 MB limit per file) */
        { WIN32_FIND_DATAA fd; HANDLE h; FILE *ex; char a[64], b[64], c[64];
          EnterCriticalSection(&g_cs); strcpy(a, g_tr_name); strcpy(b, g_sf_name); strcpy(c, g_rec ? g_rec_name : ""); LeaveCriticalSection(&g_cs);
          snprintf(p, sizeof p, "%s\\.git\\info", fl); CreateDirectoryA(p, NULL);
          snprintf(p, sizeof p, "%s\\.git\\info\\exclude", fl);
          if ((ex = fopen(p, "w"))) {
              if (a[0]) fprintf(ex, "/%s\n", a);
              if (b[0]) fprintf(ex, "/%s\n", b);
              if (c[0]) fprintf(ex, "/%s\n", c);
              snprintf(q, sizeof q, "%s\\*", fl);
              if ((h = FindFirstFileA(q, &fd)) != INVALID_HANDLE_VALUE) {
                  do { if (!(fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) && (fd.nFileSizeHigh || fd.nFileSizeLow > 95u * 1024u * 1024u)) { fprintf(ex, "/%s\n", fd.cFileName); LOG("Upload: %s is over 95 MB and is left out\n", fd.cFileName); } } while (FindNextFileA(h, &fd));
                  FindClose(h); }
              fclose(ex); } }
        snprintf(p, sizeof p, "%sah_ffb.log", g_dir); snprintf(q, sizeof q, "%s\\ah_ffb.log", fl); CopyFileA(p, q, FALSE);
        if ((rc = up_run("add -A", 300000)) != 0) { LOG("Upload: failed at add (%d), see upload.log\n", rc); continue; }
        if (up_run("diff --cached --quiet", 60000) != 0) {           /* something new to send */
            rc = up_run("-c user.name=\"AH-FFB developer build\" -c user.email=ah-ffb@users.noreply.github.com commit -q -m \"Sorties from " AHFFB_BUILD "\"", 120000);
            if (rc != 0) { LOG("Upload: failed at commit (%d), see upload.log\n", rc); continue; }
        }
        /* if the repository already holds something (a README, or sorties sent from another PC), put ours on top of it */
        if (up_run("-c user.name=\"AH-FFB developer build\" -c user.email=ah-ffb@users.noreply.github.com pull -q --rebase origin main", 10 * 60000) != 0) up_run("rebase --abort", 60000);
        rc = up_run("push -u origin HEAD", 30 * 60000);
        if (rc == 0) LOG("Upload: sent to GitHub\n"); else LOG("Upload: push failed (%d), will try again after the next sortie. See upload.log\n", rc);
    }
    return 0;
}
#else
static void up_request(void) { }
#endif

/* ------------------------------------------------------------ worker */
static DWORD WINAPI worker(LPVOID arg) {
    SOCKET sk; struct sockaddr_in a; u_long nb = 1; WSADATA w; char buf[4096];
    Sample cur, prev; Feel t, f; Ground gr; Auth au; PullLearn pl; Cfg c; double dstick = 0; DWORD last_data = 0, last_try = 0, last_log = 0; int was_flying = 0;
    double heat = 0, guard = 1.0; int resting = 0;
    LONG lastv[8] = {0}, outv[8] = {0}, sx = 32767, sy = 32767; int fails = 0, rd_ok = 1, rd_bad = 0, kicks = 0, was_fl2 = 0; DWORD kick = 0, last_wd = 0; WNDCLASSA hc; (void)arg;
    memset(&hc, 0, sizeof hc); hc.lpfnWndProc = DefWindowProcA; hc.hInstance = GetModuleHandleA(NULL); hc.lpszClassName = "ahffb15w";
    RegisterClassA(&hc); g_hid = CreateWindowA("ahffb15w", "", WS_OVERLAPPED, 0, 0, 10, 10, NULL, NULL, hc.hInstance, NULL);
    memset(&cur, 0, sizeof cur); memset(&prev, 0, sizeof prev); memset(&f, 0, sizeof f); memset(&gr, 0, sizeof gr); f.buf_hz = 11; auth_reset(&au); memset(&pl, 0, sizeof pl); pl.pull = 1;
    WSAStartup(MAKEWORD(2,2), &w);
    sk = socket(AF_INET, SOCK_DGRAM, 0); memset(&a, 0, sizeof a);
    a.sin_family = AF_INET; a.sin_port = htons((u_short)g_port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(sk, (struct sockaddr*)&a, sizeof a) != 0) set_msg("Port is busy - close the other AH-FFB or the capture script, then restart");
    else { EnterCriticalSection(&g_cs); g_st.sock_ok = 1; LeaveCriticalSection(&g_cs); }
    ioctlsocket(sk, FIONBIO, &nb);

    while (g_run) {
        int n, fresh, plane_changed = 0, fresh0 = last_data && GetTickCount() - last_data < 1000;
        if (!g_dev && GetTickCount() - last_try > 2500) {
            last_try = GetTickCount();
            if (stick_open()) { if (g_cal_done) { set_msg("Ready"); memset(lastv, 0x7f, sizeof lastv); EnterCriticalSection(&g_cs); g_st.cal_ok = 1; LeaveCriticalSection(&g_cs); } else g_recal = 1; } else if (!g_found) set_msg("No force feedback stick found - MOZA Cockpit must be on DirectInput");
        }
        if (g_dev && g_recal) { g_recal = 0; calibrate(); memset(lastv, 0x7f, sizeof lastv); }

        if (g_trace && !g_tr) trace_open();
        if (!g_trace && g_tr) trace_close();
        if (g_dev && !(fresh0 && cur.flying)) rd_ok = read_pos(&sx, &sy);
        if (g_tr && g_tr_mark != g_mark) { g_tr_mark = g_mark; fflush(g_tr); }
        while ((n = recv(sk, buf, sizeof buf - 1, 0)) > 0) {
            char *line = buf, *nl; Sample p;
            buf[n] = 0;
            if (g_tr) { char *q = buf, *e; while (*q) { e = strchr(q, '\n'); int len = e ? (int)(e - q) : (int)strlen(q); if (len && q[len-1] == '\r') len--; trace_line(q, len, sx, sy, &f, gr.on); if (!e) break; q = e + 1; } }
            while ((nl = strchr(line, '\n')) && nl[1]) line = nl + 1;
            p = parse_line(line);
            if (p.ok) { cur = p; last_data = GetTickCount(); ground_update(&gr, &cur); }
        }
        fresh = last_data && GetTickCount() - last_data < 1000;

        /* plane profile: switch settings section when the ID changes */
        EnterCriticalSection(&g_cs);
        if (fresh && cur.id && cur.id != g_st.plane) {
            char b[8];
            g_st.plane = cur.id; snprintf(g_sec, sizeof g_sec, "plane_%d", cur.id);
            GetPrivateProfileStringA(g_sec, "tier", "", b, sizeof b, g_ini);
            if (!b[0]) cfg_save(&g_cfg); else cfg_load(&g_cfg);
            g_st.new_plane = 1; plane_changed = 1;
        }
        c = g_cfg;
        LeaveCriticalSection(&g_cs);
        if (plane_changed) LOG("Plane ID %d -> profile [%s]\n", cur.id, g_sec);

        if (g_dev && fresh && cur.flying) { LONG px = sx, py = sy; rd_ok = read_pos(&px, &py); sx = px; sy = py; }
        if (g_dev) {                                  /* never fly on a dead reading */
            if (!rd_ok && !rd_bad) LOG("  stick position unreadable: 0x%08lX\n", (unsigned long)g_read_hr);
            if (rd_ok && rd_bad) LOG("  stick position back after %d ms\n", rd_bad * 20);
            rd_bad = rd_ok ? 0 : rd_bad + 1;
            if (rd_bad > 50) { rd_bad = 0; set_msg("Lost the stick - reconnecting..."); stick_close(); last_try = GetTickCount() - 1500; }
        } else rd_bad = 0;
        if (g_dev && rd_ok && fresh && cur.flying) { LONG py = sy;
            if (!pl.decided) { pull_update(&pl, &cur, ((double)py - 32767.0) / 32767.0, gr.on, 0.02); if (pl.decided) { pull = pl.pull; LOG("Pull direction confirmed: pitch axis value goes %s when you pull\n", pull > 0 ? "up" : "down"); } }
            dstick = pull * ((double)py - 32767.0) / 32767.0; }
        if (fresh && g_dev && rd_ok) auth_update(&au, &cur, dstick, gr.on, 0.02);
        if (!fresh || !cur.flying || !g_dev || !rd_ok) { auth_reset(&au); if (!g_dev || !rd_ok) dstick = 0; }
        target(&c, &cur, &gr, &au, fresh, &t);
        f.pitch += (t.pitch - f.pitch) * c.smooth; f.roll += (t.roll - f.roll) * c.smooth;
        f.damp  += (t.damp - f.damp) * c.smooth;   f.skid += (t.skid - f.skid) * c.smooth;
        f.bob   += (t.bob - f.bob) * 0.25;         f.buf_mag += (t.buf_mag - f.buf_mag) * 0.35;
        f.damp_p += (t.damp_p - f.damp_p) * 0.2;   f.comp = t.comp; f.dead = t.dead;
        if (t.buf_mag > 0) f.buf_hz = t.buf_hz;

        if (g_dev) {
            double m = g_forces ? c.master : 0, load; LONG v[8]; int ok = 1;
            /* motor care: heat goes with force squared. Track a 40-second running load; if the motors have been
               near flat out for a long stretch, ease to 65% until they have had a breather. */
            load = clamp(fabs(f.bob) + 0.45 * f.pitch + 0.5 * f.buf_mag, 0, 1) * m;
            heat += (load * load - heat) * 0.02 / 40.0;
            if (!resting && heat > 0.62) { resting = 1; LOG("Motor rest: sustained load, easing to 65%%\n"); }
            if (resting && heat < 0.40) { resting = 0; LOG("Motor rest over\n"); }
            guard += ((resting ? 0.65 : 1.0) - guard) * 0.02;
            m *= guard;
            v[0] = (LONG)(m * f.roll * DI_FFNOMINALMAX); v[1] = (LONG)(m * f.pitch * DI_FFNOMINALMAX);
            v[2] = (LONG)(m * f.damp * DI_FFNOMINALMAX); v[7] = (LONG)(m * fmax(f.damp, f.damp_p) * DI_FFNOMINALMAX);
            v[3] = (LONG)(m * f.buf_mag * DI_FFNOMINALMAX); v[4] = (LONG)(1000000.0 / f.buf_hz);
            v[5] = (LONG)(-sgnX * m * f.skid * DI_FFNOMINALMAX);
            v[6] = (LONG)(-pull * sgnY * m * f.bob * DI_FFNOMINALMAX);
            if (v[0] != lastv[0] || v[1] != lastv[1]) { spr[0].lPositiveCoefficient = spr[0].lNegativeCoefficient = v[0]; spr[1].lPositiveCoefficient = spr[1].lNegativeCoefficient = v[1]; ok &= upd(fS, &eS); }
            if (v[2] != lastv[2] || v[7] != lastv[7]) { dmp[0].lPositiveCoefficient = dmp[0].lNegativeCoefficient = v[2]; dmp[1].lPositiveCoefficient = dmp[1].lNegativeCoefficient = v[7]; ok &= upd(fD, &eD); }
            if (v[3] != lastv[3] || (v[3] && v[4] != lastv[4])) { per.dwMagnitude = (DWORD)v[3]; per.dwPeriod = (DWORD)v[4]; ok &= upd(fB, &eB); }
            if (v[5] != lastv[5]) { cfK.lMagnitude = v[5]; ok &= upd(fK, &eK); }
            if (v[6] != lastv[6]) { cfG.lMagnitude = v[6]; ok &= upd(fG, &eG); }
            memcpy(lastv, v, sizeof lastv); memcpy(outv, v, sizeof outv);
            if (!ok) { if (reacquire_all()) { ok = 1; LOG("  stick taken back from the game\n"); } memset(lastv, 0x7f, sizeof lastv); kick = GetTickCount(); kicks = 0; }
            if (fresh && cur.flying && !was_fl2) { kick = GetTickCount(); kicks = 0; }      /* just entered the cockpit */
            was_fl2 = fresh && cur.flying;
            if (kick && kicks < 3 && GetTickCount() - kick > (DWORD)(kicks == 0 ? 700 : kicks == 1 ? 2000 : 5000)) {
                int r = reacquire_all(); kicks++; memset(lastv, 0x7f, sizeof lastv);
                LOG("  effects reloaded (%d of 3): %s\n", kicks, r ? "ok" : "FAILED"); if (kicks == 3) kick = 0; }
            if (GetTickCount() - last_wd > 500) { last_wd = GetTickCount(); watchdog(); }
            fails = ok ? 0 : fails + 1;
            if (fails > 15) { fails = 0; set_msg("Lost the stick - reconnecting..."); stick_close(); last_try = GetTickCount(); }
        }

        if (DEV_ON) { static int mprev; int dn = g_dev && rd_ok && g_mbtn >= 0 && g_mbtn < 128 && (g_btns[g_mbtn] & 0x80);
            if (dn && !mprev) PostMessageA(g_wnd, WM_COMMAND, ID_MARKSTK, 0);
            mprev = dn; }
        if (g_sf && fresh)
            fprintf(g_sf, "%lu,%d,%.2f,%d,%d,%.1f,%.0f,%.3f,%.1f,%.2f,%.2f,%ld,%ld,%d,%d,%d,%.2f,%.3f,%.3f,%.3f,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%d,%.3f,%s,%d,%d,%.2f,%.3f,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%08lx\n",
                (unsigned long)GetTickCount(), g_mark, cur.t, cur.flying, gr.on, cur.mph, cur.alt, cur.mach, cur.q, cur.nz, cur.aoa, (long)sx, (long)sy, g_dev ? rd_ok : -1,
                pull, pl.decided, pl.ev, dstick, au.used, au.a, au.measuring, au.meas_t, au.low, au.idle_t, au.kref, au.an, au.qn, au.dead, t.comp,
                auth_why(&au, &cur, gr.on, g_dev && rd_ok), g_tier, (int)g_forces, guard, heat,
                (long)outv[0], (long)outv[1], (long)outv[2], (long)outv[7], (long)outv[3], (long)outv[4], (long)outv[5], (long)outv[6],
                (unsigned long)({ unsigned long m_ = 0; int i_; for (i_ = 0; i_ < 32; i_++) if (g_btns[i_] & 0x80) m_ |= 1ul << i_; m_; }));

        /* sortie tracking + recorder */
        {
            int flying = fresh && cur.flying, start = 0; const char *how = NULL;
            EnterCriticalSection(&g_cs);
            if (flying && !g_st.in_sortie && cur.mph > 40) { g_st.in_sortie = 1; g_st.sortie_s = 0; g_st.max_g = g_st.min_g = 1; g_st.top_mph = g_st.max_aoa = 0; start = 1; }
            if (g_st.in_sortie && flying) {
                g_st.sortie_s += 0.02;
                if (cur.nz > g_st.max_g && cur.nz < 12) g_st.max_g = cur.nz;
                if (cur.nz < g_st.min_g) g_st.min_g = cur.nz;
                if (cur.mph > g_st.top_mph) g_st.top_mph = cur.mph;
                if (cur.aoa > g_st.max_aoa && cur.mph > 70 && cur.aoa < 30) g_st.max_aoa = cur.aoa;
            }
            if (g_st.in_sortie && !flying) { g_st.in_sortie = 0; how = prev.nz > 8 || fabs(prev.vs) > 30 ? "hard impact" : (gr.on || prev.mph < 60 ? "landed or stopped" : "left flight"); }
            g_st.s = cur; g_st.f = f; g_st.fresh = fresh; g_st.ground = gr.on; g_st.heat = heat; g_st.resting = resting;
            LeaveCriticalSection(&g_cs);
            if (start && g_record) rec_start(&cur);
            if (flying && g_rec) rec_row(&cur, &f, gr.on, dstick, ((double)sx - 32767.0) / 32767.0, &au);
            if (how) { rec_stop(&prev, how); if (DEV_ON) { EnterCriticalSection(&g_cs); trace_close(); LeaveCriticalSection(&g_cs); up_request(); } }
            if (flying) prev = cur;
            was_flying = flying; (void)was_flying;
        }
        if (fresh && cur.flying && GetTickCount() - last_log > 1000) {
            last_log = GetTickCount();
            if (g_sf) { fflush(g_sf); if (g_tr) fflush(g_tr); }
            LOG("  id %d %3.0f mph %5.0f ft %+4.1f G AoA %+5.1f M %.2f stick %+.2f auth %3.0f%%%s %s| weight %3.0f%% G-force %+3.0f%% roll %3.0f%% damp %2.0f%% shake %2.0f%% skid %+3.0f%%\n",
                cur.id, cur.mph, cur.alt, cur.nz, cur.aoa, cur.mach, dstick, au.used * 100, au.measuring ? "*" : " ", au.dead ? "DEAD-ELEVATOR " : gr.on ? "GND " : "", f.pitch*100, f.bob*100, f.roll*100, f.damp*100, f.buf_mag*100, f.skid*100);
        }
        { MSG m; while (PeekMessageA(&m, NULL, 0, 0, PM_REMOVE)) DispatchMessageA(&m); }
        Sleep(20);
    }
    if (g_rec) rec_stop(&prev, "program closed");
    trace_close();
    stick_close(); closesocket(sk); WSACleanup();
    return 0;
}

/* ------------------------------------------------------------ GUI */
#define W_CLIENT 640
#define H_CLIENT 690
#define C_BG    RGB(18,22,28)
#define C_PANEL RGB(27,34,43)
#define C_LINE  RGB(48,58,72)
#define C_TEXT  RGB(230,234,240)
#define C_DIM   RGB(135,147,163)
#define C_AMBER RGB(245,185,60)
#define C_GREEN RGB(90,210,120)
#define C_RED   RGB(240,95,85)
#define C_BLUE  RGB(110,170,240)
enum { ID_T0 = 100, ID_HOTTIER = 3, ID_ONOFF = 200, ID_RECAL, ID_FOLDER, ID_TOP, ID_REC, ID_TRACE, ID_MARK, ID_VRCOPY, ID_CKCTL, ID_TIMER = 1, ID_HOTKEY = 1, ID_HOTMARK = 2 };
static HWND g_tb[3], g_btn_onoff, g_chk_top, g_chk_rec, g_chk_trace;
static HFONT fSm, fMd, fLg, fXl; static HBRUSH brBg;
static const char *TIER_DESC[3] = {
    "Gentle  -  light hands, soft shake. Long sessions, or a rig that slides around.",
    "Smooth  -  clear weight and G, nothing violent. A good everyday setting.",
    "Full  -  everything the stick has. The G-force reaches the motors' limit at about 4 G." };
static void set_tier(int t) {
    int i; t = t < 0 ? 0 : t > 2 ? 2 : t;
    EnterCriticalSection(&g_cs); g_tier = t; cfg_tier(&g_cfg, t); cfg_save(&g_cfg); LeaveCriticalSection(&g_cs);
    for (i = 0; i < 3; i++) SendMessageA(g_tb[i], BM_SETCHECK, i == t ? BST_CHECKED : BST_UNCHECKED, 0);
    LOG("Feel: %s\n", TIER_NAME[t]);
}
static void tiers_sync(void) { int i; for (i = 0; i < 3; i++) SendMessageA(g_tb[i], BM_SETCHECK, i == g_tier ? BST_CHECKED : BST_UNCHECKED, 0); }

/* ------------------------------------------------------------ copy monitor control maps onto the VR ones */
static int has_jsm(const char *dir) { char p[MAX_PATH]; WIN32_FIND_DATAA fd; HANDLE h; snprintf(p, sizeof p, "%s\\*.jsm", dir); h = FindFirstFileA(p, &fd); if (h == INVALID_HANDLE_VALUE) return 0; FindClose(h); return 1; }
static int find_ah_settings(HWND owner, char *out) {
    static const char *tail = "\\steamapps\\common\\Aces High III\\settings";
    char c[MAX_PATH], steam[MAX_PATH] = ""; DWORD n = sizeof steam; char d; BROWSEINFOA bi; LPITEMIDLIST id;
    GetPrivateProfileStringA("app", "ah_settings", "", c, sizeof c, g_ini);
    if (c[0] && has_jsm(c)) { strcpy(out, c); return 1; }
    if (RegGetValueA(HKEY_CURRENT_USER, "Software\\Valve\\Steam", "SteamPath", RRF_RT_REG_SZ, NULL, steam, &n) == ERROR_SUCCESS) {
        snprintf(c, sizeof c, "%s%s", steam, tail); if (has_jsm(c)) { strcpy(out, c); return 1; } }
    snprintf(c, sizeof c, "C:\\Program Files (x86)\\Steam%s", tail); if (has_jsm(c)) { strcpy(out, c); return 1; }
    for (d = 'C'; d <= 'H'; d++) {
        snprintf(c, sizeof c, "%c:\\SteamLibrary%s", d, tail); if (has_jsm(c)) { strcpy(out, c); return 1; }
        snprintf(c, sizeof c, "%c:\\Steam%s", d, tail);        if (has_jsm(c)) { strcpy(out, c); return 1; }
        snprintf(c, sizeof c, "%c:\\Hitech Creations\\Aces High III\\settings", d); if (has_jsm(c)) { strcpy(out, c); return 1; }
    }
    memset(&bi, 0, sizeof bi); bi.hwndOwner = owner; bi.lpszTitle = "Pick the Aces High III \"settings\" folder (the one with the .jsm files)"; bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;
    id = SHBrowseForFolderA(&bi);
    if (!id || !SHGetPathFromIDListA(id, c) || !has_jsm(c)) { MessageBoxA(owner, "No controller maps (.jsm files) in that folder.", "AH-FFB", MB_ICONWARNING); return 0; }
    strcpy(out, c); return 1;
}
static void copy_controls_to_vr(HWND h) {
    char dir[MAX_PATH], bk[MAX_PATH], pat[MAX_PATH], src[MAX_PATH], dst[MAX_PATH], msg[4096], line[400]; int ok = 0, bad = 0; size_t used;
    WIN32_FIND_DATAA fd; HANDLE fh; SYSTEMTIME t; WIN32_FILE_ATTRIBUTE_DATA a1, a2;
    if (FindWindowA(NULL, "Aces High III") || FindWindowA("AcesHigh", NULL)) { MessageBoxA(h, "Aces High looks like it is still running.\nQuit the game first, then press this again.", "AH-FFB", MB_ICONWARNING); return; }
    if (!find_ah_settings(h, dir)) return;
    snprintf(msg, sizeof msg, "Copy your monitor control maps onto the VR ones?\n\nFolder:\n%s\n\nYour current VR maps are backed up first.\nMake sure Aces High is closed.", dir);
    if (MessageBoxA(h, msg, "AH-FFB  -  controls to VR", MB_ICONQUESTION | MB_OKCANCEL) != IDOK) return;
    WritePrivateProfileStringA("app", "ah_settings", dir, g_ini);
    GetLocalTime(&t); snprintf(bk, sizeof bk, "%s\\_vr_backup_%04d%02d%02d_%02d%02d%02d", dir, t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond);
    if (!CreateDirectoryA(bk, NULL)) { snprintf(msg, sizeof msg, "Could not write in that folder (Windows error %lu).\nNothing was changed.\n\nTry running AH-FFB as administrator.", GetLastError()); MessageBoxA(h, msg, "AH-FFB", MB_ICONERROR); return; }
    snprintf(pat, sizeof pat, "%s\\VR_*.jsm", dir);
    if ((fh = FindFirstFileA(pat, &fd)) != INVALID_HANDLE_VALUE) { do { snprintf(src, sizeof src, "%s\\%s", dir, fd.cFileName); snprintf(dst, sizeof dst, "%s\\%s", bk, fd.cFileName); CopyFileA(src, dst, FALSE); } while (FindNextFileA(fh, &fd)); FindClose(fh); }
    strcpy(msg, ""); used = 0;
    snprintf(pat, sizeof pat, "%s\\*.jsm", dir);
    if ((fh = FindFirstFileA(pat, &fd)) != INVALID_HANDLE_VALUE) { do {
        int good;
        if (!_strnicmp(fd.cFileName, "VR_", 3)) continue;
        snprintf(src, sizeof src, "%s\\%s", dir, fd.cFileName); snprintf(dst, sizeof dst, "%s\\VR_%s", dir, fd.cFileName);
        good = CopyFileA(src, dst, FALSE) && GetFileAttributesExA(src, GetFileExInfoStandard, &a1) && GetFileAttributesExA(dst, GetFileExInfoStandard, &a2) && a1.nFileSizeLow == a2.nFileSizeLow;
        if (good) ok++; else bad++;
        snprintf(line, sizeof line, "%s  %s\n", good ? "OK  " : "FAILED", fd.cFileName);
        if (used + strlen(line) < sizeof msg - 400) { strcat(msg, line); used += strlen(line); }
        LOG("Controls to VR: %s %s\n", good ? "ok" : "FAILED", fd.cFileName);
    } while (FindNextFileA(fh, &fd)); FindClose(fh); }
    snprintf(line, sizeof line, "\n%d copied and checked, %d failed.\nOld VR maps saved in:\n%s", ok, bad, bk);
    strcat(msg, line);
    MessageBoxA(h, msg, bad ? "AH-FFB  -  some maps did not copy" : "AH-FFB  -  controls copied to VR", bad ? MB_ICONWARNING : MB_ICONINFORMATION);
}

static BOOL CALLBACK ck_enum_cb(const DIDEVICEINSTANCEA *d, void *ctx) { (void)ctx;
    if (ck_natt < 31) snprintf(ck_att[ck_natt++], 128, "%s", d->tszProductName);
    if (ck_natt < 31 && strcmp(d->tszProductName, d->tszInstanceName)) snprintf(ck_att[ck_natt++], 128, "%s", d->tszInstanceName);
    return DIENUM_CONTINUE; }
static LPDIRECTINPUTDEVICE8A ck_dev[8]; static char ck_dname[8][64]; static int ck_ndev; static LPDIRECTINPUT8A ck_di;
static BOOL CALLBACK ck_open_cb(const DIDEVICEINSTANCEA *d, void *ctx) { HWND h = (HWND)ctx; LPDIRECTINPUTDEVICE8A dv = NULL;
    if (ck_ndev >= 8 || FAILED(IDirectInput8_CreateDevice(ck_di, &d->guidInstance, &dv, NULL)) || !dv) return DIENUM_CONTINUE;
    if (FAILED(IDirectInputDevice8_SetDataFormat(dv, &c_dfDIJoystick2)) || FAILED(IDirectInputDevice8_SetCooperativeLevel(dv, h, DISCL_NONEXCLUSIVE | DISCL_BACKGROUND)) || FAILED(IDirectInputDevice8_Acquire(dv))) { IDirectInputDevice8_Release(dv); return DIENUM_CONTINUE; }
    snprintf(ck_dname[ck_ndev], 64, "%s", d->tszProductName); ck_dev[ck_ndev++] = dv; return DIENUM_CONTINUE; }
/* watch every plugged-in controller for a few seconds and note each button that goes down, in order */
static void ck_listen(HWND h, int ms) {
    static BYTE prev[8][128]; DIJOYSTATE2 js; int i, b, first = 1; DWORD t0 = GetTickCount(); HCURSOR old = SetCursor(LoadCursor(NULL, IDC_WAIT));
    ck_nmv = 0; ck_ndev = 0; ck_di = NULL;
    if (FAILED(DirectInput8Create(GetModuleHandleA(NULL), DIRECTINPUT_VERSION, &IID_IDirectInput8A, (void**)&ck_di, NULL)) || !ck_di) { SetCursor(old); return; }
    IDirectInput8_EnumDevices(ck_di, DI8DEVCLASS_GAMECTRL, ck_open_cb, (void*)h, DIEDFL_ATTACHEDONLY);
    while (GetTickCount() - t0 < (DWORD)ms) {
        for (i = 0; i < ck_ndev; i++) { memset(&js, 0, sizeof js); IDirectInputDevice8_Poll(ck_dev[i]);
            if (FAILED(IDirectInputDevice8_GetDeviceState(ck_dev[i], sizeof js, &js))) { IDirectInputDevice8_Acquire(ck_dev[i]); continue; }
            for (b = 0; b < 128; b++) { BYTE on = js.rgbButtons[b] & 0x80;
                if (on && (first || !prev[i][b]) && ck_nmv < 24) { int k, dup = 0; for (k = 0; k < ck_nmv; k++) if (ck_mv[k].btn == b && !strcmp(ck_mv[k].dev, ck_dname[i])) dup = 1;
                    if (!dup) { strcpy(ck_mv[ck_nmv].dev, ck_dname[i]); ck_mv[ck_nmv].btn = b; ck_mv[ck_nmv].held = first; ck_nmv++; if (!first) MessageBeep(MB_OK); } }
                prev[i][b] = on; } }
        first = 0; Sleep(15);
    }
    for (i = 0; i < ck_ndev; i++) { IDirectInputDevice8_Unacquire(ck_dev[i]); IDirectInputDevice8_Release(ck_dev[i]); }
    IDirectInput8_Release(ck_di); SetCursor(old);
}
static void check_controls(HWND h) {
    static char files[64][300]; char dir[MAX_PATH], pat[MAX_PATH], out[MAX_PATH], msg[300]; int nf = 0, r; WIN32_FIND_DATAA fd; HANDLE fh;
    if (!find_ah_settings(h, dir)) return;
    WritePrivateProfileStringA("app", "ah_settings", dir, g_ini);
    r = MessageBoxA(h, "Want to find out which button a switch or lever is?\n\nYES: after you click, you get 10 seconds. Move each switch you want named, one at a time. You hear a beep for each one it catches.\n\nNO: just run the check.", "AH-FFB  -  controls check", MB_ICONQUESTION | MB_YESNOCANCEL);
    if (r == IDCANCEL) return;
    ck_nmv = 0; if (r == IDYES) ck_listen(h, 10000);
    { LPDIRECTINPUT8A di = NULL; ck_natt = 0;
      if (SUCCEEDED(DirectInput8Create(GetModuleHandleA(NULL), DIRECTINPUT_VERSION, &IID_IDirectInput8A, (void**)&di, NULL)) && di) {
          IDirectInput8_EnumDevices(di, DI8DEVCLASS_GAMECTRL, ck_enum_cb, NULL, DIEDFL_ATTACHEDONLY); IDirectInput8_Release(di); } }
    snprintf(pat, sizeof pat, "%s\\*.jsm", dir);
    if ((fh = FindFirstFileA(pat, &fd)) != INVALID_HANDLE_VALUE) { do { if (nf < 64) snprintf(files[nf++], 300, "%s\\%s", dir, fd.cFileName); } while (FindNextFileA(fh, &fd)); FindClose(fh); }
    snprintf(out, sizeof out, "%scontrols_check.txt", g_dir);
    r = ck_report(dir, files, nf, out);
    if (r < 0) { MessageBoxA(h, "Could not write controls_check.txt next to the app.", "AH-FFB", MB_ICONERROR); return; }
    LOG("Controls check: %d missing, %d keyboard only, %d monitor/VR differences, %d controls identified\n", r / 10000, (r / 100) % 100, r % 100, ck_nmv);
    snprintf(msg, sizeof msg, "%d important thing(s) not mapped at all\n%d on the keyboard only\n%d difference(s) between monitor and VR maps\n\nThe full list opens in Notepad now.", r / 10000, (r / 100) % 100, r % 100);
    MessageBoxA(h, msg, "AH-FFB  -  controls check", (r / 10000 || r % 100) ? MB_ICONWARNING : MB_ICONINFORMATION);
    ShellExecuteA(h, "open", "notepad.exe", out, NULL, SW_SHOWNORMAL);
}

static void txt(HDC dc, HFONT f, COLORREF c, int x, int y, UINT al, const char *s) { SelectObject(dc, f); SetTextColor(dc, c); SetTextAlign(dc, al); TextOutA(dc, x, y, s, (int)strlen(s)); }
static void box(HDC dc, int x, int y, int w, int h, COLORREF c) { RECT r = { x, y, x + w, y + h }; HBRUSH b = CreateSolidBrush(c); FillRect(dc, &r, b); DeleteObject(b); }
static void bar(HDC dc, int x, int y, int w, int h, double v, COLORREF c, int bipolar) {
    box(dc, x, y, w, h, C_LINE);
    if (bipolar) { int half = w / 2, len = (int)(clamp(fabs(v), 0, 1) * half); if (v >= 0) box(dc, x + half, y, len, h, c); else box(dc, x + half - len, y, len, h, c); box(dc, x + half - 1, y - 2, 2, h + 4, C_DIM); }
    else box(dc, x, y, (int)(clamp(v, 0, 1) * w), h, c);
}
static void paint(HDC dc) {
    char b[160]; int i; Sample s; Feel f; Cfg c; int fresh, stick, calib, cal_ok, ground, plane, in_sortie, flights, sock_ok;
    double ss, mg, tm, heat; int resting; char name[128], msg[160];
    EnterCriticalSection(&g_cs);
    s = g_st.s; f = g_st.f; c = g_cfg; fresh = g_st.fresh; stick = g_st.stick; calib = g_st.calibrating; cal_ok = g_st.cal_ok; ground = g_st.ground;
    plane = g_st.plane; in_sortie = g_st.in_sortie; flights = g_st.flights; ss = g_st.sortie_s; mg = g_st.max_g; tm = g_st.top_mph; sock_ok = g_st.sock_ok; heat = g_st.heat; resting = g_st.resting;
    strcpy(name, g_st.stick_name); strcpy(msg, g_st.msg);
    LeaveCriticalSection(&g_cs);
    if (!fresh || !s.flying) { s.mph = s.nz = s.aoa = s.mach = 0; if (!fresh) s.alt = 0; if (s.flying == 0) s.nz = 1; }
    box(dc, 0, 0, W_CLIENT, H_CLIENT, C_BG); SetBkMode(dc, TRANSPARENT);

    txt(dc, fLg, C_AMBER, 20, 14, TA_LEFT, "AH-FFB"); txt(dc, fSm, C_DIM, 132, 24, TA_LEFT, "v1.66   Aces High force feedback");
    txt(dc, fSm, stick ? C_GREEN : C_RED, W_CLIENT - 20, 12, TA_RIGHT, stick ? name : "no stick");
    txt(dc, fSm, fresh ? C_GREEN : C_DIM, W_CLIENT - 20, 30, TA_RIGHT, !sock_ok ? "port busy" : fresh ? (s.flying ? "flight data: live" : "flight data: in tower") : "waiting for Aces High...");

    /* banner */
    { COLORREF bc = C_PANEL, tc = C_DIM; const char *bt = msg[0] ? msg : "Ready";
      if (calib) { bc = C_AMBER; tc = RGB(20,20,20); bt = "HANDS OFF THE STICK  -  calibrating"; }
      else if (!g_forces) { bc = C_RED; tc = RGB(20,20,20); bt = "FORCES OFF   (Ctrl+Alt+F to switch back on)"; }
      else if (stick && !cal_ok) { tc = C_AMBER; }
      else if (resting) { bc = C_AMBER; tc = RGB(20,20,20); bt = "MOTOR REST  -  long hard load, easing off for a moment"; }
      else if (stick && fresh && f.dead) { bc = C_RED; tc = RGB(20,20,20); bt = "ELEVATOR NOT ANSWERING  -  the plane has stopped obeying the stick"; }
      else if (stick && fresh && f.comp > 0.05) { bc = C_RED; tc = RGB(20,20,20); bt = f.comp > 0.6 ? "CONTROLS LOCKED by the game  -  throttle back, slow down" : "Controls stiffening"; }
      else if (stick && fresh) { bt = ground ? "On the ground" : s.flying ? "Flying" : "In the tower"; tc = C_GREEN; }
      box(dc, 20, 56, W_CLIENT - 40, 30, bc); txt(dc, fMd, tc, W_CLIENT / 2, 62, TA_CENTER, bt); }

    /* readouts */
    { const char *lab[5] = { "SPEED mph", "ALT ft", "G", "AoA deg", "MACH" }; double val[5] = { s.mph, s.alt, s.nz, s.aoa, s.mach };
      const char *fmt[5] = { "%.0f", "%.0f", "%+.1f", "%+.1f", "%.2f" }; int w = 112, x;
      for (i = 0; i < 5; i++) { COLORREF col = C_TEXT; x = 20 + i * (w + 10);
        if (i == 2 && fabs(s.nz) >= 5) col = C_RED; else if (i == 2 && fabs(s.nz) >= 3) col = C_AMBER;
        if (i == 3 && s.aoa >= c.aoa_start) col = C_RED;
        if (i == 4 && c.mach_start > 0 && s.mach >= c.mach_start) col = C_RED;
        box(dc, x, 98, w, 78, C_PANEL); txt(dc, fSm, C_DIM, x + w / 2, 104, TA_CENTER, lab[i]);
        snprintf(b, sizeof b, fmt[i], val[i]); txt(dc, fXl, col, x + w / 2, 124, TA_CENTER, b); } }

    /* stall margin */
    { double m = c.aoa_full > 0 ? clamp(s.aoa / c.aoa_full, 0, 1) : 0, st = c.aoa_start / c.aoa_full; int x = 150, w = W_CLIENT - 20 - x - 60;
      txt(dc, fSm, C_DIM, 20, 189, TA_LEFT, "Wing loading");
      bar(dc, x, 192, w, 10, m, m >= st ? C_RED : m > st * 0.75 ? C_AMBER : C_GREEN, 0);
      box(dc, x + (int)(st * w), 188, 2, 18, C_TEXT); txt(dc, fSm, C_DIM, W_CLIENT - 20, 189, TA_RIGHT, m >= st ? "STALL" : "to stall"); }

    /* force bars */
    { const char *lab[6] = { "Stick weight", "G-force", "Roll weight", "Air damping", "Shake", "Skid lean" };
      double val[6] = { f.pitch, f.bob, f.roll, fmax(f.damp, f.damp_p), f.buf_mag / 0.9, f.skid / (c.skid_max > 0 ? c.skid_max : 1) };
      double pct[6] = { f.pitch, f.bob, f.roll, fmax(f.damp, f.damp_p), f.buf_mag, f.skid }; COLORREF col[6] = { C_AMBER, C_RED, C_AMBER, C_BLUE, C_GREEN, C_BLUE }; int bi[6] = { 0, 1, 0, 0, 0, 1 };
      double mm = g_forces ? c.master : 0;
      box(dc, 20, 216, W_CLIENT - 40, 180, C_PANEL);
      txt(dc, fSm, C_DIM, 32, 222, TA_LEFT, "WHAT THE STICK IS DOING RIGHT NOW");
      for (i = 0; i < 6; i++) { int y = 246 + i * 24; txt(dc, fMd, C_TEXT, 32, y - 4, TA_LEFT, lab[i]);
        bar(dc, 150, y, 370, 12, val[i] * (mm > 0 ? 1 : 0), col[i], bi[i]);
        snprintf(b, sizeof b, bi[i] ? "%+.0f%%" : "%.0f%%", pct[i] * mm * 100); txt(dc, fMd, C_TEXT, W_CLIENT - 32, y - 4, TA_RIGHT, b); } }

    /* session */
    box(dc, 20, 406, W_CLIENT - 40, 46, C_PANEL);
    if (plane) snprintf(b, sizeof b, "Plane ID %d  -  remembers its own feel setting", plane); else snprintf(b, sizeof b, "Plane: waiting for first flight");
    txt(dc, fSm, C_TEXT, 32, 411, TA_LEFT, b);
    snprintf(b, sizeof b, "%s %02d:%02d    max G %.1f    top %.0f mph    flights saved: %d    motor load %.0f%%", in_sortie ? "Sortie" : "Last sortie", (int)ss / 60, (int)ss % 60, mg, tm, flights, sqrt(heat) * 100);
    txt(dc, fSm, C_DIM, 32, 430, TA_LEFT, b);

    txt(dc, fSm, C_DIM, 20, 464, TA_LEFT, "FEEL  -  pick one. Ctrl+Alt+T steps through them from the cockpit (1, 2 or 3 beeps).");
    txt(dc, fSm, C_TEXT, 20, 540, TA_LEFT, TIER_DESC[g_tier]);
    if (g_trace && DEV_ON && g_mbtn >= 0) { snprintf(b, sizeof b, "TRACE ON   %ld packets saved   marker %d      marker = stick button %d", g_trace_n, g_mark, g_mbtn + 1); txt(dc, fSm, C_AMBER, 20, H_CLIENT - 24, TA_LEFT, b); }
    else if (g_trace && DEV_ON) { snprintf(b, sizeof b, "TRACE ON   %ld packets   marker %d   hold a stick button + click Drop marker to set it", g_trace_n, g_mark); txt(dc, fSm, C_AMBER, 20, H_CLIENT - 24, TA_LEFT, b); }
    else if (g_trace) { snprintf(b, sizeof b, "TRACE ON   %ld packets saved   marker %d      Ctrl+Alt+M = drop a marker from the cockpit", g_trace_n, g_mark); txt(dc, fSm, C_AMBER, 20, H_CLIENT - 24, TA_LEFT, b); }
    else txt(dc, fSm, C_DIM, 20, H_CLIENT - 24, TA_LEFT, "Ctrl+Alt+F = forces off/on from anywhere, even in the cockpit.   Log: ah_ffb.log");
}

static LRESULT CALLBACK wndproc(HWND h, UINT m, WPARAM wp, LPARAM lp) {
    switch (m) {
    case WM_CREATE: {
        int i; HINSTANCE hi = ((LPCREATESTRUCT)lp)->hInstance;
        for (i = 0; i < 3; i++)
            g_tb[i] = CreateWindowA("BUTTON", TIER_NAME[i], WS_CHILD | WS_VISIBLE | BS_AUTORADIOBUTTON | BS_PUSHLIKE | (i == 0 ? WS_GROUP : 0), 20 + i * 204, 488, 192, 44, h, (HMENU)(INT_PTR)(ID_T0 + i), hi, NULL);
        { int y = 572;
          g_btn_onoff = CreateWindowA("BUTTON", "Forces: ON", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON | WS_GROUP, 20, y, 120, 30, h, (HMENU)ID_ONOFF, hi, NULL);
          CreateWindowA("BUTTON", "Recalibrate", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 150, y, 110, 30, h, (HMENU)ID_RECAL, hi, NULL);
          CreateWindowA("BUTTON", "Flights folder", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 270, y, 112, 30, h, (HMENU)ID_FOLDER, hi, NULL);
          CreateWindowA("BUTTON", "Drop marker", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 390, y, 100, 30, h, (HMENU)ID_MARK, hi, NULL);
          CreateWindowA("BUTTON", "Check controls", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 498, y, 122, 30, h, (HMENU)ID_CKCTL, hi, NULL);
          g_chk_top = CreateWindowA("BUTTON", "Always on top", WS_CHILD | WS_VISIBLE | BS_AUTOCHECKBOX, 20, y + 40, 140, 22, h, (HMENU)ID_TOP, hi, NULL);
          g_chk_rec = CreateWindowA("BUTTON", "Record every flight", WS_CHILD | WS_VISIBLE | BS_AUTOCHECKBOX, 170, y + 40, 170, 22, h, (HMENU)ID_REC, hi, NULL);
          g_chk_trace = CreateWindowA("BUTTON", "Debug trace", WS_CHILD | WS_VISIBLE | BS_AUTOCHECKBOX, 350, y + 40, 110, 22, h, (HMENU)ID_TRACE, hi, NULL);
          if (g_trace) SendMessageA(g_chk_trace, BM_SETCHECK, BST_CHECKED, 0);
          CreateWindowA("BUTTON", "Copy controls to VR", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 466, y + 38, 154, 26, h, (HMENU)ID_VRCOPY, hi, NULL); }
        { HWND ch = GetWindow(h, GW_CHILD); while (ch) { SendMessageA(ch, WM_SETFONT, (WPARAM)fSm, TRUE); ch = GetWindow(ch, GW_HWNDNEXT); } }
        SendMessageA(g_chk_rec, BM_SETCHECK, g_record ? BST_CHECKED : BST_UNCHECKED, 0);
        if ((int)GetPrivateProfileIntA("app", "ontop", 0, g_ini)) { SendMessageA(g_chk_top, BM_SETCHECK, BST_CHECKED, 0); SetWindowPos(h, HWND_TOPMOST, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE); }
        tiers_sync();
        SetTimer(h, ID_TIMER, 66, NULL);
        RegisterHotKey(h, ID_HOTKEY, MOD_CONTROL | MOD_ALT, 'F');
        RegisterHotKey(h, ID_HOTMARK, MOD_CONTROL | MOD_ALT, 'M');
        RegisterHotKey(h, ID_HOTTIER, MOD_CONTROL | MOD_ALT, 'T');
        return 0; }
    case WM_TIMER: {
        int np; EnterCriticalSection(&g_cs); np = g_st.new_plane; g_st.new_plane = 0; LeaveCriticalSection(&g_cs);
        if (np) tiers_sync();
        InvalidateRect(h, NULL, FALSE); return 0; }
    case WM_HOTKEY:
        if (wp == ID_HOTTIER) { int k, t = (g_tier + 1) % 3; set_tier(t); for (k = 0; k <= t; k++) { Beep(700 + 250 * t, 90); Sleep(60); } return 0; }
        if (wp == ID_HOTMARK) { g_mark++; LOG("Marker %d\n", g_mark); Beep(1200, 80); return 0; }
        g_forces = !g_forces; SetWindowTextA(g_btn_onoff, g_forces ? "Forces: ON" : "Forces: OFF"); MessageBeep(g_forces ? MB_OK : MB_ICONHAND); return 0;
    case WM_COMMAND:
        switch (LOWORD(wp)) {
        case ID_ONOFF: g_forces = !g_forces; SetWindowTextA(g_btn_onoff, g_forces ? "Forces: ON" : "Forces: OFF"); break;
        case ID_RECAL: g_recal = 1; break;
        case ID_VRCOPY: copy_controls_to_vr(h); break;
        case ID_CKCTL: check_controls(h); break;
        case ID_T0: case ID_T0 + 1: case ID_T0 + 2: set_tier(LOWORD(wp) - ID_T0); break;
        case ID_FOLDER: { char p[MAX_PATH]; snprintf(p, sizeof p, "%sflights", g_dir); CreateDirectoryA(p, NULL); ShellExecuteA(h, "open", p, NULL, NULL, SW_SHOWNORMAL); break; }
        case ID_TOP: { int on = SendMessageA(g_chk_top, BM_GETCHECK, 0, 0) == BST_CHECKED; SetWindowPos(h, on ? HWND_TOPMOST : HWND_NOTOPMOST, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE); WritePrivateProfileStringA("app", "ontop", on ? "1" : "0", g_ini); break; }
        case ID_TRACE: g_trace = SendMessageA(g_chk_trace, BM_GETCHECK, 0, 0) == BST_CHECKED; break;
        case ID_MARK:
            if (DEV_ON) { int i, hit = -1; char m[96];      /* hold a stick button while clicking: that button becomes the marker button */
                for (i = 0; i < 128; i++) if (g_btns[i] & 0x80) { hit = i; break; }
                if (hit >= 0) { g_mbtn = hit; snprintf(m, sizeof m, "%d", hit); WritePrivateProfileStringA("app", "marker_button", m, g_ini);
                    snprintf(m, sizeof m, "Marker button set: stick button %d", hit + 1); set_msg(m); Beep(1200, 80); Beep(1600, 80); break; } }
            g_mark++; LOG("Marker %d\n", g_mark); Beep(1200, 80); break;
        case ID_MARKSTK: g_mark++; LOG("Marker %d (stick button %d)\n", g_mark, g_mbtn + 1); Beep(1200, 80); break;
        case ID_REC: g_record = SendMessageA(g_chk_rec, BM_GETCHECK, 0, 0) == BST_CHECKED; WritePrivateProfileStringA("app", "record", g_record ? "1" : "0", g_ini); break;
        }
        SetFocus(h); return 0;
    case WM_CTLCOLORSTATIC: case WM_CTLCOLORBTN: SetTextColor((HDC)wp, C_TEXT); SetBkColor((HDC)wp, C_BG); return (LRESULT)brBg;
    case WM_ERASEBKGND: return 1;
    case WM_PAINT: {
        PAINTSTRUCT ps; HDC dc = BeginPaint(h, &ps), mem = CreateCompatibleDC(dc); HBITMAP bm = CreateCompatibleBitmap(dc, W_CLIENT, H_CLIENT), old = SelectObject(mem, bm);
        paint(mem); BitBlt(dc, 0, 0, W_CLIENT, H_CLIENT, mem, 0, 0, SRCCOPY);
        SelectObject(mem, old); DeleteObject(bm); DeleteDC(mem); EndPaint(h, &ps); return 0; }
    case WM_DESTROY: UnregisterHotKey(h, ID_HOTKEY); UnregisterHotKey(h, ID_HOTMARK); UnregisterHotKey(h, ID_HOTTIER); PostQuitMessage(0); return 0;
    }
    return DefWindowProcA(h, m, wp, lp);
}
static HFONT mkfont(int px, int bold) { return CreateFontA(-px, 0, 0, 0, bold ? FW_SEMIBOLD : FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY, DEFAULT_PITCH, "Segoe UI"); }

int WINAPI WinMain(HINSTANCE hi, HINSTANCE hp, LPSTR cmd, int show) {
    WNDCLASSA wc; RECT r = { 0, 0, W_CLIENT, H_CLIENT }; MSG msg; HANDLE th, mx; char *p, lp[MAX_PATH]; INITCOMMONCONTROLSEX ic = { sizeof ic, ICC_BAR_CLASSES };
    DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX | WS_CLIPCHILDREN;
    (void)hp; (void)cmd;
    mx = CreateMutexA(NULL, TRUE, "AH_FFB_single_instance");
    if (GetLastError() == ERROR_ALREADY_EXISTS) { HWND o = FindWindowA("ahffb15", NULL); if (o) { ShowWindow(o, SW_RESTORE); SetForegroundWindow(o); } return 0; }
    InitializeCriticalSection(&g_cs); InitCommonControlsEx(&ic);
    GetModuleFileNameA(NULL, g_dir, MAX_PATH); p = strrchr(g_dir, '\\'); if (p) p[1] = 0;
    snprintf(g_ini, sizeof g_ini, "%sah_ffb.ini", g_dir); snprintf(lp, sizeof lp, "%sah_ffb.log", g_dir);
    g_log = fopen(lp, DEV_ON ? "a" : "w");
    { char d[40]; time_t now = time(NULL); strftime(d, sizeof d, "%Y-%m-%d %H:%M:%S", localtime(&now)); LOG(DEV_ON ? "\n==== AH-FFB " AHFFB_BUILD "  started %s ====\n" : "AH-FFB " AHFFB_BUILD "\n", d); }
    g_port = GetPrivateProfileIntA("ffb", "port", 556, g_ini); g_selftest = GetPrivateProfileIntA("ffb", "selftest", 1, g_ini);
    g_record = GetPrivateProfileIntA("app", "record", 1, g_ini);
    if (DEV_ON) g_mbtn = GetPrivateProfileIntA("app", "marker_button", -1, g_ini);
    cfg_load(&g_cfg); strcpy(g_st.msg, "Starting..."); g_st.max_g = g_st.min_g = 1;

    fSm = mkfont(14, 0); fMd = mkfont(16, 0); fLg = mkfont(28, 1); fXl = mkfont(36, 1); brBg = CreateSolidBrush(C_BG);
    memset(&wc, 0, sizeof wc); wc.lpfnWndProc = wndproc; wc.hInstance = hi; wc.lpszClassName = "ahffb15"; wc.hCursor = LoadCursor(NULL, IDC_ARROW); wc.hbrBackground = brBg;
    wc.hIcon = LoadIcon(NULL, IDI_APPLICATION);
    RegisterClassA(&wc); AdjustWindowRect(&r, style, FALSE);
    g_wnd = CreateWindowA("ahffb15", DEV_ON ? "AH-FFB  " AHFFB_BUILD "  -  DEVELOPER BUILD, not a release" : "AH-FFB  -  Aces High force feedback", style, CW_USEDEFAULT, CW_USEDEFAULT, r.right - r.left, r.bottom - r.top, NULL, NULL, hi, NULL);
    if (FAILED(DirectInput8Create(hi, DIRECTINPUT_VERSION, &IID_IDirectInput8A, (void**)&g_di, NULL))) { MessageBoxA(NULL, "DirectInput is not available.", "AH-FFB", MB_ICONERROR); return 1; }
    ShowWindow(g_wnd, show); UpdateWindow(g_wnd);
    if (!GetPrivateProfileIntA("app", "full_warned", 0, g_ini)) {
        MessageBoxA(g_wnd, "FULL drives the stick's motors to their limit.\n\n"
            "- Hold the stick properly. Let go in a hard pull and it snaps back.\n"
            "- Long stretches at full force heat the motors. The app watches the load and eases off for a moment if it stays high (MOTOR REST).\n"
            "- If the base gets hot to the touch, drop to Smooth (Ctrl+Alt+T) or take a break.\n"
            "- Ctrl+Alt+F cuts all forces instantly.\n\n"
            "This tool is unofficial and not made or tested by MOZA. You use it at your own risk.", "AH-FFB  -  read once", MB_ICONWARNING | MB_OK);
        WritePrivateProfileStringA("app", "full_warned", "1", g_ini);
    }
    th = CreateThread(NULL, 0, worker, NULL, 0, NULL);
#ifdef AHFFB_DEV
    g_up_ev = CreateEventA(NULL, FALSE, FALSE, NULL); CreateThread(NULL, 0, up_thread, NULL, 0, NULL);
    up_request();                                                    /* send anything left over from last time */
#endif
    while (GetMessageA(&msg, NULL, 0, 0) > 0) { TranslateMessage(&msg); DispatchMessageA(&msg); }
    g_run = 0; up_request(); WaitForSingleObject(th, 3000);
    if (g_di) IDirectInput8_Release(g_di);
    LOG("Closed.\n"); if (g_log) fclose(g_log); if (mx) CloseHandle(mx);
    return 0;
}

#else
/* Linux test harness: replay a debug trace (with stick position) through the physics */
int main(int argc, char **argv) {
    Cfg c; char line[1024]; int n = 0; Feel t; Ground g; Auth au; PullLearn pl; double t0 = -1, lastp = -10; FILE *fp = fopen(argv[1], "r");
    double sum[8] = {0}; int cnt[8] = {0}, i;
    if (argc > 3 && !strcmp(argv[1], "--controls")) { if (getenv("CK_MV")) { strcpy(ck_mv[0].dev, "MOZA MTQ Throttle Panel"); ck_mv[0].btn = 25; ck_mv[1] = ck_mv[0]; ck_mv[1].btn = 24; ck_mv[2] = ck_mv[0]; ck_mv[2].btn = 30; ck_nmv = 3; } static char files[64][300]; int nf = 0; char *e = getenv("CK_ATT"), *t;
        if (e) { e = strdup(e); for (t = strtok(e, ";"); t; t = strtok(NULL, ";")) strcpy(ck_att[ck_natt++], t); } for (i = 3; i < argc && nf < 64; i++) strcpy(files[nf++], argv[i]); printf("result %d\n", ck_report(argv[2], files, nf, "controls_check.txt")); return 0; }
    cfg_defaults(&c); cfg_tier(&c, argc > 2 ? atoi(argv[2]) : 2); memset(&g, 0, sizeof g); auth_reset(&au); memset(&pl, 0, sizeof pl);
    while (fgets(line, sizeof line, fp)) {
        char *p = line; int col = 0; double sy = 32767; Sample s;
        if (!isdigit((unsigned char)line[0])) continue;
        for (col = 0; col < 9 && p; col++) { if (col == 3) sy = atof(p); p = strchr(p, ','); if (p) p++; }
        if (!p) continue;
        s = parse_line(p); if (!s.ok) continue; if (t0 < 0) t0 = s.t;
        ground_update(&g, &s);
        if (!pl.decided) { pull_update(&pl, &s, (sy - 32767.0) / 32767.0, g.on, 0.01); if (pl.decided) printf("pull decided %+d at t=%.1f (ev min %.1f max %.1f)\n", pl.pull, s.t - t0, pl.evmin, pl.evmax); }
        if (s.flying) auth_update(&au, &s, (pl.pull ? pl.pull : 1) * (sy - 32767.0) / 32767.0, g.on, 0.01); else auth_reset(&au);
        target(&c, &s, &g, &au, 1, &t); n++;
        if (s.flying && !g.on && s.mph > 120) { i = (int)(s.mph / 50); if (i > 7) i = 7; sum[i] += au.used; cnt[i]++; }
        if (s.flying && s.t - lastp >= (argc > 3 ? atof(argv[3]) : 1e9)) { lastp = s.t;
            printf("t=%5.1f %3.0f mph %+4.1f G AoA %+5.1f stick %+.2f auth %3.0f%%%s kref %4.1f | weight %3.0f%% pdamp %3.0f%% Gf %+3.0f%% shake %2.0f%% lock %.2f dead %d\n", s.t - t0, s.mph, s.nz, s.aoa, (sy - 32767.0) / 32767.0, au.used * 100, au.measuring ? "*" : " ", au.kref, t.pitch*100, t.damp_p*100, t.bob*100, t.buf_mag*100, t.comp, t.dead); }
    }
    for (i = 2; i < 8; i++) if (cnt[i]) printf("%3d-%3d mph: mean authority %3.0f%%  (%.0fs)\n", i * 50, i * 50 + 50, 100 * sum[i] / cnt[i], cnt[i] / 100.0);
    printf("samples %d, kref %.1f deg per full stick\n", n, au.kref);
    return 0;
}
#endif
