/*
 * chipflip esynth -- a monolithic chiptune workstation.
 *
 * Synth + tracker sequencer + sampler in one C file:
 *   - square (Game Boy duty cycles), sine, saw, triangle, GB noise,
 *     32-step Game Boy wave channel and WAV sample instruments
 *   - Game Boy style volume envelopes, frequency sweep, vibrato, arpeggio
 *   - 8-track tracker with multiple patterns
 *   - 16-slot sampler (WAV loading, built-in drums)
 *   - ANSI/termios TUI, ALSA audio when available (silent clock otherwise)
 *
 * Build:  cc -O2 -std=c11 -DHAVE_ALSA -o chipflip-esynth chipflip.c -lasound -lm -lpthread
 *      or: make
 */
#define _POSIX_C_SOURCE 200809L

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifdef HAVE_SDL
#include <SDL2/SDL.h>
#endif
#ifdef HAVE_ALSA
#include <alsa/asoundlib.h>
#endif

#define VERSION "0.2.0"

#define SR 44100
#define SR_F 44100.0f
#define PI_F 3.14159265358979f
#define TAU_F 6.28318530717959f

#define MAX_TRACKS 8
#define MAX_PATTERNS 16
#define MAX_ROWS 64
#define MAX_INSTR 64
#define MAX_ORDER 128
#define SAMPLE_SLOTS 16
#define WAVE_LEN 32
#define MAX_VOICES 48
#define SCOPE_LEN 4096
#define AUDIO_FRAMES 1024

/* ------------------------------------------------------------------------- */
/* small helpers                                                             */
/* ------------------------------------------------------------------------- */

static inline int clampi(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static uint32_t g_rng = 0x12345678u;

static uint32_t xorshift(void) {
    uint32_t x = g_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng = x;
    return x;
}

/* uniform 0..1 */
static float frand(void) {
    return (float)(xorshift() >> 8) * (1.0f / 16777216.0f);
}

/* uniform -1..1 */
static float noisef(void) {
    return frand() * 2.0f - 1.0f;
}

static void str_copy(char *dst, size_t cap, const char *src) {
    if (cap == 0) return;
    size_t n = strlen(src);
    if (n >= cap) n = cap - 1;
    memcpy(dst, src, n);
    dst[n] = 0;
}

static const char *const NOTE_NAMES[12] = {
    "C-", "C#", "D-", "D#", "E-", "F-", "F#", "G-", "G#", "A-", "A#", "B-"
};

static float note_freq(int note) {
    return 440.0f * powf(2.0f, ((float)note - 69.0f) / 12.0f);
}

/* "C-4" style note name; note < 0 renders as --- */
static void note_name(int note, char out[5]) {
    if (note < 0) {
        str_copy(out, 5, "---");
        return;
    }
    char tmp[8];
    snprintf(tmp, sizeof(tmp), "%s%d", NOTE_NAMES[note % 12], (note / 12 - 1) % 10);
    str_copy(out, 5, tmp);
}

/* ------------------------------------------------------------------------- */
/* samples                                                                   */
/* ------------------------------------------------------------------------- */

typedef struct {
    char name[24];
    char path[256];
    float *data;
    int len;
} Sample;

/* Every sample buffer ever handed to a voice is retired here instead of being
 * freed, so a playing voice can never read freed memory. Freed at exit. */
#define MAX_RETIRED 1024
static float *g_retired[MAX_RETIRED];
static int g_nretired;

static void retire_sample(float *p) {
    if (p && g_nretired < MAX_RETIRED) g_retired[g_nretired++] = p;
}

static void free_retired_samples(void) {
    for (int i = 0; i < g_nretired; i++) free(g_retired[i]);
    g_nretired = 0;
}

static uint16_t rd16(const unsigned char *p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t rd32(const unsigned char *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

/* Load a WAV file as mono float at the engine sample rate. */
static int wav_load(const char *path, float **out, int *out_len, char *err,
                    size_t errlen) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        snprintf(err, errlen, "cannot open %s", path);
        return -1;
    }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (size <= 12) {
        fclose(f);
        snprintf(err, errlen, "file too small");
        return -1;
    }
    unsigned char *buf = malloc((size_t)size);
    if (!buf || fread(buf, 1, (size_t)size, f) != (size_t)size) {
        fclose(f);
        free(buf);
        snprintf(err, errlen, "read error");
        return -1;
    }
    fclose(f);

    if (memcmp(buf, "RIFF", 4) != 0 || memcmp(buf + 8, "WAVE", 4) != 0) {
        free(buf);
        snprintf(err, errlen, "not a WAV file");
        return -1;
    }

    int channels = 1, bits = 16, rate = SR, fmt = 1;
    const unsigned char *data = NULL;
    int data_len = 0;
    long off = 12;
    while (off + 8 <= size) {
        const unsigned char *id = buf + off;
        uint32_t len = rd32(buf + off + 4);
        off += 8;
        if (off + (long)len > size) len = (uint32_t)(size - off);
        if (memcmp(id, "fmt ", 4) == 0 && len >= 16) {
            fmt = rd16(buf + off);
            channels = rd16(buf + off + 2);
            rate = (int)rd32(buf + off + 4);
            bits = rd16(buf + off + 14);
        } else if (memcmp(id, "data", 4) == 0) {
            data = buf + off;
            data_len = (int)len;
        }
        off += len + (len & 1);
    }
    if (!data || data_len <= 0 || channels < 1 || rate <= 0) {
        free(buf);
        snprintf(err, errlen, "missing fmt/data chunk");
        return -1;
    }

    int bytes = bits / 8;
    if (bytes < 1) bytes = 1;
    int frames = data_len / (bytes * channels);
    if (frames <= 0) {
        free(buf);
        snprintf(err, errlen, "no audio frames");
        return -1;
    }
    float *mono = malloc((size_t)frames * sizeof(float));
    if (!mono) {
        free(buf);
        snprintf(err, errlen, "out of memory");
        return -1;
    }
    for (int i = 0; i < frames; i++) {
        float acc = 0.0f;
        for (int c = 0; c < channels; c++) {
            const unsigned char *p = data + ((size_t)i * channels + c) * bytes;
            float v = 0.0f;
            if (fmt == 3 && bits == 32) {
                float fv;
                memcpy(&fv, p, 4);
                v = fv;
            } else if (bits == 8) {
                v = ((int)p[0] - 128) / 128.0f;
            } else if (bits == 16) {
                v = (int16_t)rd16(p) / 32768.0f;
            } else if (bits == 24) {
                int32_t s = (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 |
                                     (uint32_t)p[2] << 24) >> 8;
                v = s / 8388608.0f;
            } else if (bits == 32) {
                v = (float)((int32_t)rd32(p)) / 2147483648.0f;
            } else {
                v = 0.0f;
            }
            acc += v;
        }
        mono[i] = acc / channels;
    }

    double ratio = (double)SR / rate;
    int outn = (int)(frames * ratio) + 1;
    float *res = malloc((size_t)outn * sizeof(float));
    if (!res) {
        free(mono);
        free(buf);
        snprintf(err, errlen, "out of memory");
        return -1;
    }
    for (int i = 0; i < outn; i++) {
        double pos = i / ratio;
        int i0 = (int)pos;
        float frac = (float)(pos - i0);
        float a = (i0 < frames) ? mono[i0] : 0.0f;
        float b = (i0 + 1 < frames) ? mono[i0 + 1] : a;
        res[i] = a + (b - a) * frac;
    }
    free(mono);
    free(buf);
    *out = res;
    *out_len = outn;
    return 0;
}

/* --- built-in drum synthesis --------------------------------------------- */

static float *synth_kick(int *len) {
    int n = (int)(SR * 0.30f);
    float *out = malloc((size_t)n * sizeof(float));
    float phase = 0.0f;
    for (int i = 0; i < n; i++) {
        float t = (float)i / SR_F;
        float freq = 45.0f + 130.0f * expf(-t * 35.0f);
        phase += freq / SR_F;
        float env = expf(-t * 11.0f);
        float click = (t < 0.004f) ? 0.5f * (1.0f - t / 0.004f) : 0.0f;
        out[i] = sinf(phase * TAU_F) * env + click;
    }
    *len = n;
    return out;
}

static float *synth_snare(int *len) {
    int n = (int)(SR * 0.22f);
    float *out = malloc((size_t)n * sizeof(float));
    float phase = 0.0f;
    for (int i = 0; i < n; i++) {
        float t = (float)i / SR_F;
        phase += 185.0f / SR_F;
        float tone = sinf(phase * TAU_F) * expf(-t * 28.0f) * 0.4f;
        float noise = noisef() * expf(-t * 16.0f);
        out[i] = clampf(noise * 0.7f + tone, -1.0f, 1.0f);
    }
    *len = n;
    return out;
}

static float *synth_hat(int *len) {
    int n = (int)(SR * 0.07f);
    float *out = malloc((size_t)n * sizeof(float));
    float prev = 0.0f;
    for (int i = 0; i < n; i++) {
        float t = (float)i / SR_F;
        float raw = noisef();
        float hp = raw - prev;
        prev = raw;
        out[i] = hp * 0.5f * expf(-t * 70.0f);
    }
    *len = n;
    return out;
}

static float *synth_clap(int *len) {
    int n = (int)(SR * 0.25f);
    float *out = calloc((size_t)n, sizeof(float));
    for (int burst = 0; burst < 3; burst++) {
        int start = (int)(SR * 0.01f * burst);
        for (int i = start; i < n; i++) {
            float t = (float)(i - start) / SR_F;
            out[i] += noisef() * expf(-t * 35.0f) * 0.6f;
        }
    }
    for (int i = 0; i < n; i++) out[i] = clampf(out[i], -1.0f, 1.0f);
    *len = n;
    return out;
}

/* ------------------------------------------------------------------------- */
/* instruments                                                               */
/* ------------------------------------------------------------------------- */

enum {
    WK_SQUARE,
    WK_SINE,
    WK_SAW,
    WK_TRIANGLE,
    WK_NOISE,
    WK_WAVE,
    WK_SAMPLE,
    WK_COUNT
};

static const char *const WAVE_KIND_NAMES[WK_COUNT] = {
    "SQUARE", "SINE", "SAW", "TRIANGLE", "NOISE", "WAVE", "SAMPLE"
};

static const float DUTY[4] = {0.125f, 0.25f, 0.5f, 0.75f};

typedef struct {
    char name[24];
    int kind;
    int duty;           /* 0..3 */
    int octave;         /* -3..3 */
    float finetune;     /* semitones */
    int env_initial;    /* 0..15 */
    int env_dir;        /* -1, 0, 1 */
    int env_period;     /* 0..7, ticks every period/64 s */
    int length;         /* 1/64 s ticks, 0 = hold */
    int sweep_period;   /* 0 = off */
    float sweep_amount; /* semitones per tick */
    float vib_depth;    /* semitones */
    float vib_rate;     /* Hz */
    int vib_delay;      /* 1/64 s ticks */
    int arp[4];
    int arp_len;
    int arp_period;
    unsigned char wave[WAVE_LEN];
    int sample;         /* slot or -1 */
    int loop_sample;
    float pan;          /* -1..1 */
} Instrument;

static float inst_gain(const Instrument *in) {
    switch (in->kind) {
    case WK_SQUARE: return 0.30f;
    case WK_SINE: return 0.42f;
    case WK_SAW: return 0.24f;
    case WK_TRIANGLE: return 0.40f;
    case WK_NOISE: return 0.26f;
    case WK_WAVE: return 0.36f;
    default: return 0.8f;
    }
}

static void instrument_init(Instrument *in, const char *name, int kind) {
    memset(in, 0, sizeof(*in));
    str_copy(in->name, sizeof(in->name), name);
    in->kind = kind;
    in->duty = 2;
    in->env_initial = 12;
    in->env_dir = -1;
    in->env_period = 2;
    in->vib_rate = 5.0f;
    in->arp[0] = 0;
    in->arp_len = 1;
    in->sample = -1;
    for (int i = 0; i < WAVE_LEN; i++) {
        int t = i % 16;
        in->wave[i] = (unsigned char)((t < 8) ? t * 2 : (15 - t) * 2);
    }
}

/* ------------------------------------------------------------------------- */
/* song model                                                                */
/* ------------------------------------------------------------------------- */

/* note: -1 = empty, -2 = note off, else MIDI note */
typedef struct {
    int note;
    int inst;
    int vol;
} Cell;

static void cell_clear(Cell *c) {
    c->note = -1;
    c->inst = -1;
    c->vol = -1;
}

typedef struct {
    char name[24];
    int rows;
    Cell cells[MAX_TRACKS * MAX_ROWS];
} Pattern;

#define CELL(p, t, r) ((p)->cells[(t) * MAX_ROWS + (r)])

typedef struct {
    char name[16];
    float volume;
    int muted;
    int solo;
} Track;

typedef struct {
    char title[40];
    float bpm;
    int rows_per_beat;
    float master;
    Track tracks[MAX_TRACKS];
    int ntracks;
    Instrument instruments[MAX_INSTR];
    int ninstruments;
    Pattern patterns[MAX_PATTERNS];
    int npatterns;
    int order[MAX_ORDER];
    int norder;
} Song;

static void pattern_init(Pattern *p, const char *name, int rows) {
    memset(p, 0, sizeof(*p));
    str_copy(p->name, sizeof(p->name), name);
    p->rows = clampi(rows, 1, MAX_ROWS);
    for (int t = 0; t < MAX_TRACKS; t++)
        for (int r = 0; r < MAX_ROWS; r++) cell_clear(&CELL(p, t, r));
}

static void track_init(Track *t, const char *name) {
    memset(t, 0, sizeof(*t));
    str_copy(t->name, sizeof(t->name), name);
    t->volume = 0.8f;
}

static void song_default_instruments(Song *s) {
    s->ninstruments = 0;
    Instrument *in;

    static const struct { const char *name; int duty; int period; } pulses[] = {
        {"PULSE 12.5", 0, 3}, {"PULSE 25", 1, 2}, {"PULSE 50", 2, 2}, {"PULSE 75", 3, 1}
    };
    for (int i = 0; i < 4; i++) {
        in = &s->instruments[s->ninstruments++];
        instrument_init(in, pulses[i].name, WK_SQUARE);
        in->duty = pulses[i].duty;
        in->env_initial = 13;
        in->env_period = pulses[i].period;
    }

    in = &s->instruments[s->ninstruments++];
    instrument_init(in, "SINE", WK_SINE);
    in->env_initial = 15;
    in->env_period = 1;

    in = &s->instruments[s->ninstruments++];
    instrument_init(in, "SAW", WK_SAW);
    in->env_initial = 12;
    in->env_period = 2;

    in = &s->instruments[s->ninstruments++];
    instrument_init(in, "TRIANGLE", WK_TRIANGLE);
    in->env_initial = 15;
    in->env_dir = 0;

    in = &s->instruments[s->ninstruments++];
    instrument_init(in, "GB WAVE", WK_WAVE);
    in->env_initial = 15;
    in->env_dir = 0;

    in = &s->instruments[s->ninstruments++];
    instrument_init(in, "NOISE", WK_NOISE);
    in->env_initial = 12;
    in->env_period = 2;

    static const char *const drums[] = {"KICK", "SNARE", "HAT", "CLAP"};
    for (int i = 0; i < 4; i++) {
        in = &s->instruments[s->ninstruments++];
        instrument_init(in, drums[i], WK_SAMPLE);
        in->sample = i;
        in->env_initial = (i == 2) ? 12 : 15;
        in->env_period = (i == 2) ? 2 : 4;
    }

    in = &s->instruments[s->ninstruments++];
    instrument_init(in, "WAVE ORGAN", WK_WAVE);
    for (int i = 0; i < WAVE_LEN; i++) {
        int t = i % 16;
        in->wave[i] = (unsigned char)((t < 8) ? t * 2 : (15 - t) * 2);
    }
    in->env_initial = 15;
    in->env_dir = 0;

    in = &s->instruments[s->ninstruments++];
    instrument_init(in, "WAVE BASS", WK_WAVE);
    for (int i = 0; i < WAVE_LEN; i++) {
        static const unsigned char bass[16] = {15, 12, 10, 8, 6, 5, 4, 3,
                                               2,  2,  1,  1, 0, 0, 0, 0};
        in->wave[i] = bass[i % 16];
    }
    in->env_initial = 15;
    in->env_period = 2;
    in->octave = -1;

    in = &s->instruments[s->ninstruments++];
    instrument_init(in, "SINE PAD", WK_SINE);
    in->env_initial = 10;
    in->env_dir = 1;
    in->env_period = 3;
    in->vib_depth = 0.12f;
    in->vib_rate = 4.5f;
    in->vib_delay = 16;
}

static void song_init_demo(Song *s) {
    memset(s, 0, sizeof(*s));
    str_copy(s->title, sizeof(s->title), "CHIPFLIP DEMO");
    s->bpm = 140.0f;
    s->rows_per_beat = 4;
    s->master = 0.8f;
    s->ntracks = 5;
    track_init(&s->tracks[0], "LEAD");
    track_init(&s->tracks[1], "HARM");
    track_init(&s->tracks[2], "BASS");
    track_init(&s->tracks[3], "DRUM");
    track_init(&s->tracks[4], "SMPL");
    song_default_instruments(s);

    s->npatterns = 1;
    Pattern *p = &s->patterns[0];
    pattern_init(p, "DEMO", 32);

    static const int lead[][3] = {
        {0, 69, 2}, {4, 72, 2}, {6, 74, 2}, {8, 76, 2}, {10, 74, 2},
        {12, 72, 2}, {14, 69, 2}, {16, 67, 2}, {18, 69, 2}, {20, 72, 2},
        {22, 76, 2}, {24, 74, 2}, {26, 72, 2}, {28, 69, 2}, {30, 67, 2}
    };
    for (size_t i = 0; i < sizeof(lead) / sizeof(lead[0]); i++) {
        Cell *c = &CELL(p, 0, lead[i][0]);
        c->note = lead[i][1];
        c->inst = lead[i][2];
    }
    static const int harm[][3] = {
        {0, 57, 1}, {4, 60, 1}, {8, 62, 1}, {12, 64, 1},
        {16, 55, 1}, {20, 57, 1}, {24, 60, 1}, {28, 62, 1}
    };
    for (size_t i = 0; i < sizeof(harm) / sizeof(harm[0]); i++) {
        Cell *c = &CELL(p, 1, harm[i][0]);
        c->note = harm[i][1];
        c->inst = harm[i][2];
    }
    static const int bass[][2] = {
        {0, 45}, {4, 45}, {8, 48}, {12, 48}, {16, 43}, {20, 43}, {24, 40}, {28, 40}
    };
    for (size_t i = 0; i < sizeof(bass) / sizeof(bass[0]); i++) {
        Cell *c = &CELL(p, 2, bass[i][0]);
        c->note = bass[i][1];
        c->inst = 14;
    }
    for (int row = 0; row < 32; row += 4) {
        Cell *c = &CELL(p, 3, row);
        c->note = 60;
        c->inst = 9;
        if (row % 8 == 4) {
            c->note = 62;
            c->inst = 10;
        }
        Cell *h = &CELL(p, 3, row + 2);
        h->note = 70;
        h->inst = 11;
    }

    s->norder = 1;
    s->order[0] = 0;
}

/* ------------------------------------------------------------------------- */
/* song text format                                                          */
/* ------------------------------------------------------------------------- */

static int song_save(const Song *s, const char *path) {
    FILE *f = fopen(path, "w");
    if (!f) return -1;
    fprintf(f, "CHIPFLIP 1\n");
    fprintf(f, "TITLE %s\n", s->title);
    fprintf(f, "BPM %.3f\n", s->bpm);
    fprintf(f, "RPB %d\n", s->rows_per_beat);
    fprintf(f, "MASTER %.3f\n", s->master);
    fprintf(f, "TRACKS %d\n", s->ntracks);
    for (int i = 0; i < s->ntracks; i++)
        fprintf(f, "TRACK %s %.3f %d %d\n", s->tracks[i].name,
                s->tracks[i].volume, s->tracks[i].muted, s->tracks[i].solo);
    fprintf(f, "INSTRUMENTS %d\n", s->ninstruments);
    for (int i = 0; i < s->ninstruments; i++) {
        const Instrument *in = &s->instruments[i];
        fprintf(f, "INST %d %s\n", i, in->name);
        fprintf(f, "KIND %d\n", in->kind);
        fprintf(f, "DUTY %d\n", in->duty);
        fprintf(f, "OCT %d\n", in->octave);
        fprintf(f, "FINE %.4f\n", in->finetune);
        fprintf(f, "ENV %d %d %d\n", in->env_initial, in->env_dir, in->env_period);
        fprintf(f, "LENGTH %d\n", in->length);
        fprintf(f, "SWEEP %d %.4f\n", in->sweep_period, in->sweep_amount);
        fprintf(f, "VIB %.4f %.4f %d\n", in->vib_depth, in->vib_rate, in->vib_delay);
        fprintf(f, "ARP");
        for (int a = 0; a < in->arp_len; a++) fprintf(f, " %d", in->arp[a]);
        fprintf(f, "\nARPPER %d\n", in->arp_period);
        fprintf(f, "WAVE");
        for (int w = 0; w < WAVE_LEN; w++) fprintf(f, " %d", in->wave[w]);
        fprintf(f, "\nSAMPLE %d\nLOOP %d\nPAN %.3f\n", in->sample,
                in->loop_sample, in->pan);
    }
    fprintf(f, "PATTERNS %d\n", s->npatterns);
    for (int i = 0; i < s->npatterns; i++) {
        const Pattern *p = &s->patterns[i];
        fprintf(f, "PATTERN %d %s %d\n", i, p->name, p->rows);
        for (int t = 0; t < s->ntracks; t++)
            for (int r = 0; r < p->rows; r++) {
                const Cell *c = &CELL(p, t, r);
                if (c->note < 0 && c->inst < 0 && c->vol < 0) continue;
                fprintf(f, "CELL %d %d %d %d %d\n", t, r, c->note, c->inst, c->vol);
            }
    }
    fprintf(f, "ORDER %d\n", s->norder);
    for (int i = 0; i < s->norder; i++) fprintf(f, "ORD %d\n", s->order[i]);
    fprintf(f, "END\n");
    fclose(f);
    return 0;
}

static int song_load(Song *s, const char *path, char *err, size_t errlen) {
    FILE *f = fopen(path, "r");
    if (!f) {
        snprintf(err, errlen, "cannot open %s", path);
        return -1;
    }
    memset(s, 0, sizeof(*s));
    s->bpm = 140.0f;
    s->rows_per_beat = 4;
    s->master = 0.8f;
    s->ntracks = 5;
    for (int i = 0; i < 5; i++) {
        char nm[16];
        snprintf(nm, sizeof(nm), "TRK %d", i);
        track_init(&s->tracks[i], nm);
    }
    song_default_instruments(s);

    char line[512];
    int cur_inst = -1;
    while (fgets(line, sizeof(line), f)) {
        line[strcspn(line, "\r\n")] = 0;
        if (!strncmp(line, "TITLE ", 6)) {
            str_copy(s->title, sizeof(s->title), line + 6);
        } else if (!strncmp(line, "BPM ", 4)) {
            s->bpm = (float)atof(line + 4);
        } else if (!strncmp(line, "RPB ", 4)) {
            s->rows_per_beat = atoi(line + 4);
        } else if (!strncmp(line, "MASTER ", 7)) {
            s->master = (float)atof(line + 7);
        } else if (!strncmp(line, "TRACKS ", 7)) {
            s->ntracks = clampi(atoi(line + 7), 1, MAX_TRACKS);
        } else if (!strncmp(line, "TRACK ", 6)) {
            int idx = 0;
            char name[32];
            float vol = 0.8f;
            int muted = 0, solo = 0;
            if (sscanf(line + 6, "%d %31s %f %d %d", &idx, name, &vol, &muted,
                       &solo) >= 2 && idx >= 0 && idx < MAX_TRACKS) {
                track_init(&s->tracks[idx], name);
                s->tracks[idx].volume = vol;
                s->tracks[idx].muted = muted;
                s->tracks[idx].solo = solo;
            }
        } else if (!strncmp(line, "INSTRUMENTS ", 12)) {
            s->ninstruments = 0;
        } else if (!strncmp(line, "INST ", 5)) {
            int idx = 0;
            char rest[64] = "";
            if (sscanf(line + 5, "%d %63[^\n]", &idx, rest) >= 1 &&
                idx >= 0 && idx < MAX_INSTR) {
                s->ninstruments = idx + 1;
                instrument_init(&s->instruments[idx], rest, WK_SQUARE);
                cur_inst = idx;
            }
        } else if (cur_inst >= 0) {
            Instrument *in = &s->instruments[cur_inst];
            if (!strncmp(line, "KIND ", 5)) in->kind = clampi(atoi(line + 5), 0, WK_COUNT - 1);
            else if (!strncmp(line, "DUTY ", 5)) in->duty = clampi(atoi(line + 5), 0, 3);
            else if (!strncmp(line, "OCT ", 4)) in->octave = clampi(atoi(line + 4), -3, 3);
            else if (!strncmp(line, "FINE ", 5)) in->finetune = (float)atof(line + 5);
            else if (!strncmp(line, "ENV ", 4)) sscanf(line + 4, "%d %d %d", &in->env_initial, &in->env_dir, &in->env_period);
            else if (!strncmp(line, "LENGTH ", 7)) in->length = atoi(line + 7);
            else if (!strncmp(line, "SWEEP ", 6)) sscanf(line + 6, "%d %f", &in->sweep_period, &in->sweep_amount);
            else if (!strncmp(line, "VIB ", 4)) sscanf(line + 4, "%f %f %d", &in->vib_depth, &in->vib_rate, &in->vib_delay);
            else if (!strncmp(line, "ARP ", 4)) {
                in->arp_len = 0;
                char *tok = strtok(line + 4, " ");
                while (tok && in->arp_len < 4) {
                    in->arp[in->arp_len++] = atoi(tok);
                    tok = strtok(NULL, " ");
                }
                if (in->arp_len == 0) { in->arp[0] = 0; in->arp_len = 1; }
            } else if (!strncmp(line, "ARPPER ", 7)) in->arp_period = atoi(line + 7);
            else if (!strncmp(line, "WAVE ", 5)) {
                char *tok = strtok(line + 5, " ");
                int i = 0;
                while (tok && i < WAVE_LEN) {
                    in->wave[i++] = (unsigned char)clampi(atoi(tok), 0, 15);
                    tok = strtok(NULL, " ");
                }
            } else if (!strncmp(line, "SAMPLE ", 7)) in->sample = atoi(line + 7);
            else if (!strncmp(line, "LOOP ", 5)) in->loop_sample = atoi(line + 5);
            else if (!strncmp(line, "PAN ", 4)) in->pan = (float)atof(line + 4);
        }
        if (!strncmp(line, "PATTERNS ", 9)) {
            s->npatterns = 0;
            cur_inst = -1;
        } else if (!strncmp(line, "PATTERN ", 8)) {
            int idx = 0, rows = 32;
            char name[32] = "PATTERN";
            if (sscanf(line + 8, "%d %31s %d", &idx, name, &rows) >= 2 &&
                idx >= 0 && idx < MAX_PATTERNS) {
                s->npatterns = idx + 1;
                pattern_init(&s->patterns[idx], name, rows);
            }
        } else if (!strncmp(line, "CELL ", 5)) {
            int t = 0, r = 0, n = -1, in = -1, v = -1;
            sscanf(line + 5, "%d %d %d %d %d", &t, &r, &n, &in, &v);
            if (s->npatterns > 0 && t >= 0 && t < MAX_TRACKS && r >= 0 && r < MAX_ROWS) {
                Cell *c = &CELL(&s->patterns[s->npatterns - 1], t, r);
                c->note = n;
                c->inst = in;
                c->vol = v;
            }
        } else if (!strncmp(line, "ORDER ", 8)) {
            s->norder = 0;
            (void)atoi(line + 8);
        } else if (!strncmp(line, "ORD ", 4)) {
            if (s->norder < MAX_ORDER) s->order[s->norder++] = atoi(line + 4);
        } else if (!strncmp(line, "END", 3)) {
            break;
        }
    }
    fclose(f);
    if (s->norder == 0) {
        s->norder = s->npatterns;
        for (int i = 0; i < s->norder; i++) s->order[i] = i;
    }
    if (s->npatterns == 0) {
        s->npatterns = 1;
        pattern_init(&s->patterns[0], "PATTERN", 32);
    }
    if (s->ninstruments == 0) song_default_instruments(s);
    return 0;
}

/* ------------------------------------------------------------------------- */
/* oscillators                                                               */
/* ------------------------------------------------------------------------- */

static void step_noise(unsigned *lfsr) {
    if (*lfsr == 0) *lfsr = 0x7fff;
    unsigned bit = (*lfsr ^ (*lfsr >> 1)) & 1u;
    *lfsr = (*lfsr >> 1) | (bit << 14);
}

static float noise_out(unsigned lfsr) {
    return (lfsr & 1u) ? 1.0f : -1.0f;
}

static float osc_sample(int kind, int duty, float phase,
                        const unsigned char *wave, unsigned lfsr) {
    switch (kind) {
    case WK_SQUARE:
        return phase < DUTY[duty & 3] ? 1.0f : -1.0f;
    case WK_SINE:
        return sinf(phase * TAU_F);
    case WK_SAW:
        return 2.0f * phase - 1.0f;
    case WK_TRIANGLE:
        return 4.0f * fabsf(phase - 0.5f) - 1.0f;
    case WK_NOISE:
        return noise_out(lfsr);
    case WK_WAVE: {
        int idx = (int)(phase * WAVE_LEN);
        if (idx < 0) idx = 0;
        idx %= WAVE_LEN;
        return ((float)wave[idx] / 15.0f) * 2.0f - 1.0f;
    }
    default:
        return 0.0f;
    }
}

/* ------------------------------------------------------------------------- */
/* voices                                                                    */
/* ------------------------------------------------------------------------- */

typedef struct {
    Instrument inst;
    float base_freq;
    float phase;
    unsigned lfsr;
    const float *sample;
    int sample_len;
    double sample_pos;
    int gb_vol;
    float env_accum;
    float sweep_accum;
    float sweep_semis;
    float vib_accum;
    int arp_index;
    float arp_accum;
    float age;
    int release;
    float release_gain;
    float volume;
    int track; /* -1 = preview */
    int done;
} Voice;

static void voice_start(Voice *v, const Instrument *inst, int note,
                        const Sample *smp, float volume, int track) {
    memset(v, 0, sizeof(*v));
    v->inst = *inst;
    v->base_freq = note_freq(note) *
                   powf(2.0f, inst->finetune / 12.0f) *
                   powf(2.0f, (float)inst->octave);
    v->gb_vol = inst->env_initial;
    v->lfsr = 0x7fff;
    v->release_gain = 1.0f;
    v->volume = volume;
    v->track = track;
    if (inst->kind == WK_SAMPLE && smp && smp->data && smp->len > 0) {
        v->sample = smp->data;
        v->sample_len = smp->len;
    }
}

static float voice_render(Voice *v, float dt) {
    if (v->done) return 0.0f;
    v->age += dt;
    const Instrument *in = &v->inst;

    /* volume envelope */
    if (in->env_period > 0 && in->env_dir != 0) {
        v->env_accum += dt;
        float tick = (float)in->env_period / 64.0f;
        while (v->env_accum >= tick) {
            v->env_accum -= tick;
            v->gb_vol += in->env_dir;
            if (v->gb_vol >= 15) { v->gb_vol = 15; break; }
            if (v->gb_vol <= 0) {
                v->gb_vol = 0;
                v->done = 1;
                return 0.0f;
            }
        }
    }

    /* automatic note length */
    if (in->length > 0 && v->age > (float)in->length / 64.0f && !v->release)
        v->release = 1;

    /* frequency sweep */
    if (in->sweep_period > 0) {
        v->sweep_accum += dt;
        float tick = (float)in->sweep_period / 128.0f;
        while (v->sweep_accum >= tick) {
            v->sweep_accum -= tick;
            v->sweep_semis += in->sweep_amount;
        }
    }

    /* vibrato */
    float vib = 0.0f;
    if (in->vib_depth > 0.0f) {
        float delay = (float)in->vib_delay / 64.0f;
        if (v->age > delay) {
            v->vib_accum += dt;
            vib = sinf(v->vib_accum * in->vib_rate * TAU_F) * in->vib_depth;
        }
    }

    /* arpeggio */
    float arp = 0.0f;
    if (in->arp_period > 0 && in->arp_len > 1) {
        v->arp_accum += dt;
        float tick = (float)in->arp_period / 64.0f;
        while (v->arp_accum >= tick) {
            v->arp_accum -= tick;
            v->arp_index = (v->arp_index + 1) % in->arp_len;
        }
        arp = (float)in->arp[v->arp_index];
    }

    float freq = v->base_freq * powf(2.0f, (v->sweep_semis + vib + arp) / 12.0f);
    freq = clampf(freq, 20.0f, 18000.0f);

    float raw;
    if (in->kind == WK_SAMPLE) {
        if (!v->sample || v->sample_len <= 0) {
            v->done = 1;
            return 0.0f;
        }
        double ratio = (double)(freq / note_freq(60));
        v->sample_pos += ratio;
        if (v->sample_pos >= v->sample_len) {
            if (in->loop_sample) {
                v->sample_pos = fmod(v->sample_pos, (double)v->sample_len);
            } else {
                v->done = 1;
                return 0.0f;
            }
        }
        int i0 = (int)v->sample_pos;
        float frac = (float)(v->sample_pos - i0);
        float a = v->sample[i0];
        float b = (i0 + 1 < v->sample_len) ? v->sample[i0 + 1] : a;
        raw = a + (b - a) * frac;
    } else {
        float advance = freq * dt;
        if (in->kind == WK_NOISE) advance *= 16.0f;
        v->phase += advance;
        if (v->phase >= 1.0f) {
            v->phase -= floorf(v->phase);
            if (in->kind == WK_NOISE) step_noise(&v->lfsr);
        }
        raw = osc_sample(in->kind, in->duty, v->phase, in->wave, v->lfsr);
    }

    float amp = (float)v->gb_vol / 15.0f;
    if (v->release) {
        v->release_gain *= 0.9965f;
        if (v->release_gain < 0.002f) v->done = 1;
        amp *= v->release_gain;
    }
    return raw * amp * inst_gain(in) * v->volume;
}

/* ------------------------------------------------------------------------- */
/* engine                                                                    */
/* ------------------------------------------------------------------------- */

typedef struct {
    Song song;
    Sample samples[SAMPLE_SLOTS];
    Voice voices[MAX_VOICES];
    int nvoices;
    int playing;
    int order;
    int row;
    double row_accum;

    /* status for the UI */
    int st_playing;
    int st_order;
    int st_row;
    float st_level;

    float scope[SCOPE_LEN];
    unsigned scope_write;
} Engine;

static Engine g_engine;
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_quit;

static float track_gain(const Engine *e, int t) {
    int any_solo = 0;
    for (int i = 0; i < e->song.ntracks; i++)
        if (e->song.tracks[i].solo) any_solo = 1;
    if (t < 0 || t >= e->song.ntracks) return 1.0f;
    const Track *tr = &e->song.tracks[t];
    if (tr->muted || (any_solo && !tr->solo)) return 0.0f;
    return tr->volume;
}

static void release_track(Engine *e, int track) {
    for (int i = 0; i < e->nvoices; i++)
        if (e->voices[i].track == track) e->voices[i].release = 1;
}

static void engine_trigger(Engine *e, int track, const Cell *c) {
    if (c->note < 0) return;
    int ii = clampi(c->inst >= 0 ? c->inst : 0, 0, e->song.ninstruments - 1);
    const Instrument *in = &e->song.instruments[ii];

    release_track(e, track);

    if (e->nvoices >= MAX_VOICES) {
        /* Drop the oldest released voice, else the oldest voice. */
        int victim = 0;
        for (int i = 0; i < e->nvoices; i++)
            if (e->voices[i].release) { victim = i; break; }
        for (int i = victim; i < e->nvoices - 1; i++) e->voices[i] = e->voices[i + 1];
        e->nvoices--;
    }

    Sample smp;
    memset(&smp, 0, sizeof(smp));
    if (in->kind == WK_SAMPLE && in->sample >= 0 && in->sample < SAMPLE_SLOTS)
        smp = e->samples[in->sample];

    float vol = c->vol >= 0 ? (float)c->vol / 15.0f : 1.0f;
    voice_start(&e->voices[e->nvoices++], in, c->note, &smp, vol, track);
}

static void engine_play_row(Engine *e) {
    if (e->song.norder <= 0) { e->playing = 0; return; }
    if (e->order < 0 || e->order >= e->song.norder) e->order = 0;
    int pi = e->song.order[e->order];
    if (pi < 0 || pi >= e->song.npatterns) { e->playing = 0; return; }
    Pattern *p = &e->song.patterns[pi];

    for (int t = 0; t < e->song.ntracks; t++) {
        Cell *c = &CELL(p, t, e->row);
        if (c->note == -2) release_track(e, t);
        else if (c->note >= 0) engine_trigger(e, t, c);
    }

    e->row++;
    if (e->row >= p->rows) {
        e->row = 0;
        e->order = (e->order + 1) % e->song.norder;
    }
}

/* Render interleaved stereo S16 frames. Caller holds g_lock (or is offline). */
static void engine_render(Engine *e, int16_t *out, int frames) {
    float peak = 0.0f;
    float row_samples = (60.0f / e->song.bpm / (float)e->song.rows_per_beat) * SR_F;

    for (int i = 0; i < frames; i++) {
        if (e->playing) {
            e->row_accum -= 1.0;
            if (e->row_accum <= 0.0) {
                engine_play_row(e);
                e->row_accum += row_samples > 0.0f ? row_samples : 1.0f;
            }
        }

        float l = 0.0f, r = 0.0f;
        for (int vi = 0; vi < e->nvoices;) {
            Voice *v = &e->voices[vi];
            float s = voice_render(v, 1.0f / SR_F);
            float pan = clampf(v->inst.pan, -1.0f, 1.0f);
            float lg = pan <= 0.0f ? 1.0f : 1.0f - pan;
            float rg = pan >= 0.0f ? 1.0f : 1.0f + pan;
            float tg = v->track >= 0 ? track_gain(e, v->track) : 1.0f;
            l += s * lg * tg;
            r += s * rg * tg;
            if (v->done) {
                e->voices[vi] = e->voices[--e->nvoices];
            } else {
                vi++;
            }
        }

        float master = e->song.master;
        l = tanhf(l * master);
        r = tanhf(r * master);
        float al = fabsf(l), ar = fabsf(r);
        if (al > peak) peak = al;
        if (ar > peak) peak = ar;
        out[i * 2] = (int16_t)(clampf(l, -1.0f, 1.0f) * 32767.0f);
        out[i * 2 + 1] = (int16_t)(clampf(r, -1.0f, 1.0f) * 32767.0f);
        e->scope[e->scope_write++ % SCOPE_LEN] = l;
    }
    e->st_playing = e->playing;
    e->st_order = e->order;
    e->st_row = e->row;
    e->st_level = peak;
}

/* ---- thread-safe front end used by the UI -------------------------------- */

static void engine_set_song(const Song *song) {
    pthread_mutex_lock(&g_lock);
    g_engine.song = *song;
    if (g_engine.order >= g_engine.song.norder) g_engine.order = 0;
    pthread_mutex_unlock(&g_lock);
}

static void engine_play(void) {
    pthread_mutex_lock(&g_lock);
    g_engine.playing = 1;
    g_engine.row_accum = 1.0;
    pthread_mutex_unlock(&g_lock);
}

static void engine_stop(void) {
    pthread_mutex_lock(&g_lock);
    g_engine.playing = 0;
    g_engine.order = 0;
    g_engine.row = 0;
    for (int i = 0; i < g_engine.nvoices; i++) g_engine.voices[i].release = 1;
    pthread_mutex_unlock(&g_lock);
}

static void engine_preview(const Instrument *inst, int note) {
    pthread_mutex_lock(&g_lock);
    for (int i = 0; i < g_engine.nvoices; i++)
        if (g_engine.voices[i].track < 0) g_engine.voices[i].release = 1;
    Sample smp;
    memset(&smp, 0, sizeof(smp));
    if (inst->kind == WK_SAMPLE && inst->sample >= 0 && inst->sample < SAMPLE_SLOTS)
        smp = g_engine.samples[inst->sample];
    if (g_engine.nvoices < MAX_VOICES)
        voice_start(&g_engine.voices[g_engine.nvoices++], inst, note, &smp, 1.0f, -1);
    pthread_mutex_unlock(&g_lock);
}

static void engine_note_off(void) {
    pthread_mutex_lock(&g_lock);
    for (int i = 0; i < g_engine.nvoices; i++) g_engine.voices[i].release = 1;
    pthread_mutex_unlock(&g_lock);
}

static void engine_panic(void) {
    pthread_mutex_lock(&g_lock);
    g_engine.nvoices = 0;
    pthread_mutex_unlock(&g_lock);
}

static void engine_get_status(int *playing, int *order, int *row, float *level) {
    pthread_mutex_lock(&g_lock);
    *playing = g_engine.st_playing;
    *order = g_engine.st_order;
    *row = g_engine.st_row;
    *level = g_engine.st_level;
    pthread_mutex_unlock(&g_lock);
}

static int engine_scope_read(float *dst, int n) {
    if (n > SCOPE_LEN) n = SCOPE_LEN;
    pthread_mutex_lock(&g_lock);
    unsigned w = g_engine.scope_write;
    unsigned start = (w >= (unsigned)n) ? w - (unsigned)n : 0;
    int count = (int)(w - start);
    for (int i = 0; i < count; i++)
        dst[i] = g_engine.scope[(start + (unsigned)i) % SCOPE_LEN];
    pthread_mutex_unlock(&g_lock);
    return count;
}

static void engine_get_sample(int slot, Sample *out) {
    pthread_mutex_lock(&g_lock);
    if (slot >= 0 && slot < SAMPLE_SLOTS) *out = g_engine.samples[slot];
    else memset(out, 0, sizeof(*out));
    pthread_mutex_unlock(&g_lock);
}

static int engine_load_sample(int slot, const char *path, char *err, size_t errlen) {
    float *data = NULL;
    int len = 0;
    if (wav_load(path, &data, &len, err, errlen) != 0) return -1;

    const char *base = strrchr(path, '/');
    base = base ? base + 1 : path;
    char name[24];
    str_copy(name, sizeof(name), base);
    char *dot = strrchr(name, '.');
    if (dot) *dot = 0;
    for (char *p = name; *p; p++) *p = (char)toupper((unsigned char)*p);

    pthread_mutex_lock(&g_lock);
    retire_sample(g_engine.samples[slot].data);
    g_engine.samples[slot].data = data;
    g_engine.samples[slot].len = len;
    str_copy(g_engine.samples[slot].name, sizeof(g_engine.samples[slot].name), name);
    str_copy(g_engine.samples[slot].path, sizeof(g_engine.samples[slot].path), path);
    pthread_mutex_unlock(&g_lock);
    return 0;
}

static void engine_init_samples(void) {
    int len;
    float *d;

    d = synth_kick(&len);
    str_copy(g_engine.samples[0].name, sizeof(g_engine.samples[0].name), "KICK");
    g_engine.samples[0].data = d;
    g_engine.samples[0].len = len;
    d = synth_snare(&len);
    str_copy(g_engine.samples[1].name, sizeof(g_engine.samples[1].name), "SNARE");
    g_engine.samples[1].data = d;
    g_engine.samples[1].len = len;
    d = synth_hat(&len);
    str_copy(g_engine.samples[2].name, sizeof(g_engine.samples[2].name), "HAT");
    g_engine.samples[2].data = d;
    g_engine.samples[2].len = len;
    d = synth_clap(&len);
    str_copy(g_engine.samples[3].name, sizeof(g_engine.samples[3].name), "CLAP");
    g_engine.samples[3].data = d;
    g_engine.samples[3].len = len;
    for (int i = 4; i < SAMPLE_SLOTS; i++)
        str_copy(g_engine.samples[i].name, sizeof(g_engine.samples[i].name), "(empty)");
}

/* ------------------------------------------------------------------------- */
/* audio output                                                              */
/* ------------------------------------------------------------------------- */

#ifdef HAVE_ALSA
static snd_pcm_t *g_pcm;

static int alsa_open(void) {
    const char *env = getenv("CHIPFLIP_AUDIO_DEVICE");
    const char *names[] = {"default", "sysdefault", "plughw:0,0", "hw:0,0",
                           "plughw:1,0", "hw:1,0", "plughw:2,0", "hw:2,0"};
    if (env) {
        if (snd_pcm_open(&g_pcm, env, SND_PCM_STREAM_PLAYBACK, 0) == 0) goto got;
        g_pcm = NULL;
    }
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        if (snd_pcm_open(&g_pcm, names[i], SND_PCM_STREAM_PLAYBACK, 0) == 0) goto got;
        g_pcm = NULL;
    }
    return -1;
got:
    if (snd_pcm_set_params(g_pcm, SND_PCM_FORMAT_S16_LE,
                           SND_PCM_ACCESS_RW_INTERLEAVED, 2, SR, 1,
                           50000) < 0) {
        snd_pcm_close(g_pcm);
        g_pcm = NULL;
        return -1;
    }
    return 0;
}
#endif

static void *audio_thread(void *arg) {
    (void)arg;
    static int16_t buf[AUDIO_FRAMES * 2];
    while (!g_quit) {
        pthread_mutex_lock(&g_lock);
        engine_render(&g_engine, buf, AUDIO_FRAMES);
        pthread_mutex_unlock(&g_lock);
#ifdef HAVE_ALSA
        if (g_pcm) {
            int16_t *p = buf;
            int left = AUDIO_FRAMES;
            while (left > 0 && !g_quit) {
                snd_pcm_sframes_t n = snd_pcm_writei(g_pcm, p, (snd_pcm_uframes_t)left);
                if (n < 0) {
                    n = snd_pcm_recover(g_pcm, (int)n, 1);
                    if (n < 0) break;
                }
                if (n == 0) break;
                p += n * 2;
                left -= (int)n;
            }
            continue;
        }
#endif
        struct timespec ts = {0, (long)AUDIO_FRAMES * 1000000000L / SR};
        nanosleep(&ts, NULL);
    }
    return NULL;
}

static pthread_t g_audio_tid;
static int g_audio_thread_started;

#ifdef HAVE_SDL
static SDL_AudioDeviceID g_sdl_dev;

static void sdl_audio_cb(void *userdata, Uint8 *stream, int len) {
    (void)userdata;
    pthread_mutex_lock(&g_lock);
    engine_render(&g_engine, (int16_t *)stream, len / 4);
    pthread_mutex_unlock(&g_lock);
}
#endif

static int start_clock_thread(void) {
    if (pthread_create(&g_audio_tid, NULL, audio_thread, NULL) != 0) return -1;
    g_audio_thread_started = 1;
    return 0;
}

/* Tries SDL (which handles PulseAudio/PipeWire/JACK/ALSA/...), then raw ALSA,
 * then a silent clock so the sequencer still runs. Returns 1 with a real
 * device, 0 for the silent clock, -1 on failure. */
static int audio_start(char *driver, size_t cap) {
#ifdef HAVE_SDL
    if (SDL_Init(SDL_INIT_AUDIO) == 0) {
        SDL_AudioSpec want, have;
        memset(&want, 0, sizeof(want));
        want.freq = SR;
        want.format = AUDIO_S16SYS;
        want.channels = 2;
        want.samples = AUDIO_FRAMES;
        want.callback = sdl_audio_cb;
        g_sdl_dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
        if (g_sdl_dev) {
            SDL_PauseAudioDevice(g_sdl_dev, 0);
            const char *name = SDL_GetCurrentAudioDriver();
            snprintf(driver, cap, "SDL/%s", name ? name : "?");
            return 1;
        }
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }
#endif
#ifdef HAVE_ALSA
    if (alsa_open() == 0) {
        if (start_clock_thread() == 0) {
            snprintf(driver, cap, "ALSA");
            return 1;
        }
        snd_pcm_close(g_pcm);
        g_pcm = NULL;
        return -1;
    }
#endif
    if (start_clock_thread() == 0) {
        snprintf(driver, cap, "silent");
        return 0;
    }
    return -1;
}

static void audio_stop(void) {
#ifdef HAVE_SDL
    if (g_sdl_dev) {
        SDL_CloseAudioDevice(g_sdl_dev);
        g_sdl_dev = 0;
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }
#endif
    g_quit = 1;
    if (g_audio_thread_started) pthread_join(g_audio_tid, NULL);
    g_audio_thread_started = 0;
#ifdef HAVE_ALSA
    if (g_pcm) {
        snd_pcm_drain(g_pcm);
        snd_pcm_close(g_pcm);
        g_pcm = NULL;
    }
#endif
}

/* ------------------------------------------------------------------------- */
/* offline rendering / WAV export                                            */
/* ------------------------------------------------------------------------- */

/* Render the song order `loops` times. Returns interleaved stereo floats. */
static float *render_song(const Song *song, const Sample *samples, int loops,
                          int *out_len) {
    Engine *e = malloc(sizeof(Engine));
    if (!e) return NULL;
    memset(e, 0, sizeof(*e));
    e->song = *song;
    for (int i = 0; i < SAMPLE_SLOTS; i++) e->samples[i] = samples[i];
    e->playing = 1;
    e->row_accum = 1.0;

    int rows = 0;
    for (int i = 0; i < song->norder; i++) {
        int pi = song->order[i];
        if (pi >= 0 && pi < song->npatterns) rows += song->patterns[pi].rows;
    }
    if (rows <= 0) rows = 32;
    float row_sec = 60.0f / song->bpm / (float)song->rows_per_beat;
    int total = (int)((float)rows * loops * row_sec * SR_F);
    if (total < 1) total = 1;

    int16_t tmp[AUDIO_FRAMES * 2];
    float *out = malloc((size_t)total * 2 * sizeof(float));
    if (!out) {
        free(e);
        return NULL;
    }
    int done = 0;
    while (done < total) {
        int frames = total - done;
        if (frames > AUDIO_FRAMES) frames = AUDIO_FRAMES;
        engine_render(e, tmp, frames);
        for (int i = 0; i < frames * 2; i++)
            out[(done + i / 2) * 2 + (i & 1)] = (float)tmp[i] / 32767.0f;
        done += frames;
    }
    free(e);
    *out_len = total * 2;
    return out;
}

static int wav_write(const char *path, const float *data, int count) {
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    int frames = count / 2;
    uint32_t data_bytes = (uint32_t)frames * 4;
    uint32_t riff = 36 + data_bytes;
    unsigned char h[44];
    memcpy(h, "RIFF", 4);
    h[4] = (unsigned char)riff; h[5] = (unsigned char)(riff >> 8);
    h[6] = (unsigned char)(riff >> 16); h[7] = (unsigned char)(riff >> 24);
    memcpy(h + 8, "WAVEfmt ", 8);
    h[16] = 16; h[17] = 0; h[18] = 0; h[19] = 0;
    h[20] = 1; h[21] = 0;            /* PCM */
    h[22] = 2; h[23] = 0;            /* stereo */
    uint32_t sr = SR;
    h[24] = (unsigned char)sr; h[25] = (unsigned char)(sr >> 8);
    h[26] = (unsigned char)(sr >> 16); h[27] = (unsigned char)(sr >> 24);
    uint32_t br = SR * 4;
    h[28] = (unsigned char)br; h[29] = (unsigned char)(br >> 8);
    h[30] = (unsigned char)(br >> 16); h[31] = (unsigned char)(br >> 24);
    h[32] = 4; h[33] = 0;            /* block align */
    h[34] = 16; h[35] = 0;           /* bits */
    memcpy(h + 36, "data", 4);
    h[40] = (unsigned char)data_bytes; h[41] = (unsigned char)(data_bytes >> 8);
    h[42] = (unsigned char)(data_bytes >> 16); h[43] = (unsigned char)(data_bytes >> 24);
    fwrite(h, 1, sizeof(h), f);
    for (int i = 0; i < count; i++) {
        float v = clampf(data[i], -1.0f, 1.0f);
        int16_t s = (int16_t)(v * 32767.0f);
        unsigned char b[2] = {(unsigned char)s, (unsigned char)((uint16_t)s >> 8)};
        fwrite(b, 1, 2, f);
    }
    fclose(f);
    return 0;
}

/* ------------------------------------------------------------------------- */
/* application state                                                         */
/* ------------------------------------------------------------------------- */

typedef enum { VIEW_SEQ, VIEW_INST, VIEW_SMPL, VIEW_MIX, VIEW_SCOPE, VIEW_COUNT } View;

static const char *const VIEW_LABELS[VIEW_COUNT] = {
    "F1 SEQ", "F2 INST", "F3 SMPL", "F4 MIX", "F5 SCOPE"
};

typedef struct {
    int track;
    int row;
} Cursor;

typedef enum {
    PARAM_KIND, PARAM_DUTY, PARAM_OCTAVE, PARAM_FINETUNE, PARAM_ENVVOL,
    PARAM_ENVDIR, PARAM_ENVSPD, PARAM_LENGTH, PARAM_SWEEP_SPD, PARAM_SWEEP_AMT,
    PARAM_VIB_DEPTH, PARAM_VIB_RATE, PARAM_VIB_DELAY, PARAM_ARP, PARAM_ARP_SPD,
    PARAM_PAN, PARAM_SAMPLE, PARAM_LOOP, PARAM_WAVE, PARAM_COUNT
} Param;

typedef struct {
    Song song;
    View view;
    Cursor cursor;
    int edit_pattern;
    int sel_inst;
    int sel_sample;
    int sel_track;
    int inst_focus_params;
    int param_cursor;
    int octave;
    int input_active;
    char input_buf[256];
    char message[160];
    int quit;
    char song_path[256];
    int audio_ok;
} App;

static App g_app;

static int param_list(const Instrument *in, Param *out) {
    int n = 0;
    out[n++] = PARAM_KIND;
    out[n++] = PARAM_DUTY;
    out[n++] = PARAM_OCTAVE;
    out[n++] = PARAM_FINETUNE;
    out[n++] = PARAM_ENVVOL;
    out[n++] = PARAM_ENVDIR;
    out[n++] = PARAM_ENVSPD;
    out[n++] = PARAM_LENGTH;
    out[n++] = PARAM_SWEEP_SPD;
    out[n++] = PARAM_SWEEP_AMT;
    out[n++] = PARAM_VIB_DEPTH;
    out[n++] = PARAM_VIB_RATE;
    out[n++] = PARAM_VIB_DELAY;
    out[n++] = PARAM_ARP;
    out[n++] = PARAM_ARP_SPD;
    out[n++] = PARAM_PAN;
    if (in->kind == WK_SAMPLE) {
        out[n++] = PARAM_SAMPLE;
        out[n++] = PARAM_LOOP;
    }
    if (in->kind == WK_WAVE) out[n++] = PARAM_WAVE;
    return n;
}

static Pattern *current_pattern(void) {
    int i = clampi(g_app.edit_pattern, 0, g_app.song.npatterns - 1);
    return &g_app.song.patterns[i];
}

static Instrument *selected_inst(void) {
    return &g_app.song.instruments[clampi(g_app.sel_inst, 0, g_app.song.ninstruments - 1)];
}

static void sync_song(void) {
    engine_set_song(&g_app.song);
}

static void app_message(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_app.message, sizeof(g_app.message), fmt, ap);
    va_end(ap);
}

static void app_preview(int note) {
    engine_preview(selected_inst(), note);
}

static void app_advance_row(void) {
    int rows = current_pattern()->rows;
    g_app.cursor.row = (g_app.cursor.row + 1) % (rows > 0 ? rows : 1);
}

/* ------------------------------------------------------------------------- */
/* keyboard input                                                            */
/* ------------------------------------------------------------------------- */

enum {
    K_NONE = 0, K_UP, K_DOWN, K_LEFT, K_RIGHT, K_ENTER, K_ESC, K_TAB, K_BTAB,
    K_BACKSPACE, K_DELETE, K_PGUP, K_PGDN, K_HOME, K_END,
    K_F1, K_F2, K_F3, K_F4, K_F5, K_F6, K_F7, K_F8,
    K_CHAR, K_CTRL
};

typedef struct {
    int code;
    int ch;
} Key;

static unsigned char g_pending[32];
static int g_pending_head, g_pending_tail;

static void key_unget(unsigned char c) {
    if (g_pending_tail < (int)sizeof(g_pending))
        g_pending[g_pending_tail++] = c;
}

/* Read one byte, waiting up to timeout_ms (-1 = forever). */
static int get_byte(int timeout_ms) {
    if (g_pending_head < g_pending_tail)
        return g_pending[g_pending_head++];
    if (timeout_ms >= 0) {
        fd_set set;
        FD_ZERO(&set);
        FD_SET(0, &set);
        struct timeval tv = {timeout_ms / 1000, (timeout_ms % 1000) * 1000};
        if (select(1, &set, NULL, NULL, &tv) <= 0) return -1;
    }
    unsigned char c;
    ssize_t n = read(0, &c, 1);
    return n == 1 ? (int)c : -1;
}

static Key read_key(void) {
    Key k = {K_NONE, 0};
    int c = get_byte(0);
    if (c < 0) return k;

    if (c == 27) {
        int c2 = get_byte(25);
        if (c2 < 0) { k.code = K_ESC; return k; }
        if (c2 == '[') {
            char params[16];
            int n = 0;
            params[0] = 0;
            for (;;) {
                int b = get_byte(25);
                if (b < 0) { k.code = K_ESC; return k; }
                if (b >= 0x40 && b <= 0x7e) {
                    switch (b) {
                    case 'A': k.code = K_UP; break;
                    case 'B': k.code = K_DOWN; break;
                    case 'C': k.code = K_RIGHT; break;
                    case 'D': k.code = K_LEFT; break;
                    case 'H': k.code = K_HOME; break;
                    case 'F': k.code = K_END; break;
                    case 'Z': k.code = K_BTAB; break;
                    case '~': {
                        int num = atoi(params);
                        switch (num) {
                        case 1: k.code = K_HOME; break;
                        case 2: k.code = K_NONE; break;
                        case 3: k.code = K_DELETE; break;
                        case 4: k.code = K_END; break;
                        case 5: k.code = K_PGUP; break;
                        case 6: k.code = K_PGDN; break;
                        case 11: k.code = K_F1; break;
                        case 12: k.code = K_F2; break;
                        case 13: k.code = K_F3; break;
                        case 14: k.code = K_F4; break;
                        case 15: k.code = K_F5; break;
                        case 17: k.code = K_F6; break;
                        case 18: k.code = K_F7; break;
                        case 19: k.code = K_F8; break;
                        default: k.code = K_NONE; break;
                        }
                        break;
                    }
                    default: k.code = K_NONE; break;
                    }
                    return k;
                }
                if (n < 15) { params[n++] = (char)b; params[n] = 0; }
            }
        } else if (c2 == 'O') {
            int b = get_byte(25);
            switch (b) {
            case 'P': k.code = K_F1; break;
            case 'Q': k.code = K_F2; break;
            case 'R': k.code = K_F3; break;
            case 'S': k.code = K_F4; break;
            case 'A': k.code = K_UP; break;
            case 'B': k.code = K_DOWN; break;
            case 'C': k.code = K_RIGHT; break;
            case 'D': k.code = K_LEFT; break;
            case 'H': k.code = K_HOME; break;
            case 'F': k.code = K_END; break;
            default: k.code = K_NONE; break;
            }
            return k;
        }
        key_unget((unsigned char)c2);
        k.code = K_ESC;
        return k;
    }

    if (c == 13 || c == 10) { k.code = K_ENTER; return k; }
    if (c == 9) { k.code = K_TAB; return k; }
    if (c == 127 || c == 8) { k.code = K_BACKSPACE; return k; }
    if (c >= 1 && c <= 26) { k.code = K_CTRL; k.ch = 'a' + c - 1; return k; }
    if (c < 32) return k;
    k.code = K_CHAR;
    k.ch = c;
    return k;
}

/* QWERTY piano layout, semitone offset from the current octave's C. */
static int piano_semitone(int c) {
    switch (c) {
    case 'z': return 0;
    case 's': return 1;
    case 'x': return 2;
    case 'd': return 3;
    case 'c': return 4;
    case 'v': return 5;
    case 'g': return 6;
    case 'b': return 7;
    case 'h': return 8;
    case 'n': return 9;
    case 'j': return 10;
    case 'm': return 11;
    case 'q': return 12;
    case '2': return 13;
    case 'w': return 14;
    case '3': return 15;
    case 'e': return 16;
    case 'r': return 17;
    case '5': return 18;
    case 't': return 19;
    case '6': return 20;
    case 'y': return 21;
    case '7': return 22;
    case 'u': return 23;
    case 'i': return 24;
    default: return -1;
    }
}

static int piano_note(int c) {
    int semi = piano_semitone(c);
    if (semi < 0) return -1;
    int note = (g_app.octave + 1) * 12 + semi;
    return (note >= 0 && note <= 127) ? note : -1;
}

/* ------------------------------------------------------------------------- */
/* key handling                                                              */
/* ------------------------------------------------------------------------- */

static void adjust_param(int dir) {
    Instrument *in = selected_inst();
    Param params[PARAM_COUNT];
    int n = param_list(in, params);
    if (g_app.param_cursor >= n) g_app.param_cursor = n - 1;
    Param p = params[clampi(g_app.param_cursor, 0, n - 1)];
    float d = (float)dir;

    switch (p) {
    case PARAM_KIND:
        in->kind = (in->kind + dir + WK_COUNT) % WK_COUNT;
        break;
    case PARAM_DUTY:
        in->duty = (in->duty + dir + 4) % 4;
        break;
    case PARAM_OCTAVE:
        in->octave = clampi(in->octave + dir, -3, 3);
        break;
    case PARAM_FINETUNE:
        in->finetune = clampf(in->finetune + d, -24.0f, 24.0f);
        break;
    case PARAM_ENVVOL:
        in->env_initial = clampi(in->env_initial + dir, 0, 15);
        break;
    case PARAM_ENVDIR:
        in->env_dir = in->env_dir < 0 ? 0 : (in->env_dir == 0 ? 1 : -1);
        break;
    case PARAM_ENVSPD:
        in->env_period = clampi(in->env_period + dir, 0, 7);
        break;
    case PARAM_LENGTH:
        in->length = clampi(in->length + dir, 0, 64);
        break;
    case PARAM_SWEEP_SPD:
        in->sweep_period = clampi(in->sweep_period + dir, 0, 7);
        break;
    case PARAM_SWEEP_AMT:
        in->sweep_amount = clampf(in->sweep_amount + d * 0.05f, -1.0f, 1.0f);
        break;
    case PARAM_VIB_DEPTH:
        in->vib_depth = clampf(in->vib_depth + d * 0.02f, 0.0f, 1.0f);
        break;
    case PARAM_VIB_RATE:
        in->vib_rate = clampf(in->vib_rate + d, 0.5f, 15.0f);
        break;
    case PARAM_VIB_DELAY:
        in->vib_delay = clampi(in->vib_delay + dir, 0, 64);
        break;
    case PARAM_ARP: {
        static const int presets[][5] = {
            {1, 0, 0, 0, 0}, {3, 0, 4, 7, 1}, {3, 0, 3, 7, 1},
            {3, 0, 7, 12, 1}, {2, 0, 12, 0, 1}, {4, 0, 4, 7, 11}
        };
        int cur = 0;
        for (int i = 0; i < 6; i++)
            if (presets[i][0] == in->arp_len && presets[i][1] == in->arp[0] &&
                (in->arp_len < 2 || presets[i][2] == in->arp[1]))
                cur = i;
        int next = (cur + dir + 6) % 6;
        in->arp_len = presets[next][0];
        for (int i = 0; i < 4; i++)
            in->arp[i] = i < in->arp_len ? presets[next][i + 1] : 0;
        in->arp_period = presets[next][4];
        break;
    }
    case PARAM_ARP_SPD:
        in->arp_period = clampi(in->arp_period + dir, 0, 15);
        break;
    case PARAM_PAN:
        in->pan = clampf(in->pan + d * 0.1f, -1.0f, 1.0f);
        break;
    case PARAM_SAMPLE:
        in->sample = ((in->sample < 0 ? 0 : in->sample) + dir + SAMPLE_SLOTS) % SAMPLE_SLOTS;
        break;
    case PARAM_LOOP:
        in->loop_sample = !in->loop_sample;
        break;
    case PARAM_WAVE: {
        static const unsigned char presets[6][WAVE_LEN] = {
            {0, 2, 4, 6, 8, 10, 12, 14, 15, 14, 12, 10, 8, 6, 4, 2,
             0, 2, 4, 6, 8, 10, 12, 14, 15, 14, 12, 10, 8, 6, 4, 2},
            {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
             15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0},
            {0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
             0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15},
            {15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0,
             0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15},
            {0, 4, 8, 12, 15, 12, 8, 4, 0, 4, 8, 12, 15, 12, 8, 4,
             0, 6, 10, 14, 15, 10, 6, 2, 0, 6, 10, 14, 15, 10, 6, 2},
            {15, 12, 10, 8, 6, 5, 4, 3, 2, 2, 1, 1, 0, 0, 0, 0,
             15, 12, 10, 8, 6, 5, 4, 3, 2, 2, 1, 1, 0, 0, 0, 0}
        };
        int cur = 0;
        for (int i = 0; i < 6; i++)
            if (!memcmp(presets[i], in->wave, WAVE_LEN)) cur = i;
        int next = (cur + dir + 6) % 6;
        memcpy(in->wave, presets[next], WAVE_LEN);
        break;
    }
    default:
        break;
    }
    sync_song();
}

static void export_wav(void) {
    Sample snap[SAMPLE_SLOTS];
    pthread_mutex_lock(&g_lock);
    memcpy(snap, g_engine.samples, sizeof(snap));
    pthread_mutex_unlock(&g_lock);
    int len = 0;
    float *data = render_song(&g_app.song, snap, 1, &len);
    if (!data) {
        app_message("export failed: out of memory");
        return;
    }
    if (wav_write("chipflip-export.wav", data, len) == 0)
        app_message("exported chipflip-export.wav");
    else
        app_message("export failed: cannot write file");
    free(data);
}

static void handle_key(Key k) {
    if (g_app.input_active) {
        if (k.code == K_ENTER) {
            char err[320];
            if (engine_load_sample(g_app.sel_sample, g_app.input_buf, err, sizeof(err)) == 0)
                app_message("loaded %s into slot %d", g_app.input_buf, g_app.sel_sample);
            else
                app_message("load failed: %s", err);
            g_app.input_active = 0;
        } else if (k.code == K_ESC) {
            g_app.input_active = 0;
        } else if (k.code == K_BACKSPACE) {
            size_t n = strlen(g_app.input_buf);
            if (n) g_app.input_buf[n - 1] = 0;
        } else if (k.code == K_CHAR) {
            size_t n = strlen(g_app.input_buf);
            if (n + 1 < sizeof(g_app.input_buf)) {
                g_app.input_buf[n] = (char)k.ch;
                g_app.input_buf[n + 1] = 0;
            }
        }
        return;
    }

    if (k.code == K_CTRL) {
        switch (k.ch) {
        case 'q':
        case 'c':
            g_app.quit = 1;
            return;
        case 's':
            if (song_save(&g_app.song, g_app.song_path) == 0)
                app_message("saved %s", g_app.song_path);
            else
                app_message("save failed");
            return;
        case 'o': {
            char err[320];
            if (song_load(&g_app.song, g_app.song_path, err, sizeof(err)) == 0) {
                g_app.edit_pattern = 0;
                g_app.cursor.track = 0;
                g_app.cursor.row = 0;
                sync_song();
                app_message("loaded %s", g_app.song_path);
            } else {
                app_message("load failed: %s", err);
            }
            return;
        }
        case 'e':
            export_wav();
            return;
        case 'n': {
            if (g_app.song.npatterns < MAX_PATTERNS) {
                Pattern *p = &g_app.song.patterns[g_app.song.npatterns];
                char name[24];
                snprintf(name, sizeof(name), "PATTERN %X", g_app.song.npatterns);
                pattern_init(p, name, current_pattern()->rows);
                g_app.edit_pattern = g_app.song.npatterns++;
                g_app.cursor.track = 0;
                g_app.cursor.row = 0;
                g_app.song.norder = 0;
                for (int i = 0; i < g_app.song.npatterns; i++)
                    g_app.song.order[g_app.song.norder++] = i;
                sync_song();
            }
            return;
        }
        case 'd': {
            if (g_app.song.npatterns < MAX_PATTERNS) {
                g_app.song.patterns[g_app.song.npatterns] = *current_pattern();
                g_app.edit_pattern = g_app.song.npatterns++;
                g_app.song.norder = 0;
                for (int i = 0; i < g_app.song.npatterns; i++)
                    g_app.song.order[g_app.song.norder++] = i;
                sync_song();
            }
            return;
        }
        case 'x':
            engine_panic();
            return;
        default:
            return;
        }
    }

    switch (k.code) {
    case K_F1: g_app.view = VIEW_SEQ; return;
    case K_F2: g_app.view = VIEW_INST; return;
    case K_F3: g_app.view = VIEW_SMPL; return;
    case K_F4: g_app.view = VIEW_MIX; return;
    case K_F5: g_app.view = VIEW_SCOPE; return;
    case K_ESC:
        engine_note_off();
        return;
    case K_CHAR:
        if (k.ch == ' ') {
            int playing, order, row;
            float level;
            engine_get_status(&playing, &order, &row, &level);
            if (playing) engine_stop();
            else engine_play();
            return;
        }
        break;
    default:
        break;
    }

    switch (g_app.view) {
    case VIEW_SEQ: {
        Pattern *p = current_pattern();
        switch (k.code) {
        case K_UP: g_app.cursor.row = g_app.cursor.row > 0 ? g_app.cursor.row - 1 : 0; break;
        case K_DOWN: g_app.cursor.row = clampi(g_app.cursor.row + 1, 0, p->rows - 1); break;
        case K_LEFT: g_app.cursor.track = g_app.cursor.track > 0 ? g_app.cursor.track - 1 : 0; break;
        case K_RIGHT: g_app.cursor.track = clampi(g_app.cursor.track + 1, 0, g_app.song.ntracks - 1); break;
        case K_PGUP: g_app.cursor.row = clampi(g_app.cursor.row - 8, 0, p->rows - 1); break;
        case K_PGDN: g_app.cursor.row = clampi(g_app.cursor.row + 8, 0, p->rows - 1); break;
        case K_HOME: g_app.cursor.row = 0; break;
        case K_END: g_app.cursor.row = p->rows - 1; break;
        case K_BACKSPACE:
        case K_DELETE: {
            Cell *c = &CELL(p, g_app.cursor.track, g_app.cursor.row);
            cell_clear(c);
            sync_song();
            break;
        }
        case K_F5:
            g_app.song.bpm = clampf(g_app.song.bpm - 5.0f, 40.0f, 300.0f);
            sync_song();
            break;
        case K_F6:
            g_app.song.bpm = clampf(g_app.song.bpm + 5.0f, 40.0f, 300.0f);
            sync_song();
            break;
        case K_F7:
            if (g_app.edit_pattern > 0) g_app.edit_pattern--;
            g_app.cursor.row = clampi(g_app.cursor.row, 0, current_pattern()->rows - 1);
            break;
        case K_F8:
            if (g_app.edit_pattern + 1 < g_app.song.npatterns) g_app.edit_pattern++;
            g_app.cursor.row = clampi(g_app.cursor.row, 0, current_pattern()->rows - 1);
            break;
        case K_CHAR: {
            int ch = k.ch;
            if (ch == '`') {
                CELL(p, g_app.cursor.track, g_app.cursor.row).note = -2;
                app_advance_row();
                sync_song();
            } else if (ch == ',') {
                Cell *c = &CELL(p, g_app.cursor.track, g_app.cursor.row);
                c->vol = (c->vol < 0 ? 15 : c->vol) - 1;
                if (c->vol < 0) c->vol = 0;
                sync_song();
            } else if (ch == '.') {
                Cell *c = &CELL(p, g_app.cursor.track, g_app.cursor.row);
                c->vol = clampi((c->vol < 0 ? 0 : c->vol) + 1, 0, 15);
                sync_song();
            } else if (ch == '[') {
                g_app.sel_inst = g_app.sel_inst > 0 ? g_app.sel_inst - 1 : 0;
            } else if (ch == ']') {
                g_app.sel_inst = clampi(g_app.sel_inst + 1, 0, g_app.song.ninstruments - 1);
            } else if (ch == '-') {
                g_app.octave = clampi(g_app.octave - 1, 0, 8);
            } else if (ch == '=') {
                g_app.octave = clampi(g_app.octave + 1, 0, 8);
            } else {
                int note = piano_note(ch);
                if (note >= 0) {
                    Cell *c = &CELL(p, g_app.cursor.track, g_app.cursor.row);
                    c->note = note;
                    c->inst = g_app.sel_inst;
                    app_preview(note);
                    app_advance_row();
                    sync_song();
                }
            }
            break;
        }
        default: break;
        }
        break;
    }

    case VIEW_INST: {
        Instrument *in = selected_inst();
        Param params[PARAM_COUNT];
        int nparams = param_list(in, params);
        switch (k.code) {
        case K_UP:
            if (g_app.inst_focus_params) g_app.param_cursor = g_app.param_cursor > 0 ? g_app.param_cursor - 1 : 0;
            else g_app.sel_inst = g_app.sel_inst > 0 ? g_app.sel_inst - 1 : 0;
            break;
        case K_DOWN:
            if (g_app.inst_focus_params) g_app.param_cursor = clampi(g_app.param_cursor + 1, 0, nparams - 1);
            else g_app.sel_inst = clampi(g_app.sel_inst + 1, 0, g_app.song.ninstruments - 1);
            break;
        case K_TAB: g_app.inst_focus_params = !g_app.inst_focus_params; break;
        case K_LEFT: if (g_app.inst_focus_params) adjust_param(-1); break;
        case K_RIGHT: if (g_app.inst_focus_params) adjust_param(1); break;
        case K_F6: {
            if (g_app.song.ninstruments < MAX_INSTR) {
                Instrument *ni = &g_app.song.instruments[g_app.song.ninstruments];
                char name[24];
                snprintf(name, sizeof(name), "INST %02X", g_app.song.ninstruments);
                instrument_init(ni, name, WK_SQUARE);
                ni->env_dir = -1;
                g_app.sel_inst = g_app.song.ninstruments++;
                g_app.param_cursor = 0;
                sync_song();
            }
            break;
        }
        case K_F7: {
            if (g_app.song.ninstruments < MAX_INSTR) {
                g_app.song.instruments[g_app.song.ninstruments] = *selected_inst();
                g_app.sel_inst = g_app.song.ninstruments++;
                sync_song();
            }
            break;
        }
        case K_F8:
            if (g_app.song.ninstruments > 1) {
                Instrument *arr = g_app.song.instruments;
                int idx = g_app.sel_inst;
                for (int i = idx; i < g_app.song.ninstruments - 1; i++) arr[i] = arr[i + 1];
                g_app.song.ninstruments--;
                g_app.sel_inst = clampi(g_app.sel_inst, 0, g_app.song.ninstruments - 1);
                g_app.param_cursor = 0;
                sync_song();
            }
            break;
        case K_CHAR: {
            int note = piano_note(k.ch);
            if (note >= 0) app_preview(note);
            break;
        }
        default: break;
        }
        break;
    }

    case VIEW_SMPL:
        switch (k.code) {
        case K_UP: g_app.sel_sample = g_app.sel_sample > 0 ? g_app.sel_sample - 1 : 0; break;
        case K_DOWN: g_app.sel_sample = clampi(g_app.sel_sample + 1, 0, SAMPLE_SLOTS - 1); break;
        case K_CHAR:
            if (k.ch == 'l') {
                g_app.input_active = 1;
                g_app.input_buf[0] = 0;
            } else if (k.ch == 'p') {
                Instrument tmp;
                instrument_init(&tmp, "PREVIEW", WK_SAMPLE);
                tmp.sample = g_app.sel_sample;
                engine_preview(&tmp, 60);
            }
            break;
        case K_ENTER: {
            Instrument tmp;
            instrument_init(&tmp, "PREVIEW", WK_SAMPLE);
            tmp.sample = g_app.sel_sample;
            engine_preview(&tmp, 60);
            break;
        }
        default: break;
        }
        break;

    case VIEW_MIX:
        switch (k.code) {
        case K_UP: g_app.sel_track = g_app.sel_track > 0 ? g_app.sel_track - 1 : 0; break;
        case K_DOWN: g_app.sel_track = clampi(g_app.sel_track + 1, 0, g_app.song.ntracks - 1); break;
        case K_LEFT:
            g_app.song.tracks[g_app.sel_track].volume =
                clampf(g_app.song.tracks[g_app.sel_track].volume - 0.05f, 0.0f, 1.0f);
            sync_song();
            break;
        case K_RIGHT:
            g_app.song.tracks[g_app.sel_track].volume =
                clampf(g_app.song.tracks[g_app.sel_track].volume + 0.05f, 0.0f, 1.0f);
            sync_song();
            break;
        case K_CHAR:
            if (k.ch == 'm') {
                g_app.song.tracks[g_app.sel_track].muted ^= 1;
                sync_song();
            } else if (k.ch == 's') {
                g_app.song.tracks[g_app.sel_track].solo ^= 1;
                sync_song();
            }
            break;
        default: break;
        }
        break;

    case VIEW_SCOPE:
    default:
        break;
    }
}

/* ------------------------------------------------------------------------- */
/* screen buffer                                                             */
/* ------------------------------------------------------------------------- */

#define C_DEF (-1)
#define C_BLACK 0
#define C_RED 1
#define C_GREEN 2
#define C_YELLOW 3
#define C_BLUE 4
#define C_MAGENTA 5
#define C_CYAN 6
#define C_WHITE 7
#define C_DIM 8
#define C_BRED 9
#define C_BGREEN 10
#define C_BYELLOW 11
#define C_BBLUE 12
#define C_BMAGENTA 13
#define C_BCYAN 14
#define C_BWHITE 15

#define COL_FG C_BWHITE
#define COL_DIM C_DIM
#define COL_GREEN C_BGREEN
#define COL_PINK C_BMAGENTA
#define COL_CYAN C_BCYAN
#define COL_AMBER C_BYELLOW
#define COL_RED C_BRED
#define COL_CURSOR_BG C_BLUE

static struct {
    int w, h;
    char *ch;
    signed char *fg;
    signed char *bg;
    char *out;
    size_t outcap;
} g_scr;

static void screen_resize(int w, int h) {
    if (w < 20) w = 20;
    if (h < 8) h = 8;
    if (w == g_scr.w && h == g_scr.h && g_scr.ch) return;
    free(g_scr.ch);
    free(g_scr.fg);
    free(g_scr.bg);
    free(g_scr.out);
    g_scr.w = w;
    g_scr.h = h;
    size_t n = (size_t)w * h;
    g_scr.ch = malloc(n);
    g_scr.fg = malloc(n);
    g_scr.bg = malloc(n);
    g_scr.outcap = n * 24 + 4096;
    g_scr.out = malloc(g_scr.outcap);
}

static void screen_clear(void) {
    size_t n = (size_t)g_scr.w * g_scr.h;
    memset(g_scr.ch, ' ', n);
    memset(g_scr.fg, C_DEF, n);
    memset(g_scr.bg, C_DEF, n);
}

static void put_char(int x, int y, int fg, int bg, char c) {
    if (x < 0 || y < 0 || x >= g_scr.w || y >= g_scr.h) return;
    size_t i = (size_t)y * g_scr.w + x;
    g_scr.ch[i] = c;
    g_scr.fg[i] = (signed char)fg;
    g_scr.bg[i] = (signed char)bg;
}

static int put_text(int x, int y, int fg, int bg, const char *s) {
    int n = 0;
    for (; s[n]; n++) put_char(x + n, y, fg, bg, s[n]);
    return n;
}

static void draw_box(int x, int y, int w, int h, int fg, const char *title) {
    if (w < 2 || h < 2) return;
    for (int i = 1; i < w - 1; i++) {
        put_char(x + i, y, fg, C_DEF, '-');
        put_char(x + i, y + h - 1, fg, C_DEF, '-');
    }
    for (int j = 1; j < h - 1; j++) {
        put_char(x, y + j, fg, C_DEF, '|');
        put_char(x + w - 1, y + j, fg, C_DEF, '|');
    }
    put_char(x, y, fg, C_DEF, '+');
    put_char(x + w - 1, y, fg, C_DEF, '+');
    put_char(x, y + h - 1, fg, C_DEF, '+');
    put_char(x + w - 1, y + h - 1, fg, C_DEF, '+');
    if (title && *title) {
        int len = (int)strlen(title);
        if (len > w - 4) len = w - 4;
        for (int i = 0; i < len; i++)
            put_char(x + 2 + i, y, fg, C_DEF, title[i]);
    }
}

static int fg_code(int c) {
    if (c < 0) return 39;
    if (c < 8) return 30 + c;
    return 90 + (c - 8);
}

static int bg_code(int c) {
    if (c < 0) return 49;
    if (c < 8) return 40 + c;
    return 100 + (c - 8);
}

static void flush_screen(void) {
    size_t o = 0;
    char *out = g_scr.out;
    int cur_fg = -2, cur_bg = -2;
    o += (size_t)snprintf(out + o, g_scr.outcap - o, "\x1b[H");
    for (int y = 0; y < g_scr.h; y++) {
        for (int x = 0; x < g_scr.w; x++) {
            size_t i = (size_t)y * g_scr.w + x;
            int fg = g_scr.fg[i], bg = g_scr.bg[i];
            if (fg != cur_fg || bg != cur_bg) {
                o += (size_t)snprintf(out + o, g_scr.outcap - o, "\x1b[%d;%dm",
                                     fg_code(fg), bg_code(bg));
                cur_fg = fg;
                cur_bg = bg;
            }
            out[o++] = g_scr.ch[i] ? g_scr.ch[i] : ' ';
        }
        o += (size_t)snprintf(out + o, g_scr.outcap - o, "\x1b[0m\r\n");
        cur_fg = cur_bg = -2;
    }
    fwrite(out, 1, o, stdout);
    fflush(stdout);
}

/* ------------------------------------------------------------------------- */
/* terminal                                                                  */
/* ------------------------------------------------------------------------- */

static struct termios g_orig_term;
static int g_term_raw;

static void term_restore(void) {
    if (!g_term_raw) return;
    printf("\x1b[0m\x1b[?25h\x1b[?1049l");
    fflush(stdout);
    tcsetattr(0, TCSAFLUSH, &g_orig_term);
    g_term_raw = 0;
}

static void term_init(void) {
    if (tcgetattr(0, &g_orig_term) != 0) {
        g_orig_term.c_lflag = 0;
    }
    struct termios raw = g_orig_term;
    raw.c_iflag &= ~(IXON | ICRNL | BRKINT | INPCK | ISTRIP);
    raw.c_lflag &= ~(ECHO | ICANON | ISIG | IEXTEN);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    tcsetattr(0, TCSAFLUSH, &raw);
    g_term_raw = 1;
    printf("\x1b[?1049h\x1b[?25l");
    fflush(stdout);
}

static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec / 1e6;
}

static void get_term_size(int *w, int *h) {
    struct winsize ws;
    if (ioctl(1, TIOCGWINSZ, &ws) == 0 && ws.ws_col > 0 && ws.ws_row > 0) {
        *w = ws.ws_col;
        *h = ws.ws_row;
    } else {
        *w = 80;
        *h = 24;
    }
}

static void on_signal(int sig) {
    (void)sig;
    g_quit = 1;
    g_app.quit = 1;
}

/* ------------------------------------------------------------------------- */
/* drawing helpers                                                           */
/* ------------------------------------------------------------------------- */

static void draw_plot(int x, int y, int w, int h, const float *samples, int n,
                      int fg) {
    if (w <= 0 || h <= 0 || n <= 0) return;
    for (int i = 1; i < w - 1; i++) put_char(x + i, y + h / 2, C_DIM, C_DEF, '.');
    for (int col = 0; col < w; col++) {
        int idx = (int)((long)col * n / w);
        if (idx >= n) idx = n - 1;
        float v = clampf(samples[idx], -1.0f, 1.0f);
        int row = (int)((1.0f - (v + 1.0f) * 0.5f) * (h - 1));
        put_char(x + col, y + clampi(row, 0, h - 1), fg, C_DEF, '*');
    }
}

static void draw_song_view(int x, int y, int w, int h, int *view_h) {
    if (h < 4) return;
    Pattern *p = current_pattern();
    char title[80];
    snprintf(title, sizeof(title), " PATTERN %02X: %s (%d rows) ",
             g_app.edit_pattern, p->name, p->rows);
    draw_box(x, y, w, h, COL_DIM, title);
    *view_h = h;

    int inner_w = w - 2;
    int row_y = y + 1;
    int visible = h - 2;
    if (visible <= 0) return;

    int track_w = 9;
    int max_tracks = (inner_w - 4) / track_w;
    if (max_tracks < 1) max_tracks = 1;
    if (max_tracks > g_app.song.ntracks) max_tracks = g_app.song.ntracks;

    int hx = x + 1;
    put_text(hx, row_y, COL_DIM, C_DEF, "   ");
    hx += 3;
    for (int t = 0; t < max_tracks; t++) {
        char nm[10];
        snprintf(nm, sizeof(nm), "%-8.8s", g_app.song.tracks[t].name);
        put_text(hx, row_y, t == g_app.cursor.track ? COL_AMBER : COL_DIM, C_DEF, nm);
        put_char(hx + 8, row_y, COL_DIM, C_DEF, '|');
        hx += track_w;
    }

    int rows_area = visible - 1;
    if (rows_area <= 0) return;
    int offset = g_app.cursor.row - rows_area / 2;
    if (offset > p->rows - rows_area) offset = p->rows - rows_area;
    if (offset < 0) offset = 0;

    int playing, order, prow;
    float level;
    engine_get_status(&playing, &order, &prow, &level);

    for (int i = 0; i < rows_area; i++) {
        int row = offset + i;
        if (row >= p->rows) break;
        int yy = row_y + 1 + i;
        int beat = (row % (g_app.song.rows_per_beat > 0 ? g_app.song.rows_per_beat : 4)) == 0;
        char rn[16];
        snprintf(rn, sizeof(rn), "%02X", row);
        put_text(x + 1, yy, beat ? COL_AMBER : COL_DIM, C_DEF, rn);
        put_char(x + 3, yy, COL_DIM, C_DEF, '|');

        for (int t = 0; t < max_tracks; t++) {
            Cell *c = &CELL(p, t, row);
            int cx = x + 4 + t * track_w;
            int cursor = (row == g_app.cursor.row && t == g_app.cursor.track);
            int playing_row = playing && row == prow;
            int bg = cursor ? COL_CURSOR_BG : (playing_row ? C_GREEN : C_DEF);
            int fg = cursor ? C_BWHITE : (playing_row ? C_BLACK : COL_FG);

            char note[5];
            if (c->note >= 0) {
                note_name(c->note, note);
            } else if (c->note == -2) {
                str_copy(note, 5, "OFF");
            } else {
                str_copy(note, 5, "---");
            }
            char inst[4], vol[3];
            if (c->inst >= 0) snprintf(inst, sizeof(inst), "%02X", (unsigned)c->inst & 0xffu);
            else str_copy(inst, sizeof(inst), "..");
            if (c->vol >= 0) snprintf(vol, sizeof(vol), "%X", (unsigned)clampi(c->vol, 0, 15));
            else str_copy(vol, sizeof(vol), ".");

            int nfg = fg;
            if (!cursor && !playing_row)
                nfg = c->note >= 0 ? COL_GREEN : (c->note == -2 ? COL_RED : COL_DIM);
            put_text(cx, yy, nfg, bg, note);
            put_text(cx + 4, yy, cursor || playing_row ? fg : COL_CYAN, bg, inst);
            put_text(cx + 6, yy, cursor || playing_row ? fg : COL_PINK, bg, vol);
            put_text(cx + 7, yy, COL_DIM, C_DEF, "|");
        }
    }
}

static const char *param_label(Param p) {
    switch (p) {
    case PARAM_KIND: return "KIND";
    case PARAM_DUTY: return "DUTY";
    case PARAM_OCTAVE: return "OCTAVE";
    case PARAM_FINETUNE: return "FINETUNE";
    case PARAM_ENVVOL: return "ENV VOL";
    case PARAM_ENVDIR: return "ENV DIR";
    case PARAM_ENVSPD: return "ENV SPEED";
    case PARAM_LENGTH: return "LENGTH";
    case PARAM_SWEEP_SPD: return "SWEEP SPD";
    case PARAM_SWEEP_AMT: return "SWEEP AMT";
    case PARAM_VIB_DEPTH: return "VIB DEPTH";
    case PARAM_VIB_RATE: return "VIB RATE";
    case PARAM_VIB_DELAY: return "VIB DELAY";
    case PARAM_ARP: return "ARPEGGIO";
    case PARAM_ARP_SPD: return "ARP SPEED";
    case PARAM_PAN: return "PAN";
    case PARAM_SAMPLE: return "SAMPLE";
    case PARAM_LOOP: return "LOOP";
    case PARAM_WAVE: return "WAVE";
    default: return "?";
    }
}

static void param_value(const Instrument *in, Param p, char *buf, size_t cap) {
    switch (p) {
    case PARAM_KIND: snprintf(buf, cap, "%s", WAVE_KIND_NAMES[in->kind]); break;
    case PARAM_DUTY: snprintf(buf, cap, "%d%% (%d)", (int)(DUTY[in->duty & 3] * 100), in->duty); break;
    case PARAM_OCTAVE: snprintf(buf, cap, "%+d", in->octave); break;
    case PARAM_FINETUNE: snprintf(buf, cap, "%+.1f st", in->finetune); break;
    case PARAM_ENVVOL: snprintf(buf, cap, "%d", in->env_initial); break;
    case PARAM_ENVDIR: snprintf(buf, cap, "%s", in->env_dir < 0 ? "DOWN" : (in->env_dir == 0 ? "HOLD" : "UP")); break;
    case PARAM_ENVSPD: snprintf(buf, cap, "%d", in->env_period); break;
    case PARAM_LENGTH:
        if (in->length == 0) snprintf(buf, cap, "HOLD");
        else snprintf(buf, cap, "%d ticks", in->length);
        break;
    case PARAM_SWEEP_SPD: snprintf(buf, cap, "%d", in->sweep_period); break;
    case PARAM_SWEEP_AMT: snprintf(buf, cap, "%+.2f st", in->sweep_amount); break;
    case PARAM_VIB_DEPTH: snprintf(buf, cap, "%.2f st", in->vib_depth); break;
    case PARAM_VIB_RATE: snprintf(buf, cap, "%.1f Hz", in->vib_rate); break;
    case PARAM_VIB_DELAY: snprintf(buf, cap, "%d", in->vib_delay); break;
    case PARAM_ARP:
        if (in->arp_len <= 1) snprintf(buf, cap, "OFF");
        else {
            int o = 0;
            for (int i = 0; i < in->arp_len && o < (int)cap; i++)
                o += snprintf(buf + o, cap - o, "%s%+d", i ? " " : "", in->arp[i]);
        }
        break;
    case PARAM_ARP_SPD: snprintf(buf, cap, "%d", in->arp_period); break;
    case PARAM_PAN: snprintf(buf, cap, "%+.2f", in->pan); break;
    case PARAM_SAMPLE: {
        Sample s;
        engine_get_sample(clampi(in->sample, 0, SAMPLE_SLOTS - 1), &s);
        snprintf(buf, cap, "%02X %s", in->sample < 0 ? 0 : in->sample, s.name);
        break;
    }
    case PARAM_LOOP: snprintf(buf, cap, "%s", in->loop_sample ? "ON" : "OFF"); break;
    case PARAM_WAVE: snprintf(buf, cap, "PRESET"); break;
    default: snprintf(buf, cap, "?"); break;
    }
}

static void draw_instrument_view(int x, int y, int w, int h) {
    int left_w = 28;
    if (left_w > w - 20) left_w = w / 3;
    if (left_w < 16) left_w = 16;

    draw_box(x, y, left_w, h, COL_DIM, " INSTRUMENTS ");
    int list_h = h - 2;
    int off = g_app.sel_inst - list_h / 2;
    if (off > g_app.song.ninstruments - list_h) off = g_app.song.ninstruments - list_h;
    if (off < 0) off = 0;
    for (int i = 0; i < list_h && off + i < g_app.song.ninstruments; i++) {
        int idx = off + i;
        int sel = idx == g_app.sel_inst;
        char line[40];
        snprintf(line, sizeof(line), "%02X %-20.20s", idx, g_app.song.instruments[idx].name);
        put_text(x + 1, y + 1 + i, sel ? C_BLACK : COL_FG, sel ? C_BGREEN : C_DEF, line);
    }

    int rx = x + left_w;
    int rw = w - left_w;
    if (rw < 10) return;
    Instrument *in = selected_inst();

    draw_box(rx, y, rw, 3, COL_DIM, " EDITOR ");
    {
        char line[160];
        const char *dir = in->env_dir < 0 ? "v" : (in->env_dir == 0 ? "=" : "^");
        snprintf(line, sizeof(line), "%02X %-16.16s %-8s ENV %d%s%d",
                 g_app.sel_inst, in->name, WAVE_KIND_NAMES[in->kind],
                 in->env_initial, dir, in->env_period);
        put_text(rx + 1, y + 1, COL_PINK, C_DEF, line);
    }

    int wy = y + 3;
    int wh = 7;
    if (wy + wh + 4 > y + h) wh = y + h - wy - 4;
    if (wh < 3) wh = 3;
    draw_box(rx, wy, rw, wh, COL_DIM, " WAVEFORM ");
    float preview[256];
    int pn = 0;
    if (in->kind == WK_SAMPLE) {
        Sample s;
        engine_get_sample(clampi(in->sample, 0, SAMPLE_SLOTS - 1), &s);
        if (s.data && s.len > 0) {
            pn = 256;
            for (int i = 0; i < pn; i++) {
                int si = (int)((long)i * s.len / pn);
                preview[i] = s.data[si];
            }
        }
    } else {
        pn = 256;
        unsigned lfsr = 0x7fff;
        for (int i = 0; i < pn; i++) {
            float ph = (float)i / pn * 2.0f;
            ph -= floorf(ph);
            if (in->kind == WK_NOISE) step_noise(&lfsr);
            preview[i] = osc_sample(in->kind, in->duty, ph, in->wave, lfsr);
        }
    }
    draw_plot(rx + 1, wy + 1, rw - 2, wh - 2, preview, pn, COL_GREEN);

    int py = wy + wh;
    int ph = y + h - py;
    if (ph < 3) return;
    draw_box(rx, py, rw, ph, COL_DIM,
             g_app.inst_focus_params ? " PARAMETERS - editing " : " PARAMETERS - TAB to edit ");
    Param params[PARAM_COUNT];
    int np = param_list(in, params);
    int vis = ph - 2;
    int poff = g_app.param_cursor - vis / 2;
    if (poff > np - vis) poff = np - vis;
    if (poff < 0) poff = 0;
    for (int i = 0; i < vis && poff + i < np; i++) {
        Param p = params[poff + i];
        int sel = (poff + i) == g_app.param_cursor && g_app.inst_focus_params;
        char val[80];
        param_value(in, p, val, sizeof(val));
        put_text(rx + 1, py + 1 + i, COL_DIM, C_DEF, param_label(p));
        put_text(rx + 12, py + 1 + i, sel ? C_BLACK : COL_FG,
                 sel ? C_BGREEN : C_DEF, val);
    }
}

static void draw_sampler_view(int x, int y, int w, int h) {
    int top_h = h - 3;
    if (top_h < 4) top_h = h;
    int left_w = 34;
    if (left_w > w - 20) left_w = w / 2;

    draw_box(x, y, left_w, top_h, COL_DIM, " SAMPLE BANK ");
    int list_h = top_h - 2;
    int off = g_app.sel_sample - list_h / 2;
    if (off > SAMPLE_SLOTS - list_h) off = SAMPLE_SLOTS - list_h;
    if (off < 0) off = 0;
    for (int i = 0; i < list_h && off + i < SAMPLE_SLOTS; i++) {
        int idx = off + i;
        Sample s;
        engine_get_sample(idx, &s);
        int sel = idx == g_app.sel_sample;
        char line[48];
        snprintf(line, sizeof(line), "%02X %-12.12s %6.2fs", idx, s.name,
                 (float)s.len / SR_F);
        int fg = sel ? C_BLACK : (s.data ? COL_FG : COL_DIM);
        put_text(x + 1, y + 1 + i, fg, sel ? C_BGREEN : C_DEF, line);
    }

    int rx = x + left_w;
    int rw = w - left_w;
    if (rw < 12 || top_h < 4) return;

    Sample s;
    engine_get_sample(g_app.sel_sample, &s);
    draw_box(rx, y, rw, 4, COL_DIM, " SLOT ");
    char line[160];
    snprintf(line, sizeof(line), "%02X %s", g_app.sel_sample, s.name);
    put_text(rx + 1, y + 1, COL_PINK, C_DEF, line);
    snprintf(line, sizeof(line), "%d samples  %.2fs", s.len, (float)s.len / SR_F);
    put_text(rx + 1, y + 2, COL_CYAN, C_DEF, line);

    int wy = y + 4;
    int wh = top_h - 4;
    if (wh >= 3) {
        draw_box(rx, wy, rw, wh, COL_DIM, " WAVEFORM ");
        int n = 256;
        if (s.data && s.len < n) n = s.len;
        if (s.data && n > 0) {
            float *tmp = malloc((size_t)n * sizeof(float));
            if (tmp) {
                for (int i = 0; i < n; i++) tmp[i] = s.data[(int)((long)i * s.len / n)];
                draw_plot(rx + 1, wy + 1, rw - 2, wh - 2, tmp, n, COL_CYAN);
                free(tmp);
            }
        }
    }

    if (h >= 3) {
        int by = y + h - 3;
        draw_box(x, by, w, 3, COL_DIM, NULL);
        if (g_app.input_active) {
            put_text(x + 1, by + 1, COL_AMBER, C_DEF, "WAV PATH: ");
            put_text(x + 11, by + 1, COL_FG, C_DEF, g_app.input_buf);
            put_text(x + 11 + (int)strlen(g_app.input_buf), by + 1, COL_GREEN, C_DEF, "_");
            put_text(x + 12 + (int)strlen(g_app.input_buf), by + 1, COL_DIM, C_DEF,
                     "  (ENTER load, ESC cancel)");
        } else {
            put_text(x + 1, by + 1, COL_DIM, C_DEF,
                     "l = load WAV into slot, p/ENTER = preview, UP/DOWN = select slot");
        }
    }
}

static void draw_mixer_view(int x, int y, int w, int h) {
    draw_box(x, y, w, h, COL_DIM, " MIXER - UP/DOWN track, LEFT/RIGHT volume, m mute, s solo ");
    for (int i = 0; i < g_app.song.ntracks && i < h - 2; i++) {
        Track *t = &g_app.song.tracks[i];
        int sel = i == g_app.sel_track;
        int bg = sel ? C_BGREEN : C_DEF;
        int fg = sel ? C_BLACK : COL_FG;
        char line[80];
        snprintf(line, sizeof(line), "%02X %-6.6s ", i, t->name);
        put_text(x + 1, y + 1 + i, fg, bg, line);
        int bx = x + 11;
        int bars = (int)(t->volume * 16.0f + 0.5f);
        for (int b = 0; b < 16; b++)
            put_char(bx + b, y + 1 + i, sel ? C_BLACK : (b < bars ? COL_GREEN : COL_DIM),
                     bg, b < bars ? '#' : '-');
        snprintf(line, sizeof(line), " %3.0f%%", t->volume * 100.0f);
        put_text(bx + 16, y + 1 + i, sel ? C_BLACK : COL_CYAN, bg, line);
        if (t->muted) put_text(bx + 24, y + 1 + i, COL_RED, bg, "MUTE");
        if (t->solo) put_text(bx + 29, y + 1 + i, COL_AMBER, bg, "SOLO");
    }
}

static void spectrum(const float *s, int n, int bins, float *out) {
    int m = n < 256 ? n : 256;
    if (m < 8) {
        for (int i = 0; i < bins; i++) out[i] = 0.0f;
        return;
    }
    const float *p = s + (n - m);
    for (int b = 0; b < bins; b++) {
        float t = bins > 1 ? (float)b / (float)(bins - 1) : 0.0f;
        float freq = 40.0f * powf(10000.0f / 40.0f, t);
        float coeff = 2.0f * cosf(TAU_F * freq / SR_F);
        float q1 = 0.0f, q2 = 0.0f;
        for (int i = 0; i < m; i++) {
            float q0 = coeff * q1 - q2 + p[i];
            q2 = q1;
            q1 = q0;
        }
        float mag = q1 * q1 + q2 * q2 - coeff * q1 * q2;
        out[b] = mag > 0.0f ? sqrtf(mag) / (float)m : 0.0f;
    }
    float mx = 0.0f;
    for (int i = 0; i < bins; i++) if (out[i] > mx) mx = out[i];
    if (mx < 1e-5f) mx = 1e-5f;
    for (int i = 0; i < bins; i++) out[i] = clampf(out[i] / mx, 0.0f, 1.0f);
}

static void draw_scope_view(int x, int y, int w, int h) {
    static float samples[SCOPE_LEN];
    int n = engine_scope_read(samples, SCOPE_LEN);
    int top_h = h * 2 / 3;
    if (top_h < 5) top_h = h - 10;
    if (top_h < 4) top_h = h;

    draw_box(x, y, w, top_h, COL_DIM, " OSCILLOSCOPE ");
    if (n > 0) draw_plot(x + 1, y + 1, w - 2, top_h - 2, samples, n, COL_GREEN);
    else put_text(x + 2, y + 1, COL_DIM, C_DEF, "no signal yet - press SPACE to play");

    int sh = h - top_h;
    if (sh >= 4) {
        draw_box(x, y + top_h, w, sh, COL_DIM, " SPECTRUM ");
        int bins = (w - 2) < 64 ? (w - 2) : 64;
        if (bins < 4) return;
        float spec[64];
        spectrum(samples, n, bins, spec);
        int plot_h = sh - 2;
        for (int row = 0; row < plot_h; row++) {
            for (int b = 0; b < bins; b++) {
                int level = (int)(spec[b] * (float)plot_h + 0.5f);
                if (plot_h - row <= level)
                    put_char(x + 1 + b, y + top_h + 1 + row, COL_CYAN, C_DEF, '#');
            }
        }
    }
}

static void draw_header(int w, int *y) {
    draw_box(0, *y, w, 4, COL_DIM, " CHIPFLIP ESYNTH ");
    int yy = *y + 1;
    int x = 2;

    x += put_text(x, yy, COL_FG, C_DEF, g_app.song.title);
    x += put_text(x, yy, COL_DIM, C_DEF, "  ");

    int playing, order, row;
    float level;
    engine_get_status(&playing, &order, &row, &level);
    x += put_text(x, yy, playing ? COL_GREEN : COL_RED, C_DEF, playing ? "> PLAY" : "# STOP");
    x += put_text(x, yy, COL_DIM, C_DEF, "  ");

    char tmp[80];
    snprintf(tmp, sizeof(tmp), "BPM %3d", (int)(g_app.song.bpm + 0.5f));
    x += put_text(x, yy, COL_AMBER, C_DEF, tmp);
    snprintf(tmp, sizeof(tmp), "  ROW %02X", row);
    x += put_text(x, yy, COL_CYAN, C_DEF, tmp);
    put_text(x, yy, COL_DIM, C_DEF, "  VOL ");
    x += 6;
    int bars = (int)(sqrtf(clampf(level, 0.0f, 1.0f)) * 14.0f + 0.5f);
    for (int i = 0; i < 14; i++)
        put_char(x + i, yy, i < bars ? COL_GREEN : COL_DIM, C_DEF, i < bars ? '#' : '-');

    yy++;
    x = 2;
    for (int v = 0; v < VIEW_COUNT; v++) {
        int cur = (int)g_app.view == v;
        char tab[24];
        snprintf(tab, sizeof(tab), " %s ", VIEW_LABELS[v]);
        put_text(x, yy, cur ? C_BLACK : COL_DIM, cur ? C_BGREEN : C_DEF, tab);
        x += (int)strlen(tab) + 1;
    }
    *y += 4;
}

static void draw_footer(int w, int y, int h) {
    const char *help = "";
    switch (g_app.view) {
    case VIEW_SEQ:
        help = "ARROWS move | NOTE KEYS write | BKSP clear | ` off | , . vol | [ ] inst | - = octave | F5/F6 tempo | F7/F8 pattern | CTRL+N/D new/dup | SPACE play | CTRL+S/O save/load | CTRL+E export | CTRL+Q quit";
        break;
    case VIEW_INST:
        help = "UP/DOWN select | TAB params | LEFT/RIGHT edit | NOTE KEYS preview | F6 new | F7 duplicate | F8 delete";
        break;
    case VIEW_SMPL:
        help = "UP/DOWN slot | l load wav | p/ENTER preview";
        break;
    case VIEW_MIX:
        help = "UP/DOWN track | LEFT/RIGHT volume | m mute | s solo";
        break;
    case VIEW_SCOPE:
        help = "SPACE start/stop";
        break;
    default:
        break;
    }
    char line[512];
    if (g_app.message[0]) snprintf(line, sizeof(line), "%s  |  %s", g_app.message, help);
    else snprintf(line, sizeof(line), "%s", help);

    int shown = 0;
    int len = (int)strlen(line);
    for (int i = 0; i < len && shown < h * w; i += w) {
        char chunk[512];
        int take = len - i < w ? len - i : w;
        memcpy(chunk, line + i, (size_t)take);
        chunk[take] = 0;
        put_text(0, y + shown, COL_DIM, C_DEF, chunk);
        shown++;
    }
}

static void draw_ui(int w, int h) {
    screen_clear();
    int y = 0;
    draw_header(w, &y);
    int body_h = h - y - 2;
    if (body_h < 3) body_h = 3;
    switch (g_app.view) {
    case VIEW_SEQ: {
        int vh = 0;
        draw_song_view(0, y, w, body_h, &vh);
        break;
    }
    case VIEW_INST: draw_instrument_view(0, y, w, body_h); break;
    case VIEW_SMPL: draw_sampler_view(0, y, w, body_h); break;
    case VIEW_MIX: draw_mixer_view(0, y, w, body_h); break;
    case VIEW_SCOPE: draw_scope_view(0, y, w, body_h); break;
    default: break;
    }
    draw_footer(w, h - 2, 2);
}

/* ------------------------------------------------------------------------- */
/* main                                                                      */
/* ------------------------------------------------------------------------- */

int main(void) {
    memset(&g_app, 0, sizeof(g_app));
    song_init_demo(&g_app.song);
    g_app.view = VIEW_SEQ;
    g_app.octave = 4;
    g_app.sel_inst = 2;
    str_copy(g_app.song_path, sizeof(g_app.song_path), "chipflip-song.json");
    str_copy(g_app.message, sizeof(g_app.message), "welcome to chipflip esynth");

    memset(&g_engine, 0, sizeof(g_engine));
    g_engine.song = g_app.song;
    g_engine.row_accum = 1.0;
    engine_init_samples();

    char driver[64] = "?";
    int audio = audio_start(driver, sizeof(driver));
    g_app.audio_ok = audio;
    if (audio == 1) app_message("audio: %s", driver);
    else app_message(audio == 0 ? "no audio device - running silent"
                                : "audio failed - running silent");

    term_init();
    atexit(term_restore);
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    int term_w = 0, term_h = 0;
    get_term_size(&term_w, &term_h);
    screen_resize(term_w, term_h);

    int dirty = 1;
    double last_draw = 0.0;
    while (!g_app.quit) {
        fd_set set;
        FD_ZERO(&set);
        FD_SET(0, &set);
        struct timeval tv = {0, 16000};
        if (select(1, &set, NULL, NULL, &tv) > 0) {
            for (;;) {
                Key k = read_key();
                if (k.code == K_NONE) break;
                handle_key(k);
                dirty = 1;
                if (g_app.quit) break;
            }
        }

        int playing, order, row;
        float level;
        engine_get_status(&playing, &order, &row, &level);
        double now = now_ms();
        if (dirty || (playing && now - last_draw >= 33.0)) {
            int w, h;
            get_term_size(&w, &h);
            screen_resize(w, h);
            draw_ui(g_scr.w, g_scr.h);
            flush_screen();
            last_draw = now;
            dirty = 0;
        }
    }

    audio_stop();
    term_restore();
    for (int i = 0; i < SAMPLE_SLOTS; i++) free(g_engine.samples[i].data);
    free_retired_samples();
    free(g_scr.ch);
    free(g_scr.fg);
    free(g_scr.bg);
    free(g_scr.out);
    return 0;
}
