/*
 * Phase noise mode (CONFIG -> MODE -> PHASE NOISE, or "mode pn").
 *
 * Displays L(f) = S_phi(f)/2 of the B-A phase in dBc/Hz against log offset
 * frequency, 0.1 Hz .. 1 kHz.  Both mixers share the si5351 LO and both ADC
 * channels share the codec clock, so their noise cancels in B-A: what is left
 * is DUT + REF + the instrument's own residual (mixers, ADC).
 *
 * Pipeline
 *  ISR    Each 1 ms DSP block is split into PN_SUB sub-blocks (unwindowed
 *         table), giving a B-A phase point at PN_RATE0 = 4 kHz.  The phase is
 *         unwrapped in fixed point (2^32 per cycle) - an int32 difference is the
 *         wrapped increment - and the mean beat, estimated over the first
 *         PN_SETTLE points, is removed so the residual stays small.  A chain of
 *         CIC2 decimate-by-10 stages in modular uint64 arithmetic (exact, wrap
 *         safe) produces 4 kHz, 400 Hz, 40 Hz and 4 Hz streams.  Each stage fills
 *         a PN_N point frame, stored as float relative to its first sample.
 *  Thread Full frames are detrended (least squares line), Hann windowed, zero
 *         padded into the 1024 point FFT in spi_buffer, and the power is
 *         averaged into log-spaced display bins after dividing out the known
 *         CIC droop.  Each stage serves exactly one decade,
 *         [fs/40, fs/4].  Averaging is in linear power: averaging dB reads low.
 *
 * Memory: the frames and results overlay measured[], which this mode does not
 * otherwise use.  spi_buffer is only borrowed for the FFT, in Thread1.
 */
#include <string.h>
#include "ch.h"
#include "hal.h"
#include "nanovna.h"

#ifdef __PHASE_NOISE__

#define PN_SUB_LEN   (AUDIO_SAMPLES_COUNT / PN_SUB)    // 48 samples per phase point
#define PN_RATE0     (AUDIO_ADC_FREQ / PN_SUB_LEN)     // 4000 Hz
#define PN_STAGES    4                                 // one decade each
#define PN_R         10                                // decimation per stage
#define PN_N         512                               // points per frame
#define PN_DECADES   PN_STAGES
#define PN_FSTART    (PN_RATE0 / 40.0f / 1000.0f)      // 0.1 Hz: stage 3 at fs/40
#define PN_SETTLE    (PN_RATE0 / 2)                    // 0.5 s to estimate the beat
#define PN_NO_FLOOR  INT16_MIN
#define PN_TO_RAD    (2.0f * VNA_PI / 4294967296.0f)
// |vector| of a full scale tone: 32768 * table amplitude 0x7ff0 * 192/2, in dB
#define PN_FS_DB     220.26f
#define LN10         2.302585093f

_Static_assert(AUDIO_SAMPLES_COUNT % PN_SUB == 0, "sub-blocks must tile the block");
_Static_assert(2 * PN_N <= FFT_SIZE, "frame must fit the FFT with zero padding");

typedef struct {
  float   frame[PN_STAGES][PN_N];     // filled by the ISR
  float   psd[SWEEP_POINTS_MAX];      // summed L(f), linear, per display bin
  int16_t floor[SWEEP_POINTS_MAX];    // stored residual floor, 0.01 dB
} pn_work_t;
_Static_assert(sizeof(pn_work_t) <= sizeof(measured), "phase noise work area exceeds measured[]");
#define PN ((pn_work_t *)measured)

// ---- ISR state ------------------------------------------------------------
static uint32_t last_q;               // last B-A phase, 2^32 per cycle
static int64_t  resid;                // unwrapped phase minus the beat
static int32_t  beat;                 // removed increment per point
static int64_t  beat_sum;
static uint16_t settle;
static uint64_t cic[PN_STAGES][4];    // [k] feeds stage k: 2 integrators, 2 comb delays
static uint8_t  dec_cnt[PN_STAGES];
static uint16_t widx[PN_STAGES];      // frame fill position
static int64_t  fref[PN_STAGES];      // first sample of the frame being filled
static volatile uint8_t full[PN_STAGES];
static volatile uint8_t reset_req;
static float    lvl[2];               // smoothed |vector|^2, ref and sig

// ---- Thread state ---------------------------------------------------------
static uint16_t frames[PN_STAGES];    // frames averaged into psd[]
static uint16_t points;               // sweep_points the bins were laid out for
static bool     floor_ok;
static trace_t  saved_trace[TRACES_MAX];
static int8_t   saved_current;
static uint16_t saved_marker;         // index of marker 1, parked at 100 Hz in this mode

static void isr_reset(void)
{
  settle   = PN_SETTLE + 1;           // +1: the first increment has no predecessor
  beat_sum = 0;
  resid    = 0;
  memset(cic, 0, sizeof(cic));
  memset(dec_cnt, 0, sizeof(dec_cnt));
  memset(widx, 0, sizeof(widx));
  for (int k = 0; k < PN_STAGES; k++) full[k] = 0;
}

// Feed one residual point into stage 0 and down the decimation chain
static void push(int64_t x)
{
  int k = 0;
  for (;;) {
    if (!full[k]) {                   // frame owned by the thread until it clears this
      uint16_t n = widx[k];
      if (n == 0) fref[k] = x;
      PN->frame[k][n] = (float)(x - fref[k]) * PN_TO_RAD;
      if (++n == PN_N) { n = 0; full[k] = 1; }
      widx[k] = n;
    }
    if (++k == PN_STAGES) return;
    uint64_t *s = cic[k];
    s[0] += (uint64_t)x;
    s[1] += s[0];
    if (++dec_cnt[k] < PN_R) return;
    dec_cnt[k] = 0;
    uint64_t c1 = s[1] - s[2]; s[2] = s[1];
    uint64_t c2 = c1   - s[3]; s[3] = c1;
    x = (int64_t)c2 / (PN_R * PN_R);
  }
}

void pn_isr(const audio_sample_t *capture)
{
  float v[PN_SUB][4];
  if (reset_req) { isr_reset(); reset_req = 0; }
  dsp_process_sub(capture, v);
  float rc = 0, rs = 0, sc = 0, ss = 0;
  for (int k = 0; k < PN_SUB; k++) {
    rc += v[k][0]; rs += v[k][1]; sc += v[k][2]; ss += v[k][3];
    // angle of samp * conj(ref)
    float re = v[k][2] * v[k][0] + v[k][3] * v[k][1];
    float im = v[k][3] * v[k][0] - v[k][2] * v[k][1];
    uint32_t q = (uint32_t)(int64_t)(vna_atan2f(im, re) * (4294967296.0f / (2.0f * VNA_PI)));
    int32_t  d = (int32_t)(q - last_q);
    last_q = q;
    if (settle) {
      if (settle <= PN_SETTLE) beat_sum += d;
      if (--settle == 0) beat = (int32_t)(beat_sum / PN_SETTLE);
      continue;
    }
    resid += d - beat;
    push(resid);
  }
  // The table is continuous over the block, so the sub-block vectors add up
  lvl[0] += (rc * rc + rs * rs - lvl[0]) * (1.0f / 64);
  lvl[1] += (sc * sc + ss * ss - lvl[1]) * (1.0f / 64);
}

// ---- Display bins ---------------------------------------------------------
float pn_freq(int i)
{
  return PN_FSTART * vna_expf(LN10 * PN_DECADES * i / (sweep_points - 1));
}

static float stage_rate(int k)
{
  float fs = PN_RATE0;
  while (k--) fs *= 1.0f / PN_R;
  return fs;
}

// Fastest stage with fs/40 <= f
static int stage_of(float f)
{
  int k = 0;
  float thr = PN_RATE0 / 40.0f;
  while (k < PN_STAGES - 1 && f * 1.0001f < thr) { k++; thr *= 1.0f / PN_R; }
  return k;
}

float pn_value(int i, bool fl)
{
  if ((unsigned)i >= sweep_points) return -200.0f;   // e.g. no active marker
  if (fl) return PN->floor[i] * 0.01f;
  uint16_t n = frames[stage_of(pn_freq(i))];
  if (n == 0 || PN->psd[i] <= 0) return -200.0f;
  return vna_log10f_x_10(PN->psd[i] / n);
}

static bool has_data(int i, bool fl)
{
  if (fl) return PN->floor[i] != PN_NO_FLOOR;
  return frames[stage_of(pn_freq(i))] != 0;
}

int pn_first(bool fl)
{
  int i = 0;
  while (i < sweep_points && !has_data(i, fl)) i++;
  return i;
}

static void clear_results(void)
{
  memset(frames, 0, sizeof(frames));
  memset(PN->psd, 0, sizeof(PN->psd));
  points = sweep_points;
  p_sweep = 0;
}

static void accumulate(int k, const float *t)
{
  const float fs   = stage_rate(k);
  const float df   = fs / FFT_SIZE;
  const float norm = 1.0f / (fs * (PN_N * 3 / 8));    // Hann: sum(w^2) = 3N/8
  const float h    = vna_expf(LN10 * 0.5f * PN_DECADES / (sweep_points - 1));
  for (int i = 0; i < sweep_points; i++) {
    float f = pn_freq(i);
    if (stage_of(f) != k) continue;
    float u  = f / (h * df);
    int   j0 = (int)u; if (j0 < u) j0++;
    int   j1 = (int)(f * h / df);
    if (j1 < j0) j0 = j1 = (int)(f / df + 0.5f);
    if (j1 > FFT_SIZE / 2 - 1) j1 = FFT_SIZE / 2 - 1;
    float p = 0;
    for (int j = j0; j <= j1; j++)
      p += t[2*j] * t[2*j] + t[2*j+1] * t[2*j+1];
    p /= (j1 - j0 + 1);
    // Divide out the CIC2 droop (-1.8 dB at fs/4).  Not for stage 0: that is a
    // boxcar (rectangular sub-block decimated by its own length), whose aliases
    // sum to exactly flat for white noise - and the additive floor that
    // dominates 100 Hz..1 kHz is white - so a correction would read it high.
    if (k) {
      float x  = VNA_PI * f / fs;
      float hr = sinf(x) / (PN_R * sinf(x / PN_R));
      p /= hr * hr * hr * hr;
    }
    PN->psd[i] += p * norm;
  }
}

bool pn_process(void)
{
  if (points != sweep_points) {       // new bin layout: a stored floor no longer lines up
    pn_store_floor(false);
    pn_restart();
  }
  for (int k = 0; k < PN_STAGES; k++) {
    if (!full[k]) continue;
    const float *y = PN->frame[k];
    float *t = (float *)spi_buffer;
    // Least squares line: removes the residual beat and the offset
    float sy = 0, sny = 0;
    for (int n = 0; n < PN_N; n++) { sy += y[n]; sny += n * y[n]; }
    const float sn  = (float)PN_N * (PN_N - 1) / 2;
    const float den = (float)((double)PN_N * ((double)(PN_N - 1) * PN_N * (2 * PN_N - 1) / 6) - (double)sn * sn);
    float b = (PN_N * sny - sn * sy) / den;
    float a = (sy - b * sn) / PN_N;
    for (int n = 0; n < PN_N; n++) {
      float s, c;
      vna_sincosf((float)n / PN_N, &s, &c);
      t[2*n]   = (y[n] - a - b * n) * (0.5f - 0.5f * c);
      t[2*n+1] = 0;
    }
    // No transient to discard: the residual starts at 0, so the CIC's implied
    // zero history matches the input it actually sees.
    full[k] = 0;                      // the ISR may refill this frame now
    memset(&t[2 * PN_N], 0, (FFT_SIZE - PN_N) * 2 * sizeof(float));
    fft_forward((float (*)[2])t);
    accumulate(k, t);
    frames[k]++;
    p_sweep = sweep_points;
    return true;
  }
  return false;
}

void pn_restart(void)
{
  reset_req = 1;
  for (int i = 0; reset_req && i < 20; i++) chThdSleepMilliseconds(1);
  clear_results();
  request_to_redraw(REDRAW_AREA);
}

bool pn_floor_valid(void) { return floor_ok; }

void pn_store_floor(bool on)
{
  floor_ok = false;
  for (int i = 0; i < sweep_points; i++) {
    int16_t v = PN_NO_FLOOR;
    if (on && has_data(i, false)) { v = pn_value(i, false) * 100.0f; floor_ok = true; }
    PN->floor[i] = v;
  }
  trace[1].enabled = floor_ok;
  request_to_redraw(REDRAW_AREA | REDRAW_PLOT);
}

// Switch between the normal and phase noise layouts.  Not REDRAW_CLRSCR: when
// the switch comes from the MODE menu, menu_invoke() redraws the menu first and
// a full clear afterwards would wipe it, leaving the area narrowed behind an
// invisible menu.  Clear only the visible panel and redraw the (current) area.
static void redraw_layout(void)
{
  clear_measurement_area();
  request_to_redraw(REDRAW_AREA | REDRAW_FREQUENCY | REDRAW_BATTERY);
}

void pn_enter(void)
{
  // Called before the ISR sees the mode, so the ISR state can be touched here
  for (int k = 0; k < PN_STAGES; k++) full[k] = 0;
  reset_req = 1;
  clear_results();
  memcpy(saved_trace, trace, sizeof(saved_trace));
  saved_current = current_trace;
  for (int t = 0; t < TRACES_MAX; t++) trace[t].enabled = false;
  // -60..-140 dBc/Hz: the residual floor (about -125) clear of the bottom edge
  const trace_t pn_trace = {true, TRC_PN, false, 10.0f, -100.0f, 0, 0};
  trace[0] = pn_trace;
  trace[1] = pn_trace;
  trace[1].type = TRC_PN_FLOOR;
  trace[1].enabled = false;
  current_trace = 0;
  // Marker 1 on 100 Hz: that decade fills first, so the readout has data at once
  saved_marker = markers[0].index;
  markers[0].index = (sweep_points - 1) * 3 / PN_DECADES;
  floor_ok = false;
  for (int i = 0; i < SWEEP_POINTS_MAX; i++) PN->floor[i] = PN_NO_FLOOR;
  redraw_layout();
}

void pn_leave(void)
{
  memcpy(trace, saved_trace, sizeof(saved_trace));
  current_trace = saved_current;
  markers[0].index = saved_marker;
  redraw_layout();
}

// ---- Grid and labels ------------------------------------------------------
// 0: none, 1: decade (solid), 2: 2..9 within a decade (dotted)
int pn_grid_x(int x)
{
  static const uint16_t lg[9] = {0, 301, 477, 602, 699, 778, 845, 903, 954}; // 1000*log10(m)
  x -= CELLOFFSETX;
  if ((uint32_t)x > WIDTH) return 0;
  if (x == 0 || x == WIDTH) return 1;
  int d = x * PN_DECADES / WIDTH;
  for (int m = 0; m < 9; m++) {
    int xl = ((d * 1000 + lg[m]) * WIDTH + PN_DECADES * 500) / (PN_DECADES * 1000);
    if (xl == x) return m ? 2 : 1;
  }
  return 0;
}

void pn_draw_labels(void)
{
  static const char *const lab[PN_DECADES + 1] = {"0.1", "1", "10", "100", "1k Hz"};
  for (int d = 0; d <= PN_DECADES; d++) {
    int x = OFFSETX + CELLOFFSETX + d * WIDTH / PN_DECADES - (d ? 3 * sFONT_WIDTH / 2 : 0);
    if (d == PN_DECADES) x = LCD_WIDTH - 6 * sFONT_WIDTH;
    lcd_printf(x, FREQUENCIES_YPOS, "%s", lab[d]);
  }
}

// ---- Measurement panel ----------------------------------------------------
// Big-font number from a formatted string: digits, '-', '.', ' '
static int big(int x, int y, const char *s)
{
  for (; *s; s++, x += NUM_FONT_GET_WIDTH) {
    uint8_t c = (*s >= '0' && *s <= '9') ? KP_0 + (*s - '0') :
                *s == '-' ? KP_MINUS : *s == '.' ? KP_PERIOD : KP_SPACE;
    lcd_drawfont(c, x, y);
  }
  return x;
}

// Integrated L(f) between fa and fb over bins with data: returns rms phase (rad)
static float integrate(float fa, float fb, bool *complete)
{
  const float h  = vna_expf(LN10 * 0.5f * PN_DECADES / (sweep_points - 1));
  const float bw = h - 1.0f / h;      // bin width / bin centre
  float s = 0;
  *complete = true;
  for (int i = 0; i < sweep_points; i++) {
    float f = pn_freq(i);
    if (f < fa * 0.999f || f > fb * 1.001f) continue;
    if (!has_data(i, false)) { *complete = false; continue; }
    s += PN->psd[i] / frames[stage_of(f)] * f * bw;
  }
  return vna_sqrtf(2.0f * s);         // S_phi = 2 L
}

// Right edge of the visible panel: narrower while a menu is open. Text and
// glyphs are clipped by lcd_set_right_border, fills are clipped here.
static int panel_right;

static void fill(int x, int y, int w, int h)
{
  if (x + w > panel_right) w = panel_right - x;
  if (w > 0) lcd_fill(x, y, w, h);
}

// The font is proportional, so trailing spaces do not erase a longer previous
// string: print, then clear the rest of the field explicitly.
static void text(int x, int y, int x_end, const char *s)
{
  lcd_printf(x, y, "%s", s);
  for (; *s; s++) x += FONT_GET_WIDTH((uint8_t)*s);
  fill(x, y, x_end - x, FONT_STR_HEIGHT);
}

void pn_draw_panel(int right)
{
  static const char *const noise[5] = {"white PM", "flicker PM", "white FM", "flicker FM", "rw FM"};
  char buf[72];
  const int x0 = 20, xm = LCD_WIDTH / 2 + 20;
  panel_right = right;
  lcd_set_colors(LCD_FG_COLOR, LCD_BG_COLOR);
  lcd_set_right_border(right);

  float la = vna_log10f_x_10(lvl[0] + 1.0f) - PN_FS_DB;
  float lb = vna_log10f_x_10(lvl[1] + 1.0f) - PN_FS_DB;
  float fbeat = (float)beat * (PN_RATE0 / 4294967296.0f);
  plot_printf(buf, sizeof buf, "PN B-A %q" S_Hz "  A%.1f B%.1fdBFS  G%d/%d  beat%+.2F" S_Hz,
              get_sweep_frequency(ST_START), la, lb, l_gain, r_gain, fbeat);
  text(x0, 0, LCD_WIDTH, buf);

  // Active marker readout and local slope
  int mk = (active_marker >= 0 && markers[active_marker].enabled) ? active_marker : -1;
  int i  = mk >= 0 ? markers[mk].index : -1;
  bool ok = i >= 0 && i < sweep_points && has_data(i, false);
  float L = ok ? pn_value(i, false) : 0;
  if (mk >= 0) plot_printf(buf, sizeof buf, "M%d %.3F" S_Hz, mk + 1, pn_freq(i));
  else         plot_printf(buf, sizeof buf, "no marker");
  text(x0, 14, xm - 10, buf);
  plot_printf(buf, sizeof buf, ok ? "%6.1f" : "  ----", L);
  int x = big(x0, 26, buf);
  lcd_printf(x + 4, 37, "dBc/Hz");
  int k = (sweep_points - 1) / (PN_DECADES * 8);
  if (k < 1) k = 1;
  buf[0] = 0;
  if (ok && i - k >= 0 && i + k < sweep_points && has_data(i - k, false)) {
    int slope = (int)((pn_value(i + k, false) - pn_value(i - k, false)) * (sweep_points - 1) / (2 * k * PN_DECADES));
    int n = (-slope + 5) / 10;
    if (n < 0) n = 0; else if (n > 4) n = 4;
    plot_printf(buf, sizeof buf, "slope %d dB/dec (%s)", slope, noise[n]);
  }
  text(x0, 52, xm - 10, buf);

  // Integrated jitter: between markers 1 and 2 when both are on, else 10 Hz..1 kHz
  float fa = 10.0f, fb = 1000.0f;
  if (markers[0].enabled && markers[1].enabled) {
    fa = pn_freq(markers[0].index); fb = pn_freq(markers[1].index);
    if (fa > fb) { float tmp = fa; fa = fb; fb = tmp; }
  }
  bool complete;
  float phi = integrate(fa, fb, &complete);
  float jit = phi / (2.0f * VNA_PI * (float)get_sweep_frequency(ST_START)) * 1e12f;
  plot_printf(buf, sizeof buf, "JITTER %.1F-%.1F" S_Hz "%s", fa, fb, complete ? "" : " (part)");
  text(xm, 14, LCD_WIDTH, buf);
  plot_printf(buf, sizeof buf, jit < 10.0f ? "%5.3f" : "%5.1f", jit);
  x = big(xm, 26, buf);
  lcd_printf(x + 4, 26, "ps rms");
  plot_printf(buf, sizeof buf, "%.1furad", phi * 1e6f);
  text(x + 4, 37, LCD_WIDTH, buf);

  // Progress per decade, slowest first: frames averaged and current frame fill
  static const char *const dec[PN_STAGES] = {"100-1k", "10-100", "1-10", "0.1-1"};
  for (int s = PN_STAGES - 1, c = 0; s >= 0; s--, c++) {
    int xs = x0 + c * (LCD_WIDTH - x0) / PN_STAGES;
    lcd_printf(xs, 70, "%s", dec[s]);
    int xb = xs + 6 * FONT_WIDTH;     // bar, then room for a 5 digit frame count
    int w  = widx[s] * 28 / PN_N;
    if (full[s]) w = 28;
    lcd_set_background(LCD_TRACE_1_COLOR);
    fill(xb, 71, w, 8);
    lcd_set_background(LCD_GRID_COLOR);
    fill(xb + w, 71, 28 - w, 8);
    lcd_set_background(LCD_BG_COLOR);
    plot_printf(buf, sizeof buf, "%u", frames[s]);
    text(xb + 31, 70, xs + (LCD_WIDTH - x0) / PN_STAGES - 4, buf);
  }
  text(x0, 84, xm, settle ? "settling: estimating beat" :
                   (la < -60.0f || lb < -60.0f) ? "low input level" : "");
  lcd_reset_right_border();
}

// Shell "pn": frames per decade, beat, levels, then "offset L(f)" per bin
void pn_dump(void)
{
  shell_printf("# frames %u %u %u %u beat %f levels %f %f\r\n",
               frames[0], frames[1], frames[2], frames[3],
               (float)beat * (PN_RATE0 / 4294967296.0f),
               vna_log10f_x_10(lvl[0] + 1.0f) - PN_FS_DB, vna_log10f_x_10(lvl[1] + 1.0f) - PN_FS_DB);
  for (int i = 0; i < sweep_points; i++)
    if (has_data(i, false))
      shell_printf("%f %f\r\n", pn_freq(i), pn_value(i, false));
}
#endif
