/*
 * Terminal waterfall with ANSI escape codes (no libraries).
 *
 * Layout:  line 1      title
 *          line 2      frequency axis
 *          lines 3..H  waterfall (a scroll region: a new row enters at the bottom)
 *          last lines  status (DISP_STATUS_LINES)
 */
#include "rf.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

/* 256-color palette from "quiet" to "loud": black, blue, cyan, green, yellow, red. */
static const int palette[] = { 16, 17, 18, 19, 20, 21, 27, 33, 39, 45, 51, 50, 49, 48, 47, 46,
                               82, 118, 154, 190, 226, 220, 214, 208, 202, 196 };
#define PALETTE_N ((int)(sizeof(palette) / sizeof(palette[0])))
#define RANGE_DB 30.0f /* colors span floor .. floor + RANGE_DB */

static int cols, rows, wf_top, wf_bottom;
static char out[64 * 1024];

int disp_init(void)
{
    struct winsize ws;
    if (!isatty(STDOUT_FILENO) || ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) != 0 || ws.ws_row < 15)
        return -1;
    cols = ws.ws_col - 1;
    if (cols > 256)
        cols = 256;
    if (cols < 40)
        return -1;
    rows = ws.ws_row;
    wf_top = 3;
    wf_bottom = rows - DISP_STATUS_LINES;

    int n = 0;
    n += snprintf(out + n, sizeof(out) - n,
                  "\x1b[?25l\x1b[2J\x1b[1;1H\x1b[1m RF monitor\x1b[0m  simulated 80 MHz band, "
                  "14-bit I/Q, color = dB above noise floor (0..%.0f), Ctrl+C to quit",
                  RANGE_DB);
    /* axis: -40 MHz at the left edge, 0 in the middle, +40 MHz at the right edge */
    char axis[300];
    memset(axis, '-', (size_t)cols);
    axis[cols] = 0;
    const char *lbl[] = { "-40", "-20", "0", "+20", "+40 MHz" };
    for (int i = 0; i < 5; i++) {
        int len = (int)strlen(lbl[i]);
        int at = i == 0 ? 0 : i == 4 ? cols - len : i * (cols - 1) / 4 - len / 2;
        memcpy(axis + at, lbl[i], (size_t)len);
    }
    n += snprintf(out + n, sizeof(out) - n, "\x1b[2;1H%s\x1b[%d;%dr", axis, wf_top, wf_bottom);
    fwrite(out, 1, (size_t)n, stdout);
    fflush(stdout);
    return 0;
}

int disp_cols(void)
{
    return cols;
}

void disp_row(const float *spectrum, float floor)
{
    /* newline at the bottom of the scroll region shifts the waterfall up by one row */
    int n = snprintf(out, sizeof(out), "\x1b[%d;1H\n\x1b[%d;1H", wf_bottom, wf_bottom);
    int last = -1;
    for (int c = 0; c < cols; c++) {
        /* a column covers several bins: show the strongest */
        int b0 = c * FFT_N / cols, b1 = (c + 1) * FFT_N / cols;
        float m = 0;
        for (int b = b0; b < b1; b++)
            if (spectrum[b] > m)
                m = spectrum[b];
        float db = 10.0f * log10f(m / floor + 1e-12f);
        int lvl = (int)(db / RANGE_DB * (PALETTE_N - 1));
        if (lvl < 0)
            lvl = 0;
        if (lvl >= PALETTE_N)
            lvl = PALETTE_N - 1;
        if (lvl != last) {
            n += snprintf(out + n, sizeof(out) - n, "\x1b[48;5;%dm", palette[lvl]);
            last = lvl;
        }
        out[n++] = ' ';
    }
    n += snprintf(out + n, sizeof(out) - n, "\x1b[0m");
    fwrite(out, 1, (size_t)n, stdout);
}

void disp_status(const char *const *lines, int count)
{
    int n = 0;
    for (int i = 0; i < count && i < DISP_STATUS_LINES; i++)
        n += snprintf(out + n, sizeof(out) - n, "\x1b[%d;1H\x1b[2K%.*s\x1b[0m", wf_bottom + 1 + i, cols,
                      lines[i]);
    fwrite(out, 1, (size_t)n, stdout);
    fflush(stdout);
}

void disp_close(void)
{
    printf("\x1b[r\x1b[0m\x1b[?25h\x1b[%d;1H\n", rows);
    fflush(stdout);
}
