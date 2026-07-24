/**
 * cli.c — serial command shell on USART1 (PA9/PA10, J5.8/J5.7), 115200-8N1
 *
 * Polled from the main superloop; no interrupts, no heap, no printf-float.
 * Commands (terminate with Enter):
 *   stat            print state, Vbus, id/iq, speed, ISR max, offsets
 *   cal             run current-offset calibration        [MC-01 §4.1]
 *   align           rotor alignment, stores theta0        [MC-01 §5.2]  (rotor FREE!)
 *   run             arm inverter, torque mode (iq follows 'iq')
 *   iq <amps>       set q-axis current ref, e.g. iq 1.5 / iq -0.8
 *   spd <rad/s>     mechanical speed ref, enables speed loop
 *   stop            refs to zero, disarm, back to IDLE
 *   clr             clear FAULT (also clears driver latch) -> IDLE
 *   log             toggle 20 Hz CSV telemetry: t_ms,state,vbus,id,iq,w_m
 */
#include "stm32g4xx.h"
#include "board_moco_sc1.h"
#include "periph.h"
#include "ma702.h"
#include "stspin32g4.h"
#include "foc_core.h"
#include "cli.h"
#include <string.h>
#include <stdlib.h>

static char    line[48];
static uint8_t len;
static uint8_t log_on;

/* ---- tiny print helpers (no printf) ---- */
static void put_u32(uint32_t v)
{
    char b[11]; int i = 10; b[10] = 0;
    do { b[--i] = '0' + (v % 10U); v /= 10U; } while (v && i);
    usart1_puts(&b[i]);
}
static void put_f(float x)                    /* 3 decimals, handles sign */
{
    if (x < 0.0f) { usart1_putc('-'); x = -x; }
    uint32_t ip = (uint32_t)x;
    uint32_t fp = (uint32_t)((x - (float)ip) * 1000.0f + 0.5f);
    if (fp >= 1000U) { ip++; fp = 0; }
    put_u32(ip); usart1_putc('.');
    usart1_putc('0' + (char)(fp / 100U));
    usart1_putc('0' + (char)((fp / 10U) % 10U));
    usart1_putc('0' + (char)(fp % 10U));
}

static const char *state_name(foc_state_t s)
{
    switch (s) {
    case FOC_IDLE:       return "IDLE";
    case FOC_OFFSET_CAL: return "CAL";
    case FOC_ALIGN:      return "ALIGN";
    case FOC_RUN:        return "RUN";
    default:             return "FAULT";
    }
}

static void cmd_stat(void)
{
    foc_t *f = &g_foc;
    usart1_puts("state="); usart1_puts(state_name(f->state));
    usart1_puts(" fault="); put_u32((uint32_t)f->fault_code);
    usart1_puts(" vbus="); put_f(f->vbus_v);
    usart1_puts("V id="); put_f(f->id);
    usart1_puts("A iq="); put_f(f->iq);
    usart1_puts("A w_m="); put_f(f->omega_m);
    usart1_puts("rad/s theta0="); put_f(f->theta0);
    usart1_puts(" isr_max_cyc="); put_u32(f->isr_cycles_max);
    usart1_puts("\r\noffsets: ");
    for (int i = 0; i < 3; i++) { put_f(f->i_offset[i]); usart1_putc(' '); }
    usart1_puts("\r\n");
}

static void execute(void)
{
    foc_t *f = &g_foc;

    if (!strcmp(line, "stat")) { cmd_stat(); return; }
    if (!strcmp(line, "log"))  { log_on ^= 1U; usart1_puts(log_on ? "log on\r\n" : "log off\r\n"); return; }

    if (!strcmp(line, "cal")) {
        if (f->state != FOC_IDLE) { usart1_puts("ERR not IDLE\r\n"); return; }
        foc_request(FOC_OFFSET_CAL);
        usart1_puts("cal...\r\n"); return;
    }
    if (!strcmp(line, "align")) {
        if (f->state != FOC_IDLE) { usart1_puts("ERR not IDLE\r\n"); return; }
        usart1_puts("ALIGN: rotor must be FREE, no load\r\n");
        foc_request(FOC_ALIGN); return;
    }
    if (!strcmp(line, "run")) {
        if (f->state != FOC_IDLE) { usart1_puts("ERR not IDLE\r\n"); return; }
        f->iq_ref = 0.0f; f->id_ref = 0.0f; f->spd_loop_en = 0;
        foc_request(FOC_RUN);
        usart1_puts("RUN (torque mode, iq=0)\r\n"); return;
    }
    if (!strncmp(line, "iq ", 3)) {
        float v = strtof(&line[3], 0);
        if (v >  MOT_I_MAX_A) v =  MOT_I_MAX_A;
        if (v < -MOT_I_MAX_A) v = -MOT_I_MAX_A;
        f->spd_loop_en = 0; f->iq_ref = v;
        usart1_puts("iq_ref="); put_f(v); usart1_puts("A\r\n"); return;
    }
    if (!strncmp(line, "spd ", 4)) {
        f->omega_ref = strtof(&line[4], 0);
        f->spd_loop_en = 1;
        usart1_puts("w_ref="); put_f(f->omega_ref); usart1_puts("rad/s\r\n"); return;
    }
    if (!strcmp(line, "stop")) {
        f->iq_ref = 0.0f; f->id_ref = 0.0f;
        f->omega_ref = 0.0f; f->spd_loop_en = 0;
        foc_request(FOC_IDLE);
        usart1_puts("stopped\r\n"); return;
    }
    if (!strcmp(line, "clr")) {
        drv_write_reg(DRV_REG_CLEAR, 0xFFU);
        f->fault_code = FOC_FLT_NONE;
        foc_request(FOC_IDLE);
        usart1_puts("cleared\r\n"); return;
    }
    usart1_puts("? cmds: stat cal align run iq spd stop clr log\r\n");
}

void cli_poll(uint32_t ms_now)
{
    /* character RX (polled) */
    while (USART1->ISR & USART_ISR_RXNE) {
        char ch = (char)USART1->RDR;
        if (ch == '\r' || ch == '\n') {
            usart1_puts("\r\n");
            if (len) { line[len] = 0; execute(); len = 0; }
            usart1_puts("> ");
        } else if (ch == 0x08 || ch == 0x7F) {           /* backspace */
            if (len) { len--; usart1_puts("\b \b"); }
        } else if (len < sizeof(line) - 1U && ch >= ' ') {
            line[len++] = ch;
            usart1_putc(ch);                              /* echo */
        }
    }

    /* 20 Hz CSV telemetry stream for tuning/plotting */
    static uint32_t next_log;
    if (log_on && ms_now >= next_log) {
        next_log = ms_now + 50U;
        foc_t *f = &g_foc;
        put_u32(ms_now);          usart1_putc(',');
        put_u32((uint32_t)f->state); usart1_putc(',');
        put_f(f->vbus_v);         usart1_putc(',');
        put_f(f->id);             usart1_putc(',');
        put_f(f->iq);             usart1_putc(',');
        put_f(f->omega_m);        usart1_puts("\r\n");
    }
}
