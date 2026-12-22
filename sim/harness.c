/*
 * openHCOP firmware simulation test bench (simavr, ATtiny44 @ 8 MHz)
 *
 * Feeds CYP1 (PA0) and IGN (PA2) like the ECU/distributor would and checks
 * coil outputs: firing order 1-3-4-2, dwell follows IGN, safety cut-off
 * (also at cranking speed),
 * spark latency, CYP1 edge handling, watchdog stability.
 *
 * Usage: ./harness firmware.elf [-v] [part]
 * part: 1 = T1..T21, 2 = T22, 3 = T23, 4 = T24, none = all. The parts do not
 * depend on each other, the Makefile runs them at the same time.
 * Exit code: 0 = all tests passed, 1 = failure
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sim_avr.h"
#include "sim_elf.h"
#include "avr_ioport.h"

#define F_SIM 8000000.0
#define RUN_DWELL_MS 20.0    /* must match RUN_DWELL_US in src/main.c */
#define CRANK_DWELL_MS 100.0 /* must match CRANK_DWELL_US in src/main.c */
#define MAX_LATENCY_US 4.0 /* IGN rising edge -> coil OFF (asm stub gives ~2.6 us) */

enum { CH_CYL1 = 1, CH_CYL2, CH_CYL3, CH_CYL4, CH_TACH, CH_LED };
static const char *names[] = {"?", "cyl1(PB0)", "cyl2(PB1)", "cyl3(PB2)", "cyl4(PA7)", "TACH(PA1)", "LED(PA3)"};

static avr_t *avr;
static avr_irq_t *in_cyp, *in_ign;
static int verbose = 0;
static int failures = 0;

static double ign_edge_ms = 0;
static double last_off_ms = 0, last_on_ms = 0;
static double max_latency_us = 0;
static int order[64], norder = 0;
static int led_toggles = 0;
static double dwells[64]; /* coil ON -> OFF time of every spark */
static int ndwell = 0;

static double now_ms(void) { return avr->cycle / F_SIM * 1000.0; }

static void out_cb(avr_irq_t *irq, uint32_t v, void *p)
{
        (void)irq;
        int id = (int)(intptr_t)p;
        if (now_ms() < 0.1)
                return; /* ignore initial port setup */
        if (id == CH_LED)
                led_toggles++;
        if (id >= CH_CYL1 && id <= CH_CYL4) {
                if (v) {
                        if (norder < 64)
                                order[norder++] = id;
                        last_on_ms = now_ms();
                } else {
                        last_off_ms = now_ms();
                        if (ndwell < 64)
                                dwells[ndwell++] = last_off_ms - last_on_ms;
                        double lat = (now_ms() - ign_edge_ms) * 1000.0;
                        if (lat < 1000.0 && lat > max_latency_us)
                                max_latency_us = lat;
                }
        }
        if (verbose)
                printf("  %9.3f ms  %-10s %s  (%.1f us after last IGN edge)\n", now_ms(), names[id],
                       v ? "ON " : "OFF", (now_ms() - ign_edge_ms) * 1000.0);
}

static void run_ms(double ms)
{
        uint64_t target = avr->cycle + (uint64_t)(ms * F_SIM / 1000.0);
        while (avr->cycle < target) {
                int st = avr_run(avr);
                if (st == cpu_Done || st == cpu_Crashed) {
                        printf("CPU STOPPED (state %d)\n", st);
                        exit(1);
                }
        }
}

static void ign(int level) { ign_edge_ms = now_ms(); avr_raise_irq(in_ign, level); }
static void cyp(int level) { avr_raise_irq(in_cyp, level); }
static int truth[64], ntruth = 0; /* true cylinder of every ignition event (engine models) */
static void reset_log(void) { norder = 0; led_toggles = 0; ntruth = 0; ndwell = 0; }

/* one ignition event: IGN low (dwell) then high (spark) */
static void spark(double dwell_ms, double rest_ms) { ign(0); run_ms(dwell_ms); ign(1); run_ms(rest_ms); }
static void cyp_pulse(double low_ms) { cyp(0); run_ms(low_ms); cyp(1); run_ms(low_ms); }

/*
 * Engine model: n ignition events with a constant period of dwell_ms + rest_ms.
 * A real CYP1 pulse comes before every 4th event (cylinder 1), inside the
 * preceding rest time. `phase` is the true position in the firing order.
 */
static int phase = 0;
static const int firing[4] = {1, 3, 4, 2};
static void log_truth(void)
{
        if (ntruth < 64)
                truth[ntruth++] = firing[phase];
}

static void engine(int n, double dwell_ms, double rest_ms, int with_cyp)
{
        for (int i = 0; i < n; i++) {
                log_truth();
                ign(0);
                run_ms(dwell_ms);
                ign(1);
                phase = (phase + 1) % 4;
                if (phase == 0 && with_cyp) {
                        run_ms(rest_ms - 0.6);
                        cyp_pulse(0.3);
                } else {
                        run_ms(rest_ms);
                }
        }
}

/*
 * Engine model at 6000 rpm with P13 timing: the ECU starts the dwell earlier
 * than CYP1 comes, so the CYP1 pulse falls 1 ms INTO the dwell of cylinder 1.
 */
static void engine_hi(int n)
{
        for (int i = 0; i < n; i++) {
                log_truth();
                ign(0);
                if (phase == 0) {
                        run_ms(1.0);
                        cyp_pulse(0.3);
                        run_ms(1.4);
                } else {
                        run_ms(3.0);
                }
                ign(1);
                phase = (phase + 1) % 4;
                run_ms(2.0);
        }
}

/* cylinder number for channel: CH_CYLn -> n */
static void check(const char *name, int ok, const char *detail)
{
        printf("%-58s %s%s%s\n", name, ok ? "PASS" : "FAIL", detail ? "  " : "", detail ? detail : "");
        if (!ok)
                failures++;
}

/* every logged dwell must be exp_ms (the IGN pulse): the cut-off never came first */
static void check_dwells(const char *name, double exp_ms)
{
        char buf[128];
        double lo = 1e9, hi = 0;
        for (int i = 0; i < ndwell; i++) {
                if (dwells[i] < lo) lo = dwells[i];
                if (dwells[i] > hi) hi = dwells[i];
        }
        int ok = ndwell > 0 && lo > exp_ms - 0.05 && hi < exp_ms + 0.05;
        snprintf(buf, sizeof buf, "%d sparks, dwell %.3f..%.3f ms", ndwell, ndwell ? lo : 0, hi);
        check(name, ok, buf);
}

/* MCU reset; simavr drops the pin levels on reset and an IRQ with an unchanged
 * value is not delivered: set the inputs to 1 again by real edges */
static void mcu_reset(void)
{
        cyp(0);
        ign(0);
        avr_reset(avr);
        run_ms(1);
        cyp(1);
        ign(1);
        run_ms(10);
}

static void check_order(const char *name, const int *exp, int n)
{
        char buf[256];
        int ok = (norder == n);
        int pos = snprintf(buf, sizeof buf, "got:");
        for (int i = 0; i < norder && pos < (int)sizeof buf - 4; i++)
                pos += snprintf(buf + pos, sizeof buf - pos, " %d", order[i]);
        for (int i = 0; ok && i < n; i++)
                ok = (order[i] == exp[i]);
        check(name, ok, ok ? NULL : buf);
}

/*
 * Sparks order[from_spark..] must be the true cylinders truth[from_event..]
 * (and there must be exactly that many sparks).
 */
static void check_truth(const char *name, int from_spark, int from_event)
{
        char buf[256];
        int ok = (norder - from_spark == ntruth - from_event) && norder > from_spark;
        int pos = snprintf(buf, sizeof buf, "got:");
        for (int i = 0; i < norder && pos < (int)sizeof buf - 4; i++)
                pos += snprintf(buf + pos, sizeof buf - pos, " %d", order[i]);
        for (int i = 0; ok && from_spark + i < norder; i++)
                ok = (order[from_spark + i] == truth[from_event + i]);
        check(name, ok, ok ? NULL : buf);
}

int main(int argc, char **argv)
{
        if (argc < 2) {
                fprintf(stderr, "usage: %s firmware.elf [-v] [part 1..4]\n", argv[0]);
                return 2;
        }
        int part = 0; /* 0 = all */
        for (int i = 2; i < argc; i++) {
                if (!strcmp(argv[i], "-v"))
                        verbose = 1;
                else if ((part = atoi(argv[i])) < 1 || part > 4) {
                        fprintf(stderr, "unknown argument %s\n", argv[i]);
                        return 2;
                }
        }

        elf_firmware_t fw;
        memset(&fw, 0, sizeof fw);
        if (elf_read_firmware(argv[1], &fw)) {
                fprintf(stderr, "cannot read %s\n", argv[1]);
                return 2;
        }
        avr = avr_make_mcu_by_name("attiny44");
        if (!avr) {
                fprintf(stderr, "simavr has no attiny44 core\n");
                return 2;
        }
        avr_init(avr);
        avr->frequency = (uint32_t)F_SIM;
        avr_load_firmware(avr, &fw);
        avr->log = verbose ? LOG_WARNING : LOG_ERROR;

        in_cyp = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('A'), 0);
        in_ign = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('A'), 2);
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 0), out_cb, (void *)CH_CYL1);
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 1), out_cb, (void *)CH_CYL2);
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 2), out_cb, (void *)CH_CYL3);
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('A'), 7), out_cb, (void *)CH_CYL4);
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('A'), 1), out_cb, (void *)CH_TACH);
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('A'), 3), out_cb, (void *)CH_LED);
        cyp(1);
        ign(1);
        run_ms(10);

        static const int seq[] = {1, 3, 4, 2, 1, 3, 4, 2, 1, 3, 4, 2, 1, 3, 4, 2};
        char d[128];

        if (part > 1)
                goto stop_tests;

        /* T1 */
        if (verbose) printf("--- T1\n");
        reset_log();
        for (int i = 0; i < 4; i++)
                spark(3, 12);
        run_ms(1100);
        check("T1 no CYP yet: coils stay off", norder == 0, NULL);
        snprintf(d, sizeof d, "toggles in ~1.16 s: %d", led_toggles);
        check("T1 no CYP yet: LED blinks every 0.5 s", led_toggles == 2, d);

        /* T2 */
        if (verbose) printf("--- T2\n");
        reset_log();
        cyp_pulse(0.3); /* first CYP1: sync, engine is at cylinder 1 */
        phase = 0;
        engine(8, 3, 7, 1);
        check_order("T2 3000 rpm: order 1-3-4-2", seq, 8);
        snprintf(d, sizeof d, "dwell %.3f ms", last_off_ms - last_on_ms);
        check("T2 dwell follows IGN (3 ms)", last_off_ms - last_on_ms > 2.95 && last_off_ms - last_on_ms < 3.05, d);

        /* T3: the CYP1 pulse of this cycle stays low across two IGN events */
        if (verbose) printf("--- T3\n");
        reset_log();
        engine(3, 3, 7, 1);
        ign(0); run_ms(3); ign(1); run_ms(6);
        cyp(0);
        run_ms(1);
        phase = 0;
        engine(2, 3, 7, 1);
        cyp(1);
        engine(2, 3, 7, 1);
        check_order("T3 CYP held low across IGN edges: no re-sync", seq, 8);

        /* T4 */
        if (verbose) printf("--- T4\n");
        reset_log();
        engine(8, 3, 7, 0);
        engine(4, 3, 7, 1);
        check_order("T4 CYP lost 2 cycles: order continues", seq, 12);

        /* T5: rpm goes up and down: CYP1 moves from the pause into the cyl1 dwell and back */
        if (verbose) printf("--- T5\n");
        engine(4, 3, 7, 1);
        reset_log();
        engine(7, 3, 7, 1);  /* CYP1 before the dwell */
        engine_hi(9);        /* CYP1 inside the dwell */
        engine(8, 3, 7, 1);  /* and before it again */
        check_truth("T5 CYP moves into the cyl1 dwell and back: order holds", 0, 0);

        /* T6 */
        if (verbose) printf("--- T6\n");
        reset_log();
        ign(0);
        run_ms(40);
        ign(1);
        run_ms(10);
        double cut = last_off_ms - last_on_ms;
        snprintf(d, sizeof d, "cut after %.2f ms", cut);
        check("T6 IGN stuck low at 3000 rpm: safety cut at 20 ms", cut > RUN_DWELL_MS - 0.3 && cut < RUN_DWELL_MS + 0.3, d);
        phase = 1;
        engine(3, 3, 7, 1);
        check_order("T6 order continues after stuck IGN", seq, 4);

        /* T7 */
        if (verbose) printf("--- T7\n");
        reset_log();
        max_latency_us = 0;
        engine(16, 2, 1.75, 1);
        check_order("T7 8000 rpm: 16 sparks, order 1-3-4-2", seq, 16);
        snprintf(d, sizeof d, "max %.1f us", max_latency_us);
        check("T7 spark latency (IGN rise -> coil off)", max_latency_us < MAX_LATENCY_US, d);

        /* T8 */
        if (verbose) printf("--- T8\n");
        reset_log();
        run_ms(1200);
        snprintf(d, sizeof d, "LED toggles %d, coil events %d", led_toggles, norder);
        check("T8 1.2 s without signals: no watchdog reset", led_toggles == 0 && norder == 0, d);

        /* T9: false CYP1 pulse a quarter of the cycle after the real one */
        if (verbose) printf("--- T9\n");
        cyp_pulse(0.3); /* engine restarts at cylinder 1 */
        engine(8, 3, 7, 1);
        reset_log();
        ign(0); run_ms(3); ign(1); run_ms(3);
        cyp_pulse(0.3); /* noise */
        run_ms(3.4);
        phase = 1;
        engine(7, 3, 7, 1);
        check_order("T9 CYP noise early in the cycle: ignored", seq, 8);

        /* T10: ECU skips two ignition events (ignition cut), CYP1 must fix the order */
        if (verbose) printf("--- T10\n");
        reset_log();
        engine(2, 3, 7, 1);
        run_ms(19.4);
        cyp_pulse(0.3);
        phase = 0;
        engine(4, 3, 7, 1);
        static const int t10[] = {1, 3, 1, 3, 4, 2};
        check_order("T10 two IGN events lost: next CYP re-syncs at once", t10, 6);

        /* T11: false CYP1 late in the cycle is accepted, the real one must still win */
        if (verbose) printf("--- T11\n");
        engine(4, 3, 7, 1); /* period known again */
        reset_log();
        engine(2, 3, 7, 1);
        ign(0); run_ms(3); ign(1); run_ms(3);
        cyp_pulse(0.3); /* noise, ~3/4 of the cycle */
        run_ms(3.4);
        phase = 3;
        engine(5, 3, 7, 1);
        static const int t11[] = {1, 3, 4, 1, 1, 3, 4, 2};
        check_order("T11 late CYP noise: one wrong spark, real CYP re-syncs", t11, 8);

        /* T12: P13 timing, steady 6000 rpm: CYP1 always inside the cyl1 dwell */
        if (verbose) printf("--- T12\n");
        run_ms(7);
        cyp_pulse(0.3);
        run_ms(1);
        phase = 0;
        reset_log();
        engine_hi(12);
        check_truth("T12 P13 timing: CYP1 inside cyl1 dwell (6000 rpm)", 0, 0);

        /* T13: same, the ECU skips one ignition event: two sparks go wrong
         * (until the next CYP1), then the order is right again */
        if (verbose) printf("--- T13\n");
        reset_log();
        engine_hi(6);
        run_ms(5);
        phase = (phase + 1) % 4; /* event without IGN */
        engine_hi(10);
        {
                int first_ok = 1;
                for (int i = 0; i < 6; i++)
                        first_ok &= (order[i] == truth[i]);
                check("T13 one IGN event lost at 6000 rpm: order right before", first_ok, NULL);
        }
        check_truth("T13 ... and right again after the next CYP1", 8, 8);

        /* T14: MCU reset while the engine runs at 6000 rpm: no sparks until
         * CYP1, then the right order from the first spark */
        if (verbose) printf("--- T14\n");
        mcu_reset();
        phase = 1;
        reset_log();
        engine_hi(12);
        check_truth("T14 reset at 6000 rpm: first spark after CYP1 is right", 0, 4);

        /* T15: IGN stuck low at 6000 rpm (P13 timing), CYP1 comes inside that
         * dwell and restarts Timer1: the cut-off must still come at 20 ms */
        if (verbose) printf("--- T15\n");
        engine_hi(3); /* up to the cyl1 event */
        reset_log();
        log_truth();
        ign(0);
        run_ms(1.0);
        cyp_pulse(0.3);
        run_ms(40);
        ign(1);
        run_ms(2);
        phase = 1;
        cut = last_off_ms - last_on_ms;
        snprintf(d, sizeof d, "cut after %.2f ms", cut);
        check("T15 IGN stuck, CYP1 inside the dwell: cut at 20 ms", cut > RUN_DWELL_MS - 0.3 && cut < RUN_DWELL_MS + 0.3, d);
        engine_hi(8);
        check_truth("T15 order continues after it", 0, 0);

        /* T16: start from power-up at cranking speed: 250 rpm (120 ms between
         * ignition events), the ECU charges the coil for 40 ms */
        if (verbose) printf("--- T16\n");
        mcu_reset();
        reset_log();
        cyp_pulse(0.3);
        phase = 0;
        engine(12, 40, 80, 1);
        check_truth("T16 cranking 250 rpm: order 1-3-4-2", 0, 0);
        check_dwells("T16 cranking 250 rpm: 40 ms dwell not cut", 40);

        /* T17: slow cranking with a weak battery: 150 rpm, 60 ms dwell */
        if (verbose) printf("--- T17\n");
        reset_log();
        engine(8, 60, 140, 1);
        check_truth("T17 cranking 150 rpm: order 1-3-4-2", 0, 0);
        check_dwells("T17 cranking 150 rpm: 60 ms dwell not cut", 60);

        /* T18: IGN stuck low while cranking: the cut-off comes at 100 ms */
        if (verbose) printf("--- T18\n");
        reset_log();
        log_truth();
        ign(0);
        run_ms(150);
        ign(1);
        phase = (phase + 1) % 4;
        run_ms(50);
        cut = last_off_ms - last_on_ms;
        snprintf(d, sizeof d, "cut after %.2f ms", cut);
        check("T18 IGN stuck low cranking: safety cut at 100 ms", cut > CRANK_DWELL_MS - 0.3 && cut < CRANK_DWELL_MS + 0.3, d);
        engine(6, 60, 140, 1);
        check_truth("T18 order continues after it", 0, 0);

        /* T19: the engine starts: period and ECU dwell shrink event by event
         * from cranking to 3000 rpm, no dwell may be cut */
        if (verbose) printf("--- T19\n");
        reset_log();
        {
                static const double ev[][2] = {{40, 80}, {35, 70}, {30, 55}, {22, 45}, {15, 35}, {9, 26},
                                               {6, 18}, {5, 13}, {4, 10}, {3.5, 8}};
                int bad = 0;
                for (unsigned i = 0; i < sizeof ev / sizeof ev[0]; i++) {
                        int n0 = ndwell;
                        engine(1, ev[i][0], ev[i][1], 1);
                        if (ndwell != n0 + 1 || dwells[n0] < ev[i][0] - 0.05 || dwells[n0] > ev[i][0] + 0.05)
                                bad++;
                }
                snprintf(d, sizeof d, "%d of 10 dwells differ from IGN", bad);
                check("T19 engine starts: every dwell follows IGN", bad == 0, d);
        }
        engine(8, 3, 7, 1);
        check_truth("T19 engine starts: order 1-3-4-2", 0, 0);

        /* T20: IGN stuck low at idle, 800 rpm: the cut-off is one ignition
         * period (37.5 ms) */
        if (verbose) printf("--- T20\n");
        engine(8, 4, 33.5, 1);
        reset_log();
        ign(0);
        run_ms(60);
        ign(1);
        phase = (phase + 1) % 4;
        run_ms(10);
        cut = last_off_ms - last_on_ms;
        snprintf(d, sizeof d, "cut after %.2f ms", cut);
        check("T20 IGN stuck low at 800 rpm: cut after one period", cut > 37.5 - 0.3 && cut < 37.5 + 0.3, d);

        /* T21: random walk of engine speed 150..3000 rpm with +-25% jitter from
         * event to event (compression strokes while cranking), ECU-like dwell
         * (35% of the period, 3..40 ms): order right, no dwell cut */
        if (verbose) printf("--- T21\n");
        {
                srand(12345);
                double per = 120.0;
                int bad = 0, total = 0, wrong = 0;
                for (int blk = 0; blk < 25; blk++) {
                        reset_log();
                        for (int i = 0; i < 40; i++) {
                                per *= 0.85 + 0.30 * rand() / (double)RAND_MAX;
                                if (per < 20) per = 20;
                                if (per > 200) per = 200;
                                double p = per * (0.75 + 0.5 * rand() / (double)RAND_MAX);
                                double dw = p * 0.35;
                                if (dw < 3) dw = 3;
                                if (dw > 40) dw = 40;
                                int n0 = ndwell;
                                engine(1, dw, p - dw, 1);
                                total++;
                                if (ndwell != n0 + 1 || dwells[n0] < dw - 0.05 || dwells[n0] > dw + 0.05)
                                        bad++;
                        }
                        for (int i = 0; i < norder && i < ntruth; i++)
                                wrong += (order[i] != truth[i]);
                        wrong += (norder != ntruth);
                }
                snprintf(d, sizeof d, "%d events, %d dwells cut, %d wrong sparks", total, bad, wrong);
                check("T21 random speed 150..3000 rpm: order and dwell", bad == 0 && wrong == 0, d);
        }

stop_tests:
        /* T22, T23: the engine stops with the ignition on, the crank turns to
         * another position without IGN pulses, then the starter runs again: no
         * spark until CYP1, then every spark is right. T22 stops for less than
         * one Timer1 overflow (8.4 s), T23 for longer */
        for (int t = 22; t <= 23; t++) {
                if (part != 0 && part != t - 20)
                        continue;
                if (verbose) printf("--- T%d\n", t);
                char name[64];
                while (phase != 0)
                        engine(1, 3, 7, 1);
                engine(9, 3, 7, 1);
                run_ms(t == 22 ? 3000 : 10000);
                reset_log();
                phase = 2;
                engine(10, 40, 80, 1); /* two events before CYP1 */
                snprintf(name, sizeof name, "T%d engine stopped for %d s: no spark before CYP1", t, t == 22 ? 3 : 10);
                check_truth(name, 0, 2);
        }

        /* T24: CYP1 sensor dead while driving, longer than a Timer1 overflow:
         * this is not a stop, the sparks must go on in the right order */
        if (part == 0 || part == 4) {
                if (verbose) printf("--- T24\n");
                int bad = 0;
                engine(8, 3, 7, 1); /* in sync before the sensor dies */
                for (int blk = 0; blk < 20; blk++) {
                        reset_log();
                        engine(60, 3, 7, 0);
                        bad += (norder != ntruth);
                        for (int i = 0; i < norder && i < ntruth; i++)
                                bad += (order[i] != truth[i]);
                }
                snprintf(d, sizeof d, "%d errors", bad);
                check("T24 CYP dead for 12 s at 3000 rpm: sparks go on", bad == 0, d);
        }

        printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "ALL PASSED", failures);
        return failures ? 1 : 0;
}
