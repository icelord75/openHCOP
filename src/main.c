/*
   //      _______ __  _________ _________
   //      \_     |  |/  .  \   |   \ ___/
   //        / :  |   \  /   \  |   / _>_
   //       /      \ | \ |   /  |  /     \
   //      /   |___/___/____/ \___/_     /
   //      \___/--------TECH--------\___/
   //        ==== ABOVE SINCE 1994 ====
   //
   //   Ab0VE TECH - Open HONDA Coil on Plug Controller
   //             Inline4 - ATTINY24/44mod
 */

#include <avr/io.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>

// Firmware version. There is no serial port or display, so the text is only
// stored in the flash: read the chip back and look for "openHCOP" in the dump
#define FW_VERSION "1.0.0"
static const char FW_ID[] PROGMEM __attribute__((used)) = "openHCOP " FW_VERSION;

// OUTPUT
#define IGNITION1 PINB0
#define IGNITION2 PINB1
#define IGNITION3 PINB2
#define IGNITION4 PINA7
#define LED PINA3
#define TACHO PINA1

// INPUT
#define CYP1 PINA0
#define IGN PINA2

// Max coil dwell (safety cut-off if IGN from ECU stays LOW too long).
// Normally the spark happens on the IGN rising edge; the cut-off only matters
// if the line is stuck low. A cut-off that comes before the ECU spark fires the
// coil early, so it must never be shorter than a real ECU dwell.
// The ECU dwell is always shorter than the time between two ignition events
// (it has to stop charging to fire), so the limit is the last IGN period
// (falling edge to falling edge), but not less than RUN_DWELL_US and not more
// than CRANK_DWELL_US:
// - above 3000 rpm (period < 20 ms): 20 ms, as before;
// - 600..3000 rpm: one ignition period;
// - cranking (P13 at 200-300 rpm charges the coil for about 30-40 ms, longer
//   with a low battery), the first dwell after sync or after a pause: 100 ms.
// Timer1 tick = 1024 / 8 MHz = 128 us.
#define RUN_DWELL_US 20000UL
#define CRANK_DWELL_US 100000UL
#define RUN_DWELL_TICKS ((RUN_DWELL_US + 64UL) / 128UL)
#define CRANK_DWELL_TICKS ((CRANK_DWELL_US + 64UL) / 128UL)
#if RUN_DWELL_US < 1000UL || CRANK_DWELL_US < RUN_DWELL_US || CRANK_DWELL_US > 131000UL
#error "RUN_DWELL_US / CRANK_DWELL_US out of range"
#endif
#define RUN_LIMIT ((uint16_t)RUN_DWELL_TICKS)
#define CRANK_LIMIT ((uint16_t)CRANK_DWELL_TICKS)
// The last IGN period is not used while Timer1 is this close to its overflow
// (see the IGN falling edge handler)
#define DWELL_T_GUARD 0xFC00U
#if CRANK_DWELL_TICKS >= 0x10000UL - DWELL_T_GUARD
#error "CRANK_DWELL_US too long for DWELL_T_GUARD"
#endif

// LED blink period while waiting for first CYP1 (toggle interval)
#define LED_BLINK_MS 500UL
#define LED_BLINK_TICKS ((uint16_t)(F_CPU / 1024UL * LED_BLINK_MS / 1000UL))

// CYP1 noise filter.
// Timer1 (free running, 128 us tick, overflows after ~8.4 s) measures the time
// since the last accepted CYP1 pulse. A pulse that comes sooner than 3/8 of the
// last known CYP1 period is ignored: the engine cannot speed up that much
// within one camshaft revolution, so it is noise.
// The period is "known" only when the accepted pulse agreed with the firing
// order counter (cylinder 1 was next anyway) and did not come more than twice
// later than expected. Otherwise (the pulse had to correct the order, CYP1
// pulses were lost, the engine stalled) the period is forgotten and the next
// pulse is accepted unconditionally, so a real pulse is not rejected after a
// false one, after lost IGN pulses (ignition cut) or after a restart.
// After a stop the count of sparks says nothing: the crank may turn to another
// position without IGN pulses. If neither IGN nor CYP1 came for STALL_TICKS, the
// next IGN edge forgets the order and the coils wait for CYP1, as after power-up.
// (At the slowest cranking, 60 rpm, IGN comes every 0.5 s.) A dead CYP1 sensor
// alone does not stop the sparks.
// Timer1 also times the dwell cut-off (compare B) and the IGN period, both
// shifted when a CYP1 pulse restarts it.

#define STALL_MS 1000UL
#define STALL_TICKS ((uint16_t)(F_CPU / 1024UL * STALL_MS / 1000UL))

#define WATCHDOG_DELAY WDTO_30MS // Set watchdog for 30 mSec

// Helpers are called from ISRs and must really be inlined: a call from an ISR
// makes it save every call-clobbered register and adds ~4 us to the spark latency
#define INLINE inline __attribute__((always_inline))

// STATE (changed only inside ISRs)
static volatile uint8_t NEXT_CYL = 0; // coil for the next dwell: 0 = not synced, 1..4 = firing order position
static volatile uint8_t DWELL_ACTIVE = 0;
static volatile uint8_t DWELL_POS = 0;       // position 1..4 of the last started dwell
static volatile uint8_t PREV_PINA = 0;
static volatile uint16_t CYP_PERIOD = 0;     // last CYP1 period in Timer1 ticks, 0 = unknown
static volatile uint8_t CYP_TIMER_VALID = 0; // Timer1 has not overflowed since the last accepted CYP1
static volatile uint16_t DWELL_T = 0;        // Timer1 at the last IGN falling edge
static volatile uint8_t DWELL_T_VALID = 0;   // DWELL_T can be used to measure the IGN period

static volatile uint16_t LAST_T = 0;         // Timer1 at the last IGN falling edge or accepted CYP1
static volatile uint8_t LAST_OVF = 0;        // Timer1 overflows since then, 2 = two or more

static INLINE void Led_Toggle(void)
{
        PINA = _BV(LED); // writing 1 to PINx toggles the output
}

// Dwell cut-off: Timer1 compare B, `ticks` after Timer1 value `now`
static INLINE void Dwell_Timer_Start(uint16_t now, uint16_t ticks)
{
        OCR1B = now + ticks;
        TIFR1 = _BV(OCF1B);   // clear a stale compare flag
        TIMSK1 |= _BV(OCIE1B);
}

static INLINE void Dwell_Timer_Stop(void)
{
        TIMSK1 &= ~_BV(OCIE1B);
}

// Start charging the coil for position 1..4, firing order 1-3-4-2
static INLINE void Ignite_ON(uint8_t pos)
{
        switch (pos)
        {
        case 1:
                PORTB |= _BV(IGNITION1);
                break;
        case 2:
                PORTB |= _BV(IGNITION3);
                break;
        case 3:
                PORTA |= _BV(IGNITION4);
                break;
        case 4:
                PORTB |= _BV(IGNITION2);
                break;
        }
}

// Spark: switch off all coils (only ignition bits, other port functions intact)
static INLINE void Ignite_Off(void)
{
        PORTB &= ~(_BV(IGNITION1) | _BV(IGNITION2) | _BV(IGNITION3));
        PORTA &= ~_BV(IGNITION4);
}

static INLINE void Fire(void)
{
        Ignite_Off();
        Dwell_Timer_Stop();
        PORTA &= ~_BV(TACHO); // OFF TACH
        DWELL_ACTIVE = 0;
}

// Dwell safety limit reached -> fire now
ISR(TIM1_COMPB_vect)
{
        if (DWELL_ACTIVE)
        {
                Fire();
        }
        else
        {
                Dwell_Timer_Stop();
        }
}

// LED blink before sync (disabled on the first CYP1)
ISR(TIM1_COMPA_vect)
{
        OCR1A += LED_BLINK_TICKS;
        if (NEXT_CYL == 0)
        {
                Led_Toggle();
        }
}

// No CYP1 for ~8.4 s: elapsed time is no longer measurable
static INLINE void Timer1_Overflow(void)
{
        CYP_TIMER_VALID = 0;
        DWELL_T_VALID = 0;
        if (LAST_OVF < 2)
        {
                LAST_OVF++;
        }
}

// Enabled after sync
ISR(TIM1_OVF_vect)
{
        Timer1_Overflow();
}

// PCINT0: CYP1 (PA0) and IGN (PA2), both edges.
//
// The entry is hand written in assembler: a C ISR saves every register its
// body uses (11 of them) before it even reads PINA, which delays the spark by
// ~6 us. The stub saves only r24/r25, reads PINA at once and on the IGN rising
// edge switches the coils off using only instructions that do not touch SREG
// (lds/sbrs/sbrc/cbi), so SREG is saved after the spark. Then it saves the
// call-clobbered registers and calls Pcint0_Tail() for the rest in C.
// Switching the coils off unconditionally is the same as Fire()'s coil part:
// outside of a dwell they are off anyway.
static void Pcint0_Tail(uint8_t pins, uint8_t changed) __attribute__((used));

ISR(PCINT0_vect, ISR_NAKED)
{
        __asm__ volatile(
            "push r24\n"
            "in r24, %[pina]\n" // pins
            "push r25\n"
            "lds r25, %[prev]\n" // previous pins
            // IGN rising edge = spark: high now, low before
            "sbrs r24, %[ign]\n"
            "rjmp 1f\n"
            "sbrc r25, %[ign]\n"
            "rjmp 1f\n"
            "cbi %[portb], %[ign1]\n"
            "cbi %[portb], %[ign2]\n"
            "cbi %[portb], %[ign3]\n"
            "cbi %[porta], %[ign4]\n"
            "1:\n"
            "sts %[prev], r24\n"
            "push r0\n"
            "in r0, __SREG__\n"
            "push r0\n"
            "push r1\n"
            "clr r1\n"
            "eor r25, r24\n" // changed
            // Rest of the handler in C (normal call, so save what it may clobber)
            "push r18\n"
            "push r19\n"
            "push r20\n"
            "push r21\n"
            "push r22\n"
            "push r23\n"
            "push r26\n"
            "push r27\n"
            "push r30\n"
            "push r31\n"
            "mov r22, r25\n" // Pcint0_Tail(pins = r24, changed = r22)
            "rcall %x[tail]\n"
            "pop r31\n"
            "pop r30\n"
            "pop r27\n"
            "pop r26\n"
            "pop r23\n"
            "pop r22\n"
            "pop r21\n"
            "pop r20\n"
            "pop r19\n"
            "pop r18\n"
            "pop r1\n"
            "pop r0\n"
            "out __SREG__, r0\n"
            "pop r0\n"
            "pop r25\n"
            "pop r24\n"
            "reti"
            :
            : [pina] "I"(_SFR_IO_ADDR(PINA)),
              [porta] "I"(_SFR_IO_ADDR(PORTA)),
              [portb] "I"(_SFR_IO_ADDR(PORTB)),
              [ign] "I"(IGN),
              [ign1] "I"(IGNITION1),
              [ign2] "I"(IGNITION2),
              [ign3] "I"(IGNITION3),
              [ign4] "I"(IGNITION4),
              [prev] "i"(&PREV_PINA),
              [tail] "i"(Pcint0_Tail));
}

// PCINT0 handler body after the spark (called from the stub above)
static void Pcint0_Tail(uint8_t pins, uint8_t changed)
{
        // IGN rising edge: coils are already off, finish the spark
        if ((changed & _BV(IGN)) && (pins & _BV(IGN)))
        {
                if (DWELL_ACTIVE)
                {
                        Fire();
                }
        }

        // CYP1 falling edge = the next spark is cylinder 1 (unless filtered out
        // as noise).
        if ((changed & _BV(CYP1)) && !(pins & _BV(CYP1)))
        {
                // CYP1 comes ~90..120 deg before TDC of cylinder 1. At low rpm
                // that is before the ECU starts the dwell (IGN still high) and
                // the next dwell is cylinder 1. At higher rpm (P13: above
                // ~2000 rpm) the ECU is already charging (IGN low): that dwell
                // is cylinder 1, whatever we took it for, and the next one is
                // position 2. Look at the IGN input itself, not at our own
                // state, so the order also recovers when it was wrong or when
                // we were not synced at all. An IGN edge in this very snapshot
                // is handled below and does not count as "already low".
                uint8_t ign_low = !(pins & _BV(IGN)) && !(changed & _BV(IGN));
                // If the overflow flag is already pending, the elapsed counter
                // cannot be trusted even if the timer overflow ISR has not run
                // and cleared CYP_TIMER_VALID yet.
                if (TIFR1 & _BV(TOV1))
                {
                        TIFR1 = _BV(TOV1);
                        Timer1_Overflow();
                }
                uint16_t elapsed = TCNT1;
                uint8_t next = NEXT_CYL;
                uint8_t valid = CYP_TIMER_VALID;
                uint16_t period = CYP_PERIOD;
                // Did our own count agree with this pulse?
                uint8_t expected = ign_low ? (next == 2 && DWELL_POS == 1) : (next == 1);
                // period / 8 * 3 without multiplication: a __mulhi3 call here
                // would make the ISR save every call-clobbered register
                uint16_t eighth = period >> 3;
                uint16_t min_period = eighth + (eighth << 1);
                if (next == 0 || !valid || elapsed >= min_period)
                {
                        // Trust the measured period only if the counter agreed
                        // and the pulse is not suspiciously late
                        CYP_PERIOD = (expected && valid && (period == 0 || elapsed / 2 <= period)) ? elapsed : 0;
                        // Timer1 restarts from 0: move the IGN period start
                        // and the dwell cut-off by the same amount (modulo
                        // 2^16, so this also works after an overflow). The
                        // period start is dropped if it is too old to matter,
                        // otherwise it could look recent again after the shift.
                        uint16_t age = elapsed - DWELL_T;
                        if (age >= CRANK_LIMIT)
                        {
                                DWELL_T_VALID = 0;
                        }
                        DWELL_T = (uint16_t)0 - age;
                        if (DWELL_ACTIVE)
                        {
                                // A cut-off already due has its flag pending
                                // and fires right after this ISR. Never set 0:
                                // the TCNT1 write blocks that compare match.
                                uint16_t cut = OCR1B - elapsed;
                                OCR1B = cut ? cut : 1;
                        }
                        TCNT1 = 0;
                        TIFR1 = _BV(TOV1);
                        TIMSK1 = (TIMSK1 & _BV(OCIE1B)) | _BV(TOIE1); // blink off, overflow watch on, dwell cut-off kept
                        CYP_TIMER_VALID = 1;
                        LAST_T = 0;
                        LAST_OVF = 0;
                        NEXT_CYL = ign_low ? 2 : 1;
                        Led_Toggle();
                }
        }

        // IGN falling edge = start dwell on the next coil
        if ((changed & _BV(IGN)) && !(pins & _BV(IGN)))
        {
                // Dwell limit from the last IGN period (see RUN_DWELL_US).
                // Unknown period (first IGN edge, Timer1 overflow, more than
                // CRANK_DWELL_US since the last edge) -> the long limit.
                // Close to the overflow a period start that a CYP1 pulse moved
                // below 0 could wrap and look recent, so it is not used there.
                uint16_t now = TCNT1;
                if (TIFR1 & _BV(TOV1))
                {
                        // Overflow not handled yet: do it here, so that its ISR
                        // does not count it as one that came after this edge
                        TIFR1 = _BV(TOV1);
                        Timer1_Overflow();
                        now = TCNT1;
                }
                uint16_t limit = CRANK_LIMIT;
                if (DWELL_T_VALID && now < DWELL_T_GUARD)
                {
                        uint16_t period = now - DWELL_T;
                        if (period < CRANK_LIMIT)
                        {
                                limit = (period < RUN_LIMIT) ? RUN_LIMIT : period;
                        }
                }
                DWELL_T = now;
                DWELL_T_VALID = 1;

                // The engine was stopped: forget the order, blink and wait for
                // CYP1. With one overflow the difference is still right if the
                // timer has not reached LAST_T again.
                uint16_t last = LAST_T;
                uint8_t ovf = LAST_OVF;
                if (NEXT_CYL != 0 && !DWELL_ACTIVE &&
                    (ovf > 1 || (ovf == 1 && now >= last) || (uint16_t)(now - last) >= STALL_TICKS))
                {
                        NEXT_CYL = 0;
                        OCR1A = now + LED_BLINK_TICKS;
                        TIFR1 = _BV(OCF1A);
                        TIMSK1 |= _BV(OCIE1A);
                }
                LAST_T = now;
                LAST_OVF = 0;

                uint8_t pos = NEXT_CYL;
                if (pos != 0 && !DWELL_ACTIVE)
                {
                        Ignite_ON(pos);
                        PORTA |= _BV(TACHO); // ON TACH
                        DWELL_ACTIVE = 1;
                        DWELL_POS = pos;
                        Dwell_Timer_Start(now, limit);
                        // Advance; if CYP1 is lost keep going 1-3-4-2,
                        // next CYP1 re-syncs anyway
                        NEXT_CYL = (pos >= 4) ? 1 : (uint8_t)(pos + 1);
                }
        }
}

int main(void)
{
        cli();

        // Watchdog may still be running after a WDT reset
        MCUSR = 0;
        wdt_disable();

        // Run at full 8 MHz regardless of CKDIV8 fuse
        CLKPR = _BV(CLKPCE);
        CLKPR = 0;

        NEXT_CYL = 0; // wait for CYP1
        DWELL_ACTIVE = 0;

        // Setup ports
        PORTA = 0;
        PORTB = 0;
        DDRB = _BV(IGNITION1) | _BV(IGNITION2) | _BV(IGNITION3);
        DDRA = _BV(TACHO) | _BV(LED) | _BV(IGNITION4);

        // Timer1: free running, clk/1024. LED blink time base before sync,
        // CYP1 period measurement after; IGN period and dwell cut-off (compare B)
        CYP_PERIOD = 0;
        CYP_TIMER_VALID = 0;
        DWELL_T_VALID = 0;
        TCCR1A = 0;
        TCCR1B = _BV(CS12) | _BV(CS10);
        TCNT1 = 0;
        OCR1A = LED_BLINK_TICKS;
        TIMSK1 = _BV(OCIE1A);

        // Pin change interrupts
        PREV_PINA = PINA;
        PCMSK0 = _BV(PCINT0) | _BV(PCINT2);
        GIFR = _BV(PCIF0);
        GIMSK = _BV(PCIE0);

        // Enable WATCHDOG
        wdt_enable(WATCHDOG_DELAY);

        // Start Triggers
        sei();

        // Main loop
        while (1)
        {
                wdt_reset();
        }
}
