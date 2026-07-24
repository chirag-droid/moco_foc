/**
 * board_moco_sc1.h — MOCO_SC1 Rev 1.1 board definition
 *
 * Single source of truth for every hardware constant. Values trace to:
 *   [MC-01]  "FOC of a PMSM on the MOCO_SC1 Controller", Rev 1.0 (implementation note)
 *   [HWREF]  "MOCO_SC1 FOC Hardware Reference" (markdown)
 *
 * Pin-assignment status (see MC-01 Appendix A):
 *   FIXED    — forced by STM32G431 silicon, cannot be otherwise
 *   INFERRED — only remaining consistent mapping; verify against KiCad netlist
 *   TBV      — not derivable from schematic PDF; MUST be confirmed from the
 *              netlist before first power-up (continuity-test the assumed pin)
 */
#ifndef BOARD_MOCO_SC1_H
#define BOARD_MOCO_SC1_H

#include <stdint.h>

/* ------------------------------------------------------------------ *
 *  Measurement constants  [MC-01 Table 1]
 * ------------------------------------------------------------------ */
#define BRD_R_SHUNT_OHM         (0.020f)          /* R14/R23/R32, 20 mΩ         */
#define BRD_AMP_GAIN            (6.742f)          /* R_B/R_A = 12k/1.78k        */
#define BRD_K_I_V_PER_A         (0.13483f)        /* G * R_S                    */
#define BRD_VREF_V              (3.3f)
#define BRD_ADC_FS_COUNTS       (4096.0f)
#define BRD_AMP_PER_LSB         (BRD_VREF_V / BRD_ADC_FS_COUNTS / BRD_K_I_V_PER_A) /* 5.977 mA */
#define BRD_I_FULLSCALE_A       (12.24f)

#define BRD_VBUS_DIV            (11.0f)           /* (100k+10k)/10k             */
#define BRD_VOLT_PER_LSB        (BRD_VREF_V / BRD_ADC_FS_COUNTS * BRD_VBUS_DIV)    /* 8.862 mV */
#define BRD_VBUS_UV_V           (10.0f)           /* undervoltage trip          */
#define BRD_VBUS_OV_V           (35.0f)           /* overvoltage trip (abs 36.3)*/

/* ------------------------------------------------------------------ *
 *  Timing constants  [MC-01 Table 1, §9]
 * ------------------------------------------------------------------ */
#define BRD_SYSCLK_HZ           (170000000UL)
#define BRD_F_PWM_HZ            (40000UL)  /* min. recommended for L=79 uH:
                                                  ripple 2.4 A pk-pk @30 V,
                                                  delay-comp angle 17 deg max */
#define BRD_TIM1_ARR            (BRD_SYSCLK_HZ / (2UL * BRD_F_PWM_HZ))  /* 2125, center-aligned */
#define BRD_TS_S                (1.0f / (float)BRD_F_PWM_HZ)            /* 40 µs  */
#define BRD_DEADTIME_NS         (300U)            /* start value, tune on scope */
#define BRD_DTG                 ((uint8_t)(BRD_DEADTIME_NS * 170U / 1000U)) /* 51 ticks, DTG<128 */
#define BRD_F_SLOW_HZ           (1000UL)          /* speed loop / housekeeping  */
#define BRD_ISR_BUDGET_CYCLES   (1700UL)          /* 10 µs @170 MHz [MC-01 §9]  */

/* ------------------------------------------------------------------ *
 *  Motor parameters — Vector 6015 (24S28P), datasheet + derivation
 *  28 magnetic poles -> 14 pole pairs (NOT 7 — verify with open-loop
 *  1-electrical-rev test: shaft must move 1/14 mech rev, MC-01 §10.4)
 * ------------------------------------------------------------------ */
#define MOT_POLE_PAIRS          (14)
#define MOT_R_OHM               (0.08f)    /* datasheet Rph                     */
#define MOT_L_H                 (79e-6f)   /* datasheet 0.079 mH/phase          */
/* lambda_m: KV route 60/(sqrt3*2pi*170*14)=2.32 mWb; Kt route with RMS
 * convention 0.072/(1.5*14*sqrt2)=2.42 mWb — consistent. Use midpoint,
 * refine by BEMF measurement (MC-01 §10.3). */
#define MOT_LAMBDA_WB           (2.35e-3f)
#define MOT_I_MAX_A             (10.0f)    /* board sense FS is ±12.24 A; the
                                              motor's 35 A rating is NOT usable
                                              on this shunt/gain (24 W in 3 W
                                              shunts!) — board limit governs   */
#define MOT_I_ALIGN_A           (3.0f)

/* !! VOLTAGE MISMATCH: motor is specified 44–52 V (12S LiHV) but MOCO_SC1
 * Rev 1.1 is limited to 35 V (VBUS divider FS 36.3 V, 50 V capacitors).
 * Run on <=8S (<=33.6 V full charge) with this board revision. For 48 V,
 * a Rev 1.2 must change R3 (100k->180k, FS 62.7 V) and all 50 V caps to
 * >=63 V; STSPIN32G4 VM (75 V abs max) and STL110N10F7 (100 V) are fine. */

/* NOTE low L (79 µH): pk-pk current ripple = Vbus*0.25/(L*f_pwm)
 * = 4.3 A at 33.6 V / 25 kHz. Consider BRD_F_PWM_HZ = 40000 (ripple 2.7 A,
 * 30 samples per electrical period at top speed) — ISR budget allows it.  */

/* Current-loop bandwidth  [MC-01 §7.1]:  Kp = a_c*L, Ki = a_c*R */
#define CTRL_ALPHA_C_RADPS      (1900.0f)  /* ≈300 Hz */
#define CTRL_KP_CUR             (CTRL_ALPHA_C_RADPS * MOT_L_H)
#define CTRL_KI_CUR             (CTRL_ALPHA_C_RADPS * MOT_R_OHM)
/* Speed loop ≥ decade below current loop [MC-01 §8] */
#define CTRL_KP_SPD             (0.05f)    /* tune after inertia known          */
#define CTRL_KI_SPD             (0.5f)
#define CTRL_SPD_LPF_HZ         (100.0f)

/* ------------------------------------------------------------------ *
 *  Pin map — DEFINITIVE, extracted from MOCO_SC1.kicad_sch netlist
 *  (all former TBV rows closed; see MC-01 Appendix A rev. B)
 * ------------------------------------------------------------------ */
/* Current sense (silicon-fixed + netlist-confirmed)                      */
/*   OPAMP1: VINP=PA1, VINM=PA3, VOUT=PA2  -> ADC1_IN3   (phase A)        */
/*   OPAMP2: VINP=PA7, VINM=PC5, VOUT=PA6  -> ADC2_IN3   (phase B)        */
/*   OPAMP3: VINP=PB0, VINM=PB2, VOUT=PB1  -> ADC1_IN12  (phase C)        */
#define ADC1_CH_IA              (3U)
#define ADC1_CH_IC              (12U)
#define ADC2_CH_IB              (3U)

/* V_BUS_SENSE = PA4 = ADC2_IN17 (netlist)                                */
#define VBUS_ADC_CH             (17U)
#define VBUS_GPIO_PORT          GPIOA
#define VBUS_GPIO_PIN           (4U)

/* MA702 on SPI1 AF5: SCK=PB3, MISO=PB4, MOSI=PB5; ~CS = PB6 GPIO         */
#define ENC_CS_PORT             GPIOB
#define ENC_CS_PIN              (6U)

/* STSPIN32G4 driver + J2 header on I2C2 AF4: SDA=PA8, SCL=PC4            */
/*   (10 k pull-ups R36/R37 on board)                                     */

/* USART1 AF7 debug console: TX=PA9, RX=PA10 (J5.8 / J5.7)                */

/* FDCAN1 AF9: RX=PA11, TX=PA12 (TCAN337, 120R term via SB1)              */

/* External Hall header J4: HALLA=PC13, HALLB=PC14, HALLC=PC15            */
/*   NOTE: PC13..15 have no timer AF -> EXTI only; MA702 SPI is primary.  */

#define LED_PORT                GPIOA      /* USER_LED = PA0 (netlist)    */
#define LED_PIN                 (0U)

/* Board errata (from netlist extraction):                                 */
/*  E1: net "SWO" routes to PA15/J5.6 but PA15 has no SWO function         */
/*      (SWO = PB3 = SPI_SCLK). No ITM trace on this board; use DWT        */
/*      cycle counter + telemetry instead. PA15 usable as debug GPIO.      */
/*  E2: PB7 carries an orphan net label "SDA" (no matching SCL) — leave    */
/*      PB7 unconfigured.                                                  */
/*  E3: BOOT0/PB8 strapped LOW via R38 10k — boots from flash. OK.         */
/*  E4: SCREF divider R4/R8 = 22k/10k -> V_SCREF = 1.03 V short-circuit    */
/*      comparator threshold.                                              */

/* ------------------------------------------------------------------ *
 *  STSPIN32G4 gate driver (I2C2, slave 0x47)  — register map per DS13711
 * ------------------------------------------------------------------ */
#define DRV_I2C_ADDR7           (0x47U)
#define DRV_REG_POWMNG          (0x01U)   /* protected — see DRV_REG_LOCK */
#define DRV_REG_LOGIC           (0x02U)   /* protected — see DRV_REG_LOCK */
#define DRV_REG_READY           (0x07U)
#define DRV_REG_NFAULT          (0x08U)
#define DRV_REG_CLEAR           (0x09U)
#define DRV_REG_STBY            (0x0AU)   /* protected — see DRV_REG_LOCK */
#define DRV_REG_LOCK            (0x0BU)   /* was missing: POWMNG/LOGIC/STBY/
                                              RESET are write-protected and
                                              silently ignore writes until
                                              this is unlocked first        */
#define DRV_REG_RESET           (0x0CU)   /* protected — see DRV_REG_LOCK */
#define DRV_POWMNG_VCC_8V       (0x00U)
#define DRV_POWMNG_VCC_10V      (0x01U)   /* POR default -> what you measure
                                              if POWMNG writes are ignored  */
#define DRV_POWMNG_VCC_12V      (0x02U)    /* target for STL110N10F7      */
#define DRV_POWMNG_VCC_15V      (0x03U)
#define DRV_LOCK_UNLOCK         (0xF0U)   /* NLOCK=0xF, LOCK=0x0: unlock   */
#define DRV_LOCK_LOCK           (0x00U)   /* NLOCK=LOCK=0x0: re-lock       */

#endif /* BOARD_MOCO_SC1_H */
