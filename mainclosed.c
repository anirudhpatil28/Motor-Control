#include "DSP28x_Project.h"

/*

 * Unloaded six-step test, ISO-F28027F (MD017A) and DRV8353RS-EVM
 * in 6x PWM mode. Use as the sole main.c in the same CCS project
 * as main_hall_100rpm.c. Phase and Hall wiring must match that test.
 *
 * Secure the motor. Use a current-limited 32 V supply (3 A maximum).
 * The DC supply limit does not limit motor phase current to 2 A.
 * This test polls nFAULT and has no software phase-current measurement.
 *
 * With RunCommand = 0 and TestState = 1, turn the unpowered shaft
 * by hand. HallSeenMask should reach 0x7E. Hall inputs are 3.3 V logic.
 * Confirm forward order 1, 3, 2, 6, 4, 5 or a cyclic shift of it.
 *
 * Watch settings, latched at run start:
 *   MotorTargetRPM (100-1000), DutyPercent (2-50, duty ceiling; start at 45),
 *   RunTimeSeconds (1-60), CommOffset (0-5 electrical sectors).
 *   Set RunCommand = 1 to run, or 0 to coast.
 *   Reset before another trial. The firmware starts at 2% duty and
 *   limits duty to 4% until it has a first complete speed sample.
 *   ActiveDutyCompare / 15 gives instantaneous commanded duty in percent.
 *   On StopReason 4, inspect FaultStatus1 and FaultStatus2 in hex.
 *   0x07FF in both suggests no SPI response. Both zero is inconclusive.
 *   FaultDutyCompare / 15 gives the last driven PWM duty in percent.
 *
 * TestState: 0 initialization, 1 ready, 3 running, 4 stopped.
 * StopReason: 1 manual stop, 2 trial complete, 4 nFAULT, 7 invalid
 * or reversed Hall sequence, 8 Hall timeout, 10 overspeed,
 * 11 timer not running. MotorStartBlocked = 1 for invalid settings.
 */

#define SYSCLK_HZ          60000000UL
#define PWM_PERIOD         1500U
#define PWM_HZ             (SYSCLK_HZ / (2UL * PWM_PERIOD))
#define MAX_RUN_SECONDS    60U
#define HALL_FILTER_TICKS  3U
#define HALL_TIMEOUT       (SYSCLK_HZ / 5UL)
#define MOTOR_POLE_PAIRS   4UL
#define MIN_TARGET_RPM     100U
#define MAX_TARGET_RPM     1000U
#define MAX_RPM            1200U
#define RPM_DEADBAND       20U
#define MIN_DUTY_PERCENT   2U
#define MAX_DUTY_PERCENT   50U
#define START_COMPARE      (MIN_DUTY_PERCENT * PWM_PERIOD / 100U)
#define START_MAX_COMPARE  (4U * PWM_PERIOD / 100U)
#define START_STEP_TICKS   (PWM_HZ / 100UL)
#define DUTY_STEP          2U
#define SECTOR_COUNT       6U
#define DRV_CS_MASK        (1UL << 7)
#define DRV_SDI_MASK       (1UL << 16)
#define DRV_SDO_MASK       (1UL << 17)
#define DRV_CLK_MASK       (1UL << 18)

enum {
    STATE_INITIALIZING = 0,
    STATE_READY = 1,
    STATE_HALL_DRIVE = 3,
    STATE_STOPPED = 4
};

volatile Uint16 RunCommand = 0U;
volatile Uint16 DutyPercent = 45U;  /* Maximum duty for the trial */
volatile Uint16 MotorTargetRPM = 1000U;
volatile Uint16 CommOffset = 1U;  /* +60 electrical degrees */
volatile Uint16 RunTimeSeconds = 10U;
volatile Uint16 MotorStartBlocked;
volatile Uint16 TestState, StopReason, NfaultHigh;
volatile Uint16 HallCode, HallSeenMask, MeasuredRPM, Sector, ActiveDutyCompare;
volatile Uint32 SectorCount;
volatile Uint16 FaultStatus1, FaultStatus2, FaultDutyCompare;
static Uint16 lastDrivenCompare;

static volatile struct EPWM_REGS * const legs[3] = {
    &EPwm1Regs, &EPwm2Regs, &EPwm3Regs
};
static const Uint16 sourceLeg[6] = {0, 0, 1, 1, 2, 2};
static const Uint16 sinkLeg[6]   = {1, 2, 2, 0, 0, 1};

/* RMCS-1045 bench capture: sectors 1-6 read 1, 3, 2, 6, 4, 5
 * at 100 RPM and 10% duty for all four electrical turns.
 * The values below are the corresponding zero-based driven sectors.
 * This mapping assumes the same motor phase and Hall wiring.
 */
static const Uint16 hallToSector[8] = {0, 0, 2, 1, 4, 5, 3, 0};

static void coast(void)
{
    EALLOW;
    EPwm1Regs.TZFRC.bit.OST = 1;
    EPwm2Regs.TZFRC.bit.OST = 1;
    EPwm3Regs.TZFRC.bit.OST = 1;
    EDIS;

    Sector = 0;
    ActiveDutyCompare = 0;
}

/* DRV8353RS read-only SPI. Clock idles low and SDO is valid at the
 * falling edge. Keep the read bounded so driver shutdown always follows. */
static Uint16 readDriverStatus(Uint16 address)
{
    Uint16 bit, received = 0U;
    const Uint16 command = 0x8000U | (address << 11);

    GpioDataRegs.GPACLEAR.all = DRV_CS_MASK;
    asm(" RPT #59 || NOP");
    for (bit = 0x8000U; bit != 0U; bit >>= 1) {
        if (command & bit) {
            GpioDataRegs.GPASET.all = DRV_SDI_MASK;
        } else {
            GpioDataRegs.GPACLEAR.all = DRV_SDI_MASK;
        }
        GpioDataRegs.GPASET.all = DRV_CLK_MASK;
        asm(" RPT #59 || NOP");
        GpioDataRegs.GPACLEAR.all = DRV_CLK_MASK;
        received <<= 1;
        if (GpioDataRegs.GPADAT.all & DRV_SDO_MASK) {
            received |= 1U;
        }
        asm(" RPT #59 || NOP");
    }
    GpioDataRegs.GPASET.all = DRV_CS_MASK;
    asm(" RPT #59 || NOP");
    return received & 0x07FFU;
}

static void stopTrial(Uint16 reason)
{
    coast();
    if (reason == 4U) {
        FaultDutyCompare = lastDrivenCompare;
        FaultStatus1 = readDriverStatus(0U);
        FaultStatus2 = readDriverStatus(1U);
    }
    GpioDataRegs.GPBCLEAR.bit.GPIO34 = 1;
    RunCommand = 0;
    StopReason = reason;
    TestState = STATE_STOPPED;
}


static void configureHardware(void)
{
    Uint16 i;
    volatile struct EPWM_REGS *pwm;

    EALLOW;
    SysCtrlRegs.WDCR = 0x0068;
    SysCtrlRegs.PCLKCR3.bit.GPIOINENCLK = 1;

    /* EVM J1-10 ENABLE reaches GPIO34 on the MD017A. */
    GpioDataRegs.GPBCLEAR.bit.GPIO34 = 1;
    GpioCtrlRegs.GPBMUX1.bit.GPIO34 = 0;
    GpioCtrlRegs.GPBDIR.bit.GPIO34 = 1;

    SysCtrlRegs.CLKCTL.bit.INTOSC1OFF = 0;
    SysCtrlRegs.CLKCTL.bit.OSCCLKSRCSEL = 0;
    if (SysCtrlRegs.PLLSTS.bit.MCLKSTS) {
        SysCtrlRegs.PLLSTS.bit.MCLKCLR = 1;
    }
    SysCtrlRegs.PLLSTS.bit.DIVSEL = 0;
    SysCtrlRegs.PLLSTS.bit.MCLKOFF = 1;
    SysCtrlRegs.PLLCR.bit.DIV = 12;
    while (!SysCtrlRegs.PLLSTS.bit.PLLLOCKS) {}
    SysCtrlRegs.PLLSTS.bit.MCLKOFF = 0;
    SysCtrlRegs.PLLSTS.bit.DIVSEL = 2;

    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    SysCtrlRegs.PCLKCR1.bit.EPWM1ENCLK = 1;
    SysCtrlRegs.PCLKCR1.bit.EPWM2ENCLK = 1;
    SysCtrlRegs.PCLKCR1.bit.EPWM3ENCLK = 1;
    SysCtrlRegs.PCLKCR3.bit.CPUTIMER0ENCLK = 1;

    GpioDataRegs.GPACLEAR.all = 0x003FUL;
    GpioCtrlRegs.GPAMUX1.all &= ~0x0FFFUL;
    GpioCtrlRegs.GPADIR.all |= 0x003FUL;

    /* EVM J2-3/5/15: HALLA/B/C on GPIO19/12/6 (MD017A). */
    GpioCtrlRegs.GPAMUX2.bit.GPIO19 = 0;
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 0;
    GpioCtrlRegs.GPAMUX1.bit.GPIO6 = 0;
    GpioCtrlRegs.GPADIR.all &= ~((1UL << 19) | (1UL << 12) | (1UL << 6));

    /* DRV8353RS-EVM nSCS (J2-17), SDI (J2-11), SDO (J2-13),
     * and SCLK (J1-14) via the stock MD017A SPI jumper routing. */
    GpioDataRegs.GPASET.all = DRV_CS_MASK;
    GpioDataRegs.GPACLEAR.all = DRV_SDI_MASK | DRV_CLK_MASK;
    GpioCtrlRegs.GPAMUX1.bit.GPIO7 = 0;
    GpioCtrlRegs.GPAMUX2.bit.GPIO16 = 0;
    GpioCtrlRegs.GPAMUX2.bit.GPIO17 = 0;
    GpioCtrlRegs.GPAMUX2.bit.GPIO18 = 0;
    GpioCtrlRegs.GPAQSEL2.bit.GPIO17 = 3;
    GpioCtrlRegs.GPADIR.all &= ~DRV_SDO_MASK;
    GpioCtrlRegs.GPADIR.all |= DRV_CS_MASK | DRV_SDI_MASK | DRV_CLK_MASK;

    /* EVM J1-16 nFAULT reaches ADCINA2/AIO2 on the stock MD017A. */
    GpioCtrlRegs.AIODIR.bit.AIO2 = 0;
    GpioCtrlRegs.AIOMUX1.bit.AIO2 = 0;

    for (i = 0; i < 3U; ++i) {
        pwm = legs[i];
        pwm->TBCTL.all = 0;
        pwm->TBCTL.bit.CTRMODE = 2;
        pwm->TBCTL.bit.SYNCOSEL = 3;
        pwm->TBPHS.half.TBPHS = 0;
        pwm->TBPRD = PWM_PERIOD;
        pwm->TBCTR = 0;
        pwm->CMPCTL.all = 0;
        pwm->CMPCTL.bit.SHDWAMODE = 1;
        pwm->CMPA.half.CMPA = START_COMPARE;

        pwm->AQCTLA.all = 0;
        pwm->AQCTLA.bit.ZRO = 2;
        pwm->AQCTLA.bit.PRD = 1;
        pwm->AQCTLA.bit.CAU = 1;
        pwm->AQCTLA.bit.CAD = 2;
        pwm->AQCTLB.all = 0;
        pwm->AQSFRC.bit.RLDCSF = 3;
        pwm->AQCSFRC.all = 5U;
        pwm->DBCTL.all = 0;

        pwm->TZCTL.bit.TZA = 2;
        pwm->TZCTL.bit.TZB = 2;
        pwm->TZSEL.all = 0;
        pwm->TZSEL.bit.OSHT5 = 1;  /* Missing clock */
        pwm->TZSEL.bit.OSHT6 = 1;  /* Debugger halt */
        pwm->TZFRC.bit.OST = 1;
    }

    EPwm1Regs.ETSEL.all = 0;
    EPwm1Regs.ETSEL.bit.INTSEL = 1;
    EPwm1Regs.ETSEL.bit.INTEN = 1;
    EPwm1Regs.ETPS.bit.INTPRD = 1;
    EPwm1Regs.ETCLR.bit.INT = 1;
    GpioCtrlRegs.GPAMUX1.all |= 0x0555UL;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    EDIS;

    CpuTimer0Regs.TCR.bit.TSS = 1;
    CpuTimer0Regs.PRD.all = 0xFFFFFFFFUL;
    CpuTimer0Regs.TPR.all = 0;
    CpuTimer0Regs.TPRH.all = 0;
    CpuTimer0Regs.TCR.bit.TIE = 0;
    CpuTimer0Regs.TCR.bit.TRB = 1;
    CpuTimer0Regs.TCR.bit.TSS = 0;
}


static Uint16 checkDriver(void)
{
    NfaultHigh = GpioDataRegs.AIODAT.bit.AIO2;
    return NfaultHigh;
}


static void applySector(Uint16 step, Uint16 compare)
{
    volatile struct EPWM_REGS *source = legs[sourceLeg[step]];
    volatile struct EPWM_REGS *sink = legs[sinkLeg[step]];

    source->CMPA.half.CMPA = compare;
    source->AQCSFRC.all = 4U;  /* high-side PWM, low-side off */
    sink->AQCSFRC.all = 9U;    /* high-side off, low-side on */

    EALLOW;
    sink->TZCLR.bit.OST = 1;
    source->TZCLR.bit.OST = 1;
    EDIS;

    Sector = step + 1U;
    ++SectorCount;
    lastDrivenCompare = ActiveDutyCompare = compare;
}


static Uint16 readHall(void)
{
    Uint32 gpio = GpioDataRegs.GPADAT.all;
    return (Uint16)(((gpio >> 19) & 1UL) |
                    (((gpio >> 12) & 1UL) << 1) |
                    (((gpio >> 6) & 1UL) << 2));
}

static Uint16 nextSector(Uint16 sector)
{
    return (sector + 1U) % SECTOR_COUNT;
}

static Uint16 driveSectorForHall(Uint16 hall, Uint16 offset)
{
    return (hallToSector[hall] + offset) % SECTOR_COUNT;
}

static Uint16 validHall(Uint16 hall)
{
    return hall >= 1U && hall <= 6U;
}

static Uint32 estimateRpm(Uint32 elapsedClocks)
{
    return (60UL * SYSCLK_HZ / MOTOR_POLE_PAIRS) / elapsedClocks;
}

static Uint16 increaseDuty(Uint16 compare, Uint16 limit)
{
    if (compare + DUTY_STEP > limit) {
        return limit;
    }
    return compare + DUTY_STEP;
}

static Uint16 regulateDuty(Uint16 compare, Uint16 rpm, Uint16 target,
                           Uint16 limit)
{
    if (rpm > target + RPM_DEADBAND && compare > START_COMPARE) {
        return compare < START_COMPARE + DUTY_STEP
            ? START_COMPARE : compare - DUTY_STEP;
    }
    if (rpm + RPM_DEADBAND < target && compare < limit) {
        return increaseDuty(compare, limit);
    }
    return compare;
}

void main(void)
{
    Uint16 delay, raw, candidate = 0U, stableTicks = 0U;
    Uint16 duty, runSeconds, targetRpm = 0U, maxCompare = 0U;
    Uint16 compare = START_COMPARE, startupMax = START_COMPARE;
    Uint16 startupTicks = 0U, lastHall = 0U, edges = 0U;
    Uint16 applyPending = 0U, driveSector = 0U, nextDriveSector;
    Uint16 commOffset = 0U;
    Uint16 speedStarted = 0U, speedValid = 0U;
    Uint32 now, started, lastEdge = 0UL, revolutionStart = 0UL, rpm;
    Uint32 trialClocks = 0UL;

    DINT;
    IER = 0;
    IFR = 0;
    RunCommand = 0U;
    TestState = STATE_INITIALIZING;
    StopReason = NfaultHigh = HallCode = HallSeenMask = MeasuredRPM = 0U;
    Sector = ActiveDutyCompare = MotorStartBlocked = 0U;
    SectorCount = 0UL;
    FaultStatus1 = FaultStatus2 = FaultDutyCompare = lastDrivenCompare = 0U;
    configureHardware();

    started = CpuTimer0Regs.TIM.all;
    asm(" RPT #59 || NOP");
    if (CpuTimer0Regs.TIM.all == started) {
        stopTrial(11U);
        for (;;) {}
    }

    GpioDataRegs.GPBSET.bit.GPIO34 = 1;
    for (delay = 0U; delay < 5000U; ++delay) {
        asm(" RPT #59 || NOP");
    }
    TestState = STATE_READY;
    EPwm1Regs.ETCLR.bit.INT = 1;

    for (;;) {
        if (!checkDriver()) {
            stopTrial(4U);
            break;
        }

        now = CpuTimer0Regs.TIM.all;
        if (TestState == STATE_HALL_DRIVE) {
            if (RunCommand != 1U) {
                stopTrial(1U);
                break;
            }
            if (started - now >= trialClocks) {
                stopTrial(2U);
                break;
            }
            if (lastEdge - now >= HALL_TIMEOUT) {
                MeasuredRPM = 0U;
                stopTrial(8U);
                break;
            }
        }
        if (!EPwm1Regs.ETFLG.bit.INT) {
            continue;
        }
        EPwm1Regs.ETCLR.bit.INT = 1;

        raw = readHall();
        if (raw != candidate) {
            candidate = raw;
            stableTicks = 0U;
        } else if (stableTicks < HALL_FILTER_TICKS) {
            ++stableTicks;
        }
        if (stableTicks >= HALL_FILTER_TICKS) {
            HallCode = candidate;
            if (validHall(HallCode)) {
                HallSeenMask |= 1U << HallCode;
            }
        }

        if (TestState == STATE_READY) {
            if (RunCommand != 1U || stableTicks < HALL_FILTER_TICKS) {
                continue;
            }
            if (!validHall(HallCode)) {
                stopTrial(7U);
                break;
            }

            duty = DutyPercent;
            targetRpm = MotorTargetRPM;
            runSeconds = RunTimeSeconds;
            commOffset = CommOffset;
            if (duty < MIN_DUTY_PERCENT || duty > MAX_DUTY_PERCENT ||
                targetRpm < MIN_TARGET_RPM || targetRpm > MAX_TARGET_RPM ||
                runSeconds == 0U || runSeconds > MAX_RUN_SECONDS ||
                commOffset >= SECTOR_COUNT) {
                MotorStartBlocked = 1U;
                RunCommand = 0U;
                continue;
            }

            MotorStartBlocked = 0U;
            maxCompare = (PWM_PERIOD / 100U) * duty;
            startupMax = maxCompare < START_MAX_COMPARE
                ? maxCompare : START_MAX_COMPARE;
            trialClocks = (Uint32)runSeconds * SYSCLK_HZ;
            started = lastEdge = now;
            lastHall = HallCode;
            driveSector = driveSectorForHall(lastHall, commOffset);
            TestState = STATE_HALL_DRIVE;
            applySector(driveSector, compare);
            continue;
        }

        if (!validHall(HallCode)) {
            stopTrial(7U);
            break;
        }

        if (HallCode != lastHall) {
            nextDriveSector = driveSectorForHall(HallCode, commOffset);
            if (nextDriveSector != nextSector(driveSector)) {
                stopTrial(7U);
                break;
            }
            lastHall = HallCode;
            lastEdge = now;
            if (!speedStarted) {
                revolutionStart = now;
                speedStarted = 1U;
            } else if (++edges == SECTOR_COUNT) {
                rpm = estimateRpm(revolutionStart - now);
                MeasuredRPM = (Uint16)(rpm > 65535UL ? 65535UL : rpm);
                if (rpm > MAX_RPM) {
                    stopTrial(10U);
                    break;
                }
                speedValid = 1U;
                compare = regulateDuty(compare, MeasuredRPM, targetRpm,
                                       maxCompare);
                revolutionStart = now;
                edges = 0U;
            }
            driveSector = nextDriveSector;
            coast();
            applyPending = 1U;
        } else if (applyPending) {
            applySector(driveSector, compare);
            applyPending = 0U;
        } else if (!speedValid && compare < startupMax) {
            if (++startupTicks >= START_STEP_TICKS) {
                startupTicks = 0U;
                compare = increaseDuty(compare, startupMax);
                legs[sourceLeg[driveSector]]->CMPA.half.CMPA = compare;
                lastDrivenCompare = ActiveDutyCompare = compare;
            }
        }
    }

    for (;;) {}
}
