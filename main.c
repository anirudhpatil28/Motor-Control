/*
 * F28027F + DRV8353RS-EVM, 60 MHz SYSCLKOUT, 20 kHz PWM.
 * Replace the previous source file containing main() in the CCS project.
 * Requires DRV8353RS 6-PWM mode (power-on default). SPI is not used.
 * Power-cycle the driver first if previous firmware changed its registers.
 * Default mode is the original unloaded bench test.
 * Motor mode requires verified nFAULT wiring and current-sense calibration.
 * Set MotorMode=1 with TestState=1, then set RunCommand=1.
 * DutyPercent is latched for motor mode at the start of each run.
 * MotorTargetRPM changes the commanded commutation rate; there is no tachometer.
 * Use a current-limited motor supply, secure the motor and keep the shaft clear.
 * Software samples are diagnostic and do not replace hardware overcurrent protection.
 * In CCS Expressions, wait for TestState == 1, then write RunCommand = 1.
 * Write RunCommand = 0 to stop. Test stops after 8 s. Avoid halting at
 * breakpoints with the bridge energized. Reset after a latched fault.
 */
#include "DSP28x_Project.h"

#define PWM_PERIOD             1500U
#define PWM_HZ                 20000UL
#define RUN_TICKS              (8UL * PWM_HZ)
#define OFFSET_SAMPLES         128U
#define ADC_WAIT_POLLS         2000U
#define ADC_VOLTS_PER_COUNT    (3.3f / 4096.0f)
#define STARTUP_OUTPUTS        ((1UL << 7) | (1UL << 12))
#define MOTOR_ALIGN_TICKS      (300UL * (PWM_HZ / 1000UL))
#define MOTOR_RAMP_TICKS       (2500UL * (PWM_HZ / 1000UL))
#define MOTOR_START_RPM        30U
/* Define only after tracing the physical nFAULT connection to port A. */
// #define DRV_NFAULT_GPIO     19
#ifdef DRV_NFAULT_GPIO
#if DRV_NFAULT_GPIO < 6 || DRV_NFAULT_GPIO > 31 || \
    DRV_NFAULT_GPIO == 7 || DRV_NFAULT_GPIO == 12
#error nFAULT must use a free port-A GPIO.
#endif
#define DRV_NFAULT_MASK        (1UL << DRV_NFAULT_GPIO)
#endif

/* CCS inputs. Scale ratios are actual node volts / ADC-pin volts.
 * Set from your revision's resistor values or bench calibration.
 * Zero scale leaves the corresponding engineering-unit reading invalid.
 * CSA gain is 20 V/V at RS power-on reset. Enter the verified shunt ohms.
 */
volatile Uint16 RunCommand = 0;
volatile Uint16 DutyPercent = 5;      /* applied range 2..15% */
volatile Uint16 StepMilliseconds = 60; /* applied range 10..1000 ms */
/* MotorMode=0 is the unloaded sweep. Set to 1 only while ready for a motor run. */
volatile Uint16 MotorMode = 0;
volatile Uint16 MotorPolePairs = 4;
volatile Uint16 MotorTargetRPM = 150;
volatile Uint16 MotorAlignDutyPercent = 2;
volatile float MotorCurrentLimitA = 2.0f;
volatile float PhaseDividerRatio = 40.2418f;
volatile float BusDividerRatio = 40.2418f;
volatile float CurrentShuntOhms = 0.0f;
volatile float CurrentCsaGain = 20.0f;

/* CCS results. Indices 0=A, 1=B, 2=C. Sector 1..6 when running.
 * CurrentA is a signed shunt reading relative to the calibrated zero.
 * ActiveShuntSampleValid marks a sample of the actively sinking leg.
 * TestState: 0=calibrating, 1=ready, 2=running, 3=ADC error,
 *            4=nFAULT, 5=8-second stop, 6=sampled overcurrent.
 * StartupStage: 0=idle/bench, 1=alignment, 2=ramp, 3=target dwell.
 * MotorStartBlocked: 0=none, 1=nFAULT pin undefined, 2=invalid motor settings.
 * ActiveStepMilliseconds includes the one-PWM-period blank at commutation.
 * During alignment it shows the alignment hold duration.
 */
volatile Uint16 TestState, Sector, ActiveDutyPercent;
volatile Uint16 StartupStage, MotorStartBlocked;
volatile float ActiveStepMilliseconds;
volatile Uint16 PhaseRaw[3], CurrentRaw[3], CurrentZero[3], BusRaw;
volatile float PhaseSenseV[3], CurrentSenseV[3], BusSenseV;
volatile float PhaseV[3], CurrentA[3], BusV;
volatile float LineAB_V, LineBC_V, LineCA_V, ActiveShuntA;
volatile Uint16 PhaseScaleValid, BusScaleValid, CurrentScaleValid;
volatile Uint16 ActiveShuntSampleValid;

static volatile struct EPWM_REGS * const Legs[3] =
{
    &EPwm1Regs, &EPwm2Regs, &EPwm3Regs
};
static const Uint16 SourceLeg[6] = {0, 0, 1, 1, 2, 2};
static const Uint16 SinkLeg[6]   = {1, 2, 2, 0, 0, 1};

static void SetupClock(void);
static void SetupBridge(void);
static void SetupAdc(void);
static void Coast(void);
static void ApplySector(Uint16 sector, Uint16 duty);
static Uint16 SampleAdc(void);
static Uint16 ClampDuty(Uint16 duty);
#ifdef DRV_NFAULT_GPIO
static Uint16 MotorCurrentTripCounts(void);
#endif
static Uint16 IsOvercurrent(Uint16 tripCounts);
static void PublishReadings(Uint16 active, Uint16 sector);

void main(void)
{
    Uint16 i, n, step = 0, blank = 0, publishTicks = 0;
    Uint16 duty = 5, stepTicks = 1200, elapsed = 0;
    Uint16 motorRun = 0, tripCounts = 0, motorDuty = 0, alignDuty = 0;
    Uint16 startTicks = 0, targetTicks = 0;
#ifdef DRV_NFAULT_GPIO
    Uint16 pairs, targetRPM;
#endif
    Uint32 runTicks = 0, rampStartTick = 0, rampElapsed;
    Uint32 offsets[3] = {0UL, 0UL, 0UL};

    DINT;
    IER = 0;
    IFR = 0;

    /* Initialize at entry even on a debugger restart or a COFF build
     * whose loader leaves uninitialized globals in RAM.
     */
    RunCommand = 0;
    TestState = 0;
    MotorMode = 0;
    StartupStage = 0;
    MotorStartBlocked = 0;
    ActiveStepMilliseconds = 0.0f;
    Sector = 0;
    ActiveDutyPercent = 0;
    ActiveShuntSampleValid = 0;
    PhaseScaleValid = 0;
    BusScaleValid = 0;
    CurrentScaleValid = 0;
    for (i = 0; i < 3U; ++i)
    {
        CurrentZero[i] = 0;
    }

    SetupClock();
    SetupBridge();
    SetupAdc();

    /* PWM outputs are held low by trip-zone. Wake the driver and settle. */
    GpioDataRegs.GPASET.all = STARTUP_OUTPUTS;
    for (n = 0; n < 3000U; ++n) { asm(" RPT #59 || NOP"); }

    for (n = 0; n < OFFSET_SAMPLES; ++n)
    {
        if (!SampleAdc()) { TestState = 3; break; }
        for (i = 0; i < 3; ++i) { offsets[i] += CurrentRaw[i]; }
    }
    if (TestState == 0)
    {
        for (i = 0; i < 3; ++i)
        {
            CurrentZero[i] = (Uint16)((offsets[i] + OFFSET_SAMPLES / 2U) /
                                      OFFSET_SAMPLES);
        }
        TestState = 1;
    }
    EPwm1Regs.ETCLR.bit.INT = 1;

    for (;;)
    {
#ifdef DRV_NFAULT_GPIO
        if ((GpioDataRegs.GPADAT.all & DRV_NFAULT_MASK) == 0UL &&
            (TestState == 1U || TestState == 2U || TestState == 5U))
        {
            Coast();
            TestState = 4;
        }
#endif
        if (TestState == 3U || TestState == 4U || TestState == 6U)
        {
            Coast();
            StartupStage = 0;
            ActiveStepMilliseconds = 0.0f;
            RunCommand = 0;
            GpioDataRegs.GPACLEAR.all = STARTUP_OUTPUTS;
            for (;;) { } /* Reset required. Retain readings for diagnosis. */
        }

        if (RunCommand != 1U && TestState == 2U)
        {
            Coast();
            StartupStage = 0;
            ActiveStepMilliseconds = 0.0f;
            TestState = 1;
        }
        if (EPwm1Regs.ETFLG.bit.INT == 0) { continue; }
        EPwm1Regs.ETCLR.bit.INT = 1;
        if (!SampleAdc())
        {
            Coast();
            TestState = 3;
            continue;
        }

        if (TestState == 2U && motorRun && IsOvercurrent(tripCounts))
        {
            Coast();
            PublishReadings(0, step);
            TestState = 6;
            continue;
        }

        if (++publishTicks >= 20U)
        {
            publishTicks = 0;
            PublishReadings(TestState == 2U && blank == 0U, step);
        }

        if (TestState == 5U && RunCommand == 0U) { TestState = 1; }
        if (TestState == 1U && RunCommand == 1U)
        {
            MotorStartBlocked = 0;
            motorRun = MotorMode != 0U;
            if (motorRun)
            {
#ifndef DRV_NFAULT_GPIO
                MotorStartBlocked = 1;
#else
                pairs = MotorPolePairs;
                targetRPM = MotorTargetRPM;
                tripCounts = MotorCurrentTripCounts();
                if (pairs < 1U || pairs > 32U || targetRPM < MOTOR_START_RPM ||
                    targetRPM > 300U || tripCounts == 0U)
                {
                    MotorStartBlocked = 2;
                }
                else
                {
                    /* Six sectors per electrical revolution. Include blanking. */
                    startTicks = (Uint16)((10UL * PWM_HZ) / ((Uint32)pairs * MOTOR_START_RPM));
                    targetTicks = (Uint16)((10UL * PWM_HZ) / ((Uint32)pairs * targetRPM));
                    alignDuty = ClampDuty(MotorAlignDutyPercent);
                    if (alignDuty > 5U) { alignDuty = 5U; }
                    motorDuty = ClampDuty(DutyPercent);
                    if (alignDuty > motorDuty) { alignDuty = motorDuty; }
                    StartupStage = 1;
                }
#endif
                if (MotorStartBlocked != 0U)
                {
                    RunCommand = 0;
                    continue;
                }
            }
            step = 0;
            elapsed = 0;
            runTicks = 0;
            blank = 1;
            TestState = 2;
        }
        if (TestState != 2U) { continue; }

        if (++runTicks >= RUN_TICKS)
        {
            Coast();
            StartupStage = 0;
            ActiveStepMilliseconds = 0.0f;
            TestState = 5;
            continue;
        }
        if (blank != 0U)
        {
            if (!motorRun)
            {
                duty = ClampDuty(DutyPercent);
                stepTicks = StepMilliseconds;
                if (stepTicks < 10U) { stepTicks = 10U; }
                if (stepTicks > 1000U) { stepTicks = 1000U; }
                stepTicks *= (Uint16)(PWM_HZ / 1000UL);
            }
            else if (StartupStage == 1U)
            {
                duty = alignDuty;
                stepTicks = (Uint16)MOTOR_ALIGN_TICKS;
            }
            else
            {
                rampElapsed = runTicks - rampStartTick;
                if (rampElapsed < MOTOR_RAMP_TICKS)
                {
                    stepTicks = startTicks - (Uint16)(((Uint32)(startTicks - targetTicks) *
                                                     rampElapsed) / MOTOR_RAMP_TICKS);
                    duty = alignDuty + (Uint16)(((Uint32)(motorDuty - alignDuty) *
                                                rampElapsed) / MOTOR_RAMP_TICKS);
                }
                else
                {
                    StartupStage = 3;
                    stepTicks = targetTicks;
                    duty = motorDuty;
                }
                --stepTicks;  /* Reserve one tick for all outputs off. */
            }
            ActiveStepMilliseconds = (stepTicks + (StartupStage != 1U ? 1U : 0U)) *
                                     (1000.0f / (float)PWM_HZ);

            ApplySector(step, duty);
            ActiveDutyPercent = duty;
            Sector = step + 1U;
            elapsed = 0;
            blank = 0;
        }
        else if (++elapsed >= stepTicks)
        {
            Coast();  /* All gates off for one PWM period before next sector. */
            if (StartupStage == 1U)
            {
                StartupStage = 2;
                rampStartTick = runTicks + 1UL;
            }
            step = (step + 1U) % 6U;
            blank = 1;
        }
    }
}

static Uint16 ClampDuty(Uint16 duty)
{
    if (duty < 2U) { return 2U; }
    if (duty > 15U) { return 15U; }
    return duty;
}

#ifdef DRV_NFAULT_GPIO
static Uint16 MotorCurrentTripCounts(void)
{
    Uint16 i;
    float counts;
    float shunt = CurrentShuntOhms;
    float gain = CurrentCsaGain;
    float limit = MotorCurrentLimitA;
    if (!(shunt > 0.0f && gain > 0.0f && limit > 0.0f)) { return 0; }
    counts = limit * shunt * gain / ADC_VOLTS_PER_COUNT;
    if (!(counts >= 8.0f && counts <= 1000.0f)) { return 0; }
    for (i = 0; i < 3U; ++i)
    {
        if ((float)CurrentZero[i] <= counts || (float)(4095U - CurrentZero[i]) <= counts)
        {
            return 0;
        }
    }
    return (Uint16)counts;
}
#endif

static Uint16 IsOvercurrent(Uint16 tripCounts)
{
    Uint16 i;
    int delta;
    for (i = 0; i < 3U; ++i)
    {
        delta = (int)CurrentRaw[i] - (int)CurrentZero[i];
        if (delta >= (int)tripCounts || delta <= -(int)tripCounts) { return 1; }
    }
    return 0;
}

static void SetupClock(void)
{
    EALLOW;
    SysCtrlRegs.WDCR = 0x0068;
    SysCtrlRegs.CLKCTL.bit.INTOSC1OFF = 0;
    SysCtrlRegs.CLKCTL.bit.OSCCLKSRCSEL = 0;
    if (SysCtrlRegs.PLLSTS.bit.MCLKSTS != 0)
    {
        SysCtrlRegs.PLLSTS.bit.MCLKCLR = 1;
    }
    SysCtrlRegs.PLLSTS.bit.DIVSEL = 0;
    SysCtrlRegs.PLLSTS.bit.MCLKOFF = 1;
    SysCtrlRegs.PLLCR.bit.DIV = 12;
    while (SysCtrlRegs.PLLSTS.bit.PLLLOCKS != 1) { }
    SysCtrlRegs.PLLSTS.bit.MCLKOFF = 0;
    SysCtrlRegs.PLLSTS.bit.DIVSEL = 2;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    SysCtrlRegs.PCLKCR0.bit.ADCENCLK = 1;
    SysCtrlRegs.PCLKCR1.bit.EPWM1ENCLK = 1;
    SysCtrlRegs.PCLKCR1.bit.EPWM2ENCLK = 1;
    SysCtrlRegs.PCLKCR1.bit.EPWM3ENCLK = 1;
    EDIS;
}

static void SetupBridge(void)
{
    Uint16 i;
    volatile struct EPWM_REGS *pwm;

    EALLOW;
    GpioDataRegs.GPACLEAR.all = STARTUP_OUTPUTS | 0x003FUL;
    GpioCtrlRegs.GPAMUX1.bit.GPIO7 = 0;
    GpioCtrlRegs.GPAMUX1.bit.GPIO12 = 0;
    GpioCtrlRegs.GPADIR.all |= STARTUP_OUTPUTS | 0x003FUL;
    GpioCtrlRegs.GPAMUX1.all &= ~0x0FFFUL;

    GpioCtrlRegs.GPAMUX2.bit.GPIO19 = 0;
    GpioCtrlRegs.GPADIR.bit.GPIO19 = 0;
    GpioCtrlRegs.GPAPUD.bit.GPIO19 = 0;
#ifdef DRV_NFAULT_GPIO
#if DRV_NFAULT_GPIO < 16
    GpioCtrlRegs.GPAMUX1.all &= ~(3UL << (2 * DRV_NFAULT_GPIO));
    GpioCtrlRegs.GPAQSEL1.all &= ~(3UL << (2 * DRV_NFAULT_GPIO));
#else
    GpioCtrlRegs.GPAMUX2.all &= ~(3UL << (2 * (DRV_NFAULT_GPIO - 16)));
    GpioCtrlRegs.GPAQSEL2.all &= ~(3UL << (2 * (DRV_NFAULT_GPIO - 16)));
#endif
    GpioCtrlRegs.GPADIR.all &= ~DRV_NFAULT_MASK;
    GpioCtrlRegs.GPAPUD.all &= ~DRV_NFAULT_MASK;
#endif

    for (i = 0; i < 3U; ++i)
    {
        pwm = Legs[i];
        pwm->TBCTL.all = 0;
        pwm->TBCTL.bit.CTRMODE = 2;
        pwm->TBCTL.bit.SYNCOSEL = 3;
        pwm->TBPRD = PWM_PERIOD;
        pwm->TBCTR = 0;
        pwm->CMPCTL.all = 0;
        pwm->CMPCTL.bit.SHDWAMODE = 1; /* Updated only with the leg tripped. */
        pwm->CMPA.half.CMPA = PWM_PERIOD / 20U;
        pwm->AQCTLA.all = 0;
        pwm->AQCTLA.bit.ZRO = 2;
        pwm->AQCTLA.bit.CAU = 1;
        pwm->AQCTLA.bit.CAD = 2;
        pwm->AQCTLB.all = 0;
        pwm->AQSFRC.bit.RLDCSF = 3;  /* Apply force immediately. */
        pwm->AQCSFRC.all = 0x0005U; /* Force A and B low. */
        pwm->DBCTL.all = 0;         /* No complementary switching in a leg. */
        pwm->TZCTL.bit.TZA = 2;
        pwm->TZCTL.bit.TZB = 2;
        pwm->TZFRC.bit.OST = 1;
    }
    EPwm1Regs.ETSEL.bit.INTSEL = 1; /* TBCTR=0, center of the source pulse. */
    EPwm1Regs.ETSEL.bit.INTEN = 1;
    EPwm1Regs.ETPS.bit.INTPRD = 1;
    GpioCtrlRegs.GPAMUX1.all |= 0x0555UL;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    EDIS;
}

static void Coast(void)
{
    EALLOW;
    EPwm1Regs.TZFRC.bit.OST = 1;
    EPwm2Regs.TZFRC.bit.OST = 1;
    EPwm3Regs.TZFRC.bit.OST = 1;
    EDIS;
    Sector = 0;
    ActiveDutyPercent = 0;
    ActiveShuntSampleValid = 0;
}

static void ApplySector(Uint16 sector, Uint16 duty)
{
    volatile struct EPWM_REGS *source = Legs[SourceLeg[sector]];
    volatile struct EPWM_REGS *sink = Legs[SinkLeg[sector]];

    /* Source: A=PWM, B=low. Sink: A=low, B=high.
     * The floating leg remains tripped, with A=B=low.
     */
    source->CMPA.half.CMPA = (PWM_PERIOD / 100U) * duty;
    source->AQCSFRC.all = 0x0004U;
    sink->AQCSFRC.all = 0x0009U;
    EALLOW;
    sink->TZCLR.bit.OST = 1;
    source->TZCLR.bit.OST = 1;
    EDIS;
}

static void SetupAdc(void)
{
    Uint16 n;
    EALLOW;
    AdcRegs.ADCCTL1.bit.ADCBGPWD = 1;
    AdcRegs.ADCCTL1.bit.ADCREFPWD = 1;
    AdcRegs.ADCCTL1.bit.ADCPWDN = 1;
    AdcRegs.ADCCTL1.bit.ADCENABLE = 1;
    AdcRegs.ADCCTL1.bit.ADCREFSEL = 0;
    AdcRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcRegs.SOCPRICTL.bit.SOCPRIORITY = 8; /* SOC0..7 in fixed priority */
    /* CHSEL: A0..A7 = 0..7, B0..B7 = 8..15. ACQPS=14, software trigger.
     * SOC0 is a throwaway first sample. SOC1..3 are IA, IB, IC.
     * SOC4..7 are VA, VB, VC and VSENVM.
     */
    AdcRegs.ADCSOC0CTL.all = 0;
    AdcRegs.ADCSOC0CTL.bit.CHSEL = 11;
    AdcRegs.ADCSOC0CTL.bit.ACQPS = 14;
    AdcRegs.ADCSOC1CTL.all = 0;
    AdcRegs.ADCSOC1CTL.bit.CHSEL = 11;
    AdcRegs.ADCSOC1CTL.bit.ACQPS = 14;
    AdcRegs.ADCSOC2CTL.all = 0;
    AdcRegs.ADCSOC2CTL.bit.CHSEL = 9;
    AdcRegs.ADCSOC2CTL.bit.ACQPS = 14;
    AdcRegs.ADCSOC3CTL.all = 0;
    AdcRegs.ADCSOC3CTL.bit.CHSEL = 0;
    AdcRegs.ADCSOC3CTL.bit.ACQPS = 14;
    AdcRegs.ADCSOC4CTL.all = 0;
    AdcRegs.ADCSOC4CTL.bit.CHSEL = 7;
    AdcRegs.ADCSOC4CTL.bit.ACQPS = 14;
    AdcRegs.ADCSOC5CTL.all = 0;
    AdcRegs.ADCSOC5CTL.bit.CHSEL = 3;
    AdcRegs.ADCSOC5CTL.bit.ACQPS = 14;
    AdcRegs.ADCSOC6CTL.all = 0;
    AdcRegs.ADCSOC6CTL.bit.CHSEL = 1;
    AdcRegs.ADCSOC6CTL.bit.ACQPS = 14;
    AdcRegs.ADCSOC7CTL.all = 0;
    AdcRegs.ADCSOC7CTL.bit.CHSEL = 6;
    AdcRegs.ADCSOC7CTL.bit.ACQPS = 14;
    AdcRegs.ADCINTSOCSEL1.all = 0;
    AdcRegs.INTSEL1N2.bit.INT1SEL = 7;
    AdcRegs.INTSEL1N2.bit.INT1CONT = 0;
    AdcRegs.INTSEL1N2.bit.INT1E = 1;
    AdcRegs.ADCINTFLGCLR.bit.ADCINT1 = 1;
    EDIS;
    for (n = 0; n < 1500U; ++n) { asm(" RPT #59 || NOP"); }
}

static Uint16 SampleAdc(void)
{
    Uint16 wait = ADC_WAIT_POLLS;
    AdcRegs.ADCSOCFRC1.all = 0x00FFU;
    while (AdcRegs.ADCINTFLG.bit.ADCINT1 == 0 && wait != 0U) { --wait; }
    if (AdcRegs.ADCINTFLG.bit.ADCINT1 == 0) { return 0; }

    CurrentRaw[0] = AdcResult.ADCRESULT1;
    CurrentRaw[1] = AdcResult.ADCRESULT2;
    CurrentRaw[2] = AdcResult.ADCRESULT3;
    PhaseRaw[0] = AdcResult.ADCRESULT4;
    PhaseRaw[1] = AdcResult.ADCRESULT5;
    PhaseRaw[2] = AdcResult.ADCRESULT6;
    BusRaw = AdcResult.ADCRESULT7;
    AdcRegs.ADCINTFLGCLR.bit.ADCINT1 = 1;
    return 1;
}

static void PublishReadings(Uint16 active, Uint16 sector)
{
    Uint16 i;
    float phaseRatio = PhaseDividerRatio;
    float busRatio = BusDividerRatio;
    float currentVoltsPerAmp = CurrentShuntOhms * CurrentCsaGain;
    float ampsPerVolt = currentVoltsPerAmp > 0.0f ?
                       1.0f / currentVoltsPerAmp : 0.0f;

    PhaseScaleValid = phaseRatio > 0.0f;
    BusScaleValid = busRatio > 0.0f;
    CurrentScaleValid = currentVoltsPerAmp > 0.0f;
    ActiveShuntSampleValid = active && CurrentScaleValid;
    for (i = 0; i < 3U; ++i)
    {
        PhaseSenseV[i] = PhaseRaw[i] * ADC_VOLTS_PER_COUNT;
        CurrentSenseV[i] = CurrentRaw[i] * ADC_VOLTS_PER_COUNT;
        PhaseV[i] = PhaseScaleValid ? PhaseSenseV[i] * phaseRatio : 0.0f;
        CurrentA[i] = ((float)CurrentRaw[i] - CurrentZero[i]) *
                      ADC_VOLTS_PER_COUNT * ampsPerVolt;
    }
    BusSenseV = BusRaw * ADC_VOLTS_PER_COUNT;
    BusV = BusScaleValid ? BusSenseV * busRatio : 0.0f;
    LineAB_V = PhaseV[0] - PhaseV[1];
    LineBC_V = PhaseV[1] - PhaseV[2];
    LineCA_V = PhaseV[2] - PhaseV[0];
    ActiveShuntA = ActiveShuntSampleValid ? CurrentA[SinkLeg[sector]] : 0.0f;
}
