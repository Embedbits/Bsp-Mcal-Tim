/**
 * \author Mr.Nobody
 * \file ItTest_Tim.c
 * \ingroup Tim
 * \brief Integration tests of Timer (TIM) module on target (STM32C0).
 *
 * Tim module runs on the MCU together with real RCC, NVIC and GPIO modules and
 * hardware. Tests verify behavior which cannot be verified by unit tests
 * (emulated registers): counter clocking from the RCC kernel clock (prescaler),
 * counting, update / capture / compare / trigger / break events, interrupts with
 * user callbacks on the STM32C0 interrupt lines, repetition counter, one pulse mode,
 * master / slave synchronization of timers and timer output signal on the pin
 * (forced output, polarity, main output and idle state, PWM).
 *
 * No external wiring: the timer output is read back by the GPIO input data register
 * (the input stage is active in alternate function mode). The STM32G4 tests of a wired
 * timer pair (input capture of a PWM, encoder interface) are not part of the set.
 *
 * Used resources:
 * - TIM3 - reference time base 1 MHz (16-bit, period 62.5 ms, \ref ItTim_Wait_RefTime),
 *          master of TIM1 (TIM1 ITR2 = TIM3_TRGO)
 * - TIM1 - advanced timer: channel 1 output on PA8 (alternate function 2), repetition
 *          counter, slave of TIM3, interrupt lines TIM1_BRK_UP_TRG_COM and TIM1_CC
 * - TIM14 - one-channel timer without master / slave mode
 * - TIM16 / TIM17 - interrupts on their own lines
 * - TIM2 - 32-bit counter (STM32C051 / C071 / C091 / C092 only)
 * - TIM15 - interrupt on its own line (STM32C091 / C092 only)
 *
 * TIM1, TIM3, TIM14, TIM16, TIM17 and PA8 are present on every STM32C0 line. The timers
 * are stopped while the core is halted (ItTarget_Tim.c).
 *
 * \note Expected frequencies are exact if the timer kernel clock is an integer
 *       multiple of 1 MHz (default clock configuration of Rcc_Init: 48 MHz).
 * \note The tests are only compiled and linked for STM32C0 (no STM32C0 board in the
 *       inventory), they were never run on hardware; PA8 is not checked against a board.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Tim_Port.h"                       /* Module under test              */
#include "Gpio_Port.h"                      /* Pin level of timer output      */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void ItTim_Get_TimeBaseConfig    ( tim_PeriphConfig_t * const timConfig,
                                          tim_PeriphId_t periphId,
                                          tim_FreqHz_t timerFreq,
                                          tim_FreqHz_t refreshFreq );
static void ItTim_Init_TimeBase         ( tim_PeriphId_t periphId, tim_FreqHz_t timerFreq, tim_FreqHz_t refreshFreq );
static void ItTim_Init_PinChannel       ( tim_ChannelMode_t channelMode,
                                          tim_Polarity_t outputPolarity,
                                          tim_Polarity_t idleState );
static void ItTim_Apply_UpdateEvent     ( tim_PeriphId_t periphId );
static void ItTim_Wait_RefTime          ( tim_Counter_t waitTime_us );
static void ItTim_Wait_UpdateFlag       ( tim_PeriphId_t periphId, tim_FlagState_t * const updateFlag );
static void ItTim_Wait_CallbackCount    ( volatile const uint32_t * const callbackCnt, uint32_t expectedCnt );
static void ItTim_WaitPinSettled        ( void );
static void ItTim_Check_PinLevel        ( gpio_PinLevel_t expectedLevel );

static void ItTim_UpdateCallback        ( void );
static void ItTim_Update2Callback       ( void );
static void ItTim_CaptureCompareCallback( tim_OvercaptureFlag_t overcaptureFlag );
static void ItTim_TriggerCallback       ( void );
static void ItTim_BreakCallback         ( void );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/*------------------------------ Timers --------------------------------------*/

/** Reference timer (16-bit), counts microseconds, master of IT_TIM_SLAVE */
#define IT_TIM_REF                          ( TIM_PERIPH_3 )

/** Advanced timer with channel 1 output on IT_TIM_PWM_PIN */
#define IT_TIM_ADV                          ( TIM_PERIPH_1 )

/** Timer with slave mode controller, slave of IT_TIM_REF */
#define IT_TIM_SLAVE                        ( TIM_PERIPH_1 )

/** Trigger input of IT_TIM_SLAVE connected to TRGO of IT_TIM_REF (TIM1 ITR2 = TIM3_TRGO) */
#define IT_TIM_SLAVE_ITR                    ( TIM_TRIGGER_INPUT_TIM1_ITR2_TIM3_TRGO )

/** One-channel timer without master / slave mode */
#define IT_TIM_SINGLE                       ( TIM_PERIPH_14 )

/** Timers with own interrupt lines (TIM16 / TIM17) */
#define IT_TIM_LINE_A                       ( TIM_PERIPH_16 )
#define IT_TIM_LINE_B                       ( TIM_PERIPH_17 )

/** TIM1 channel 1 on PA8 (alternate function 2) */
#define IT_TIM_PWM_PIN                      ( TIM_1_CH1_PA8 )
#define IT_TIM_PWM_PORT                     ( GPIO_PORT_A )
#define IT_TIM_PWM_PIN_ID                   ( GPIO_PIN_ID_8 )

/*------------------------------ Timing --------------------------------------*/

/** Counter frequency of the reference timer [Hz] (1 count = 1 us) */
#define IT_TIM_REF_FREQ_HZ                  ( 1000000u )

/** Refresh frequency of the reference timer [Hz] (period 62500 us - the 16-bit counter does not overflow during
 *  the longest wait of the tests) */
#define IT_TIM_REF_REFRESH_HZ               ( 16u )

/** Counter frequency of timers under test [Hz] */
#define IT_TIM_FREQ_HZ                      ( 1000000u )

/** Refresh frequency of timers under test [Hz] (period 1000 counts) */
#define IT_TIM_REFRESH_HZ                   ( 1000u )

/** Auto-reload value for IT_TIM_FREQ_HZ / IT_TIM_REFRESH_HZ */
#define IT_TIM_PERIOD                       ( ( IT_TIM_FREQ_HZ / IT_TIM_REFRESH_HZ ) - 1u )

/** Slow counter frequency [Hz] and its refresh frequency [Hz] (period 1 s) */
#define IT_TIM_SLOW_FREQ_HZ                 ( 10000u )
#define IT_TIM_SLOW_REFRESH_HZ              ( 1u )

/** Ratio of the reference and the slow counter frequency */
#define IT_TIM_SLOW_RATIO                   ( IT_TIM_REF_FREQ_HZ / IT_TIM_SLOW_FREQ_HZ )

/** Refresh frequency of the long period [Hz] (50000 counts at IT_TIM_FREQ_HZ) */
#define IT_TIM_LONG_REFRESH_HZ              ( 20u )

/** Refresh frequency of the re-initialization [Hz] and its period */
#define IT_TIM_REINIT_REFRESH_HZ            ( 100u )
#define IT_TIM_REINIT_PERIOD                ( ( IT_TIM_FREQ_HZ / IT_TIM_REINIT_REFRESH_HZ ) - 1u )

/** Wait times [us] */
#define IT_TIM_TIME_1MS                     ( 1000u )
#define IT_TIM_TIME_10MS                    ( 10000u )
#define IT_TIM_TIME_50MS                    ( 50000u )

/** Counts of the slow counter in 10 ms */
#define IT_TIM_SLOW_COUNT_10MS              ( IT_TIM_TIME_10MS / IT_TIM_SLOW_RATIO )

/** Tolerance of counts compared with the reference time [counts] */
#define IT_TIM_COUNT_TOL                    ( 2u )

/** Down-counting: start value, expected value after 10 ms and its tolerance [counts] */
#define IT_TIM_DOWN_START                   ( 40000u )
#define IT_TIM_DOWN_EXPECTED                ( IT_TIM_DOWN_START - IT_TIM_TIME_10MS )
#define IT_TIM_DOWN_TOL                     ( 200u )

/** Tolerance of the counter of the slave 1 ms after the start of the master [counts] */
#define IT_TIM_TRIGGER_TOL                  ( 50u )

/** Update events in 50 ms at IT_TIM_REFRESH_HZ */
#define IT_TIM_UPDATES_50MS                 ( IT_TIM_TIME_50MS / ( IT_TIM_PERIOD + 1u ) )

/** Repetition counter (update event every 10th overflow) and the refresh frequency of its counter [Hz] */
#define IT_TIM_REP_CNT                      ( 9u )
#define IT_TIM_REP_REFRESH_HZ               ( IT_TIM_REFRESH_HZ * ( IT_TIM_REP_CNT + 1u ) )

/** Counter preset of the update event test, compare value and capture preset [counts] */
#define IT_TIM_COUNTER_PRESET               ( 500u )
#define IT_TIM_COMPARE_VALUE                ( 500u )
#define IT_TIM_CAPTURE_PRESET               ( 432u )

/** Counts of update / capture compare callbacks waited for */
#define IT_TIM_UPDATE_CALLBACK_CNT          ( 3u )
#define IT_TIM_CC_CALLBACK_CNT              ( 2u )

/** Count of update events of the master generated by software */
#define IT_TIM_MASTER_EVENT_CNT             ( 5u )

/** Maximal count of wait loop iterations (timeout of waiting for hardware event, at least 0.2 s at 48 MHz) */
#define IT_TIM_WAIT_LOOPS                   ( 1000000u )

/** Count of wait loop iterations until pin level is settled */
#define IT_TIM_SETTLE_LOOPS                 ( 2000u )

/** Count of samples of a constant pin level */
#define IT_TIM_CONST_SAMPLES                ( 1000u )

/** Count of samples of PWM pin level */
#define IT_TIM_PWM_SAMPLES                  ( 20000u )

/** Counter margin around PWM edges where pin level is not evaluated [counts] */
#define IT_TIM_PWM_EDGE_MARGIN              ( 20u )

/** Minimal count of evaluated samples in each PWM level */
#define IT_TIM_PWM_MIN_SAMPLES              ( 100u )

/** Duty cycles 25 % and 100 % [c%] */
#define IT_TIM_DUTY_25                      ( 2500u )
#define IT_TIM_DUTY_100                     ( 10000u )

/*------------------------------ TIM2 ----------------------------------------*/

/** Largest value of a 16-bit counter */
#define IT_TIM_16BIT_MAX                    ( 0xFFFFu )

/** Refresh frequency of TIM2 [Hz] and its period (999999 counts, beyond 16 bits) */
#define IT_TIM_32BIT_REFRESH_HZ             ( 1u )
#define IT_TIM_32BIT_PERIOD                 ( ( IT_TIM_FREQ_HZ / IT_TIM_32BIT_REFRESH_HZ ) - 1u )

/* ============================== MACROS ==================================== */

/* ========================== LOCAL VARIABLES =============================== */

/** Count of update callback calls */
static volatile uint32_t                itTim_UpdateCallbackCnt     = 0u;

/** Count of update callback calls of the second timer */
static volatile uint32_t                itTim_Update2CallbackCnt    = 0u;

/** Count of capture / compare callback calls */
static volatile uint32_t                itTim_CcCallbackCnt         = 0u;

/** Over-capture flag of the last capture / compare callback call */
static volatile tim_OvercaptureFlag_t   itTim_CcOvercapture         = TIM_OVERCAPTURE_ACTIVE;

/** Count of trigger callback calls */
static volatile uint32_t                itTim_TriggerCallbackCnt    = 0u;

/** Count of break callback calls */
static volatile uint32_t                itTim_BreakCallbackCnt      = 0u;

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    itTim_UpdateCallbackCnt  = 0u;
    itTim_Update2CallbackCnt = 0u;
    itTim_CcCallbackCnt      = 0u;
    itTim_CcOvercapture      = TIM_OVERCAPTURE_ACTIVE;
    itTim_TriggerCallbackCnt = 0u;
    itTim_BreakCallbackCnt   = 0u;
}


void tearDown( void )
{
    /* Every test case runs after system reset, timers are in reset state */
}

/* =============================== TESTS ==================================== */

/*----------------------------- Initialization -------------------------------*/

/**
 * \brief   Tim_Init() on target configures time base.
 *
 * \details Initializes TIM3 with counter frequency 1 MHz and refresh frequency 1 kHz,
 *          reads the configuration back.
 *
 * \par Expected results
 * - Counter frequency 1 MHz, period 999, refresh frequency 1 kHz.
 * - Counter is not started by initialization (state inactive).
 */
void It_Tim_Init_TimeBase_FrequencyAndPeriodReadBack( void )
{
    tim_FreqHz_t        timerFreq   = 0u;
    tim_FreqHz_t        refreshFreq = 0u;
    tim_Counter_t       period      = 0u;
    tim_FunctionState_t periphState = TIM_FUNCTION_ACTIVE;

    ItTim_Init_TimeBase( IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_ClkInternal( IT_TIM_REF, &timerFreq ) );
    TEST_ASSERT_EQUAL_UINT32( IT_TIM_FREQ_HZ, timerFreq );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Period( IT_TIM_REF, &period ) );
    TEST_ASSERT_EQUAL_UINT32( IT_TIM_PERIOD, period );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_RefreshFreq( IT_TIM_REF, &refreshFreq ) );
    TEST_ASSERT_EQUAL_UINT32( IT_TIM_REFRESH_HZ, refreshFreq );

    /* Counter is not started by initialization */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_PeriphState( IT_TIM_REF, &periphState ) );
    TEST_ASSERT_EQUAL( TIM_FUNCTION_INACTIVE, periphState );
}


/**
 * \brief   Tim_Init() rejects running timer.
 *
 * \details Initializes and starts TIM3, then initializes it again.
 *
 * \par Expected results
 * - Second Tim_Init(): TIM_REQUEST_ERROR.
 */
void It_Tim_Init_RunningTimer_ReturnsError( void )
{
    tim_PeriphConfig_t timConfig;

    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_ERROR, Tim_Init( &timConfig ) );
}


/**
 * \brief   Prescaler is effective from the first counter period.
 *
 * \details TIM1 initialized with 10 kHz counter and 1 s period. TIM1 and reference
 *          TIM3 (1 MHz) are started, TIM1 is paused after 10 ms.
 *
 * \par Expected results
 * - No update flag of TIM1 (prescaler loaded by Tim_Init, counter did not run at
 *   kernel clock).
 * - TIM1 counter = 100 +- 2.
 */
void It_Tim_Init_FirstPeriod_RunsAtTimerFrequency( void )
{
    tim_PeriphConfig_t timConfig;
    tim_FlagState_t    updateFlag = TIM_FLAG_ACTIVE;
    tim_Counter_t      counter    = 0u;

    ItTim_Init_TimeBase( IT_TIM_REF, IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ );

    /* Timer 10 kHz, period 1 s - Tim_Init loads prescaler and clears update flag */
    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_SLAVE, IT_TIM_SLOW_FREQ_HZ, IT_TIM_SLOW_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SLAVE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF   ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_10MS );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_SLAVE ) );

    /* Prescaler must be effective from the start - no overflow within 10 ms */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Flag( IT_TIM_SLAVE, TIM_IRQ_UPDATE, &updateFlag ) );
    TEST_ASSERT_EQUAL_MESSAGE( TIM_FLAG_INACTIVE,
                               updateFlag,
                               "Prescaler not loaded by Tim_Init (counter ran at kernel clock)" );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_SLAVE, &counter ) );
    TEST_ASSERT_UINT32_WITHIN( IT_TIM_COUNT_TOL, IT_TIM_SLOW_COUNT_10MS, counter );
}


/**
 * \brief   Tim_Deinit() on target resets the timer.
 *
 * \details Initializes TIM3, enables update interrupt, starts the timer, deinitializes
 *          it and initializes it again with refresh frequency 100 Hz.
 *
 * \par Expected results
 * - Update interrupt is disabled (peripheral reset state).
 * - Period = 9999 (new configuration applied).
 */
void It_Tim_Deinit_InitializedTimer_PeripheralReset( void )
{
    tim_PeriphConfig_t  timConfig;
    tim_FunctionState_t irqState = TIM_FUNCTION_ACTIVE;
    tim_Counter_t       period   = 0u;

    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_REF, TIM_IRQ_UPDATE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Deinit( &timConfig ) );

    /* Re-initialization with other period - interrupt enable is in reset state */
    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REINIT_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_IrqState( IT_TIM_REF, TIM_IRQ_UPDATE, &irqState ) );
    TEST_ASSERT_EQUAL( TIM_FUNCTION_INACTIVE, irqState );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Period( IT_TIM_REF, &period ) );
    TEST_ASSERT_EQUAL_UINT32( IT_TIM_REINIT_PERIOD, period );
}

/*----------------------------- Counter control ------------------------------*/

/**
 * \brief   Started timer counts from internal clock.
 *
 * \details Initializes TIM3 (1 MHz), starts it and waits 1 ms.
 *
 * \par Expected results
 * - State active, counter >= 1000.
 */
void It_Tim_Start_InternalClock_CounterIncrements( void )
{
    tim_Counter_t       counter     = 0u;
    tim_FunctionState_t periphState = TIM_FUNCTION_INACTIVE;

    ItTim_Init_TimeBase( IT_TIM_REF, IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_PeriphState( IT_TIM_REF, &periphState ) );
    TEST_ASSERT_EQUAL( TIM_FUNCTION_ACTIVE, periphState );

    ItTim_Wait_RefTime( IT_TIM_TIME_1MS );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_REF, &counter ) );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_TIME_1MS, counter );
}


/**
 * \brief   Tim_Pause() stops counting and keeps the counter value.
 *
 * \details
 * 1. Starts TIM3 (1 MHz), waits 1 ms, pauses it, reads the counter twice with delay.
 * 2. Starts TIM3 again and waits next 1 ms.
 *
 * \par Expected results
 * 1. Counter >= 1000 and does not change while paused.
 * 2. Counting resumes from the paused value (counter >= paused value + 1000).
 */
void It_Tim_Pause_RunningCounter_CounterValueKept( void )
{
    tim_Counter_t counterPaused = 0u;
    tim_Counter_t counterLater  = 0u;

    ItTim_Init_TimeBase( IT_TIM_REF, IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_1MS );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_REF ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_REF, &counterPaused ) );
    ItTim_WaitPinSettled();
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_REF, &counterLater ) );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_TIME_1MS, counterPaused );
    TEST_ASSERT_EQUAL_UINT32( counterPaused, counterLater );

    /* Start resumes counting from the paused value */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );
    ItTim_Wait_RefTime( counterPaused + IT_TIM_TIME_1MS );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_REF, &counterLater ) );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( counterPaused + IT_TIM_TIME_1MS, counterLater );
}


/**
 * \brief   Tim_Stop() stops counting and resets the counter.
 *
 * \details Starts TIM3 (1 MHz), waits 1 ms and stops it.
 *
 * \par Expected results
 * - State inactive, counter 0 (also after delay).
 */
void It_Tim_Stop_RunningCounter_CounterResetAndStopped( void )
{
    tim_Counter_t       counter     = 1u;
    tim_FunctionState_t periphState = TIM_FUNCTION_ACTIVE;

    ItTim_Init_TimeBase( IT_TIM_REF, IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_1MS );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Stop( IT_TIM_REF ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_PeriphState( IT_TIM_REF, &periphState ) );
    TEST_ASSERT_EQUAL( TIM_FUNCTION_INACTIVE, periphState );

    ItTim_WaitPinSettled();
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_REF, &counter ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, counter );
}


/**
 * \brief   Down-counting timer decrements the counter.
 *
 * \details TIM1 (1 MHz, period 50000) set to down-counting, counter preset to 40000.
 *          TIM1 and reference TIM3 are started, TIM1 is paused after 10 ms.
 *
 * \par Expected results
 * - Direction reads back down.
 * - TIM1 counter = 30000 +- 200.
 */
void It_Tim_Set_CounterDirection_Down_CounterDecrements( void )
{
    tim_Counter_t    counter    = 0u;
    tim_CounterDir_t counterDir = TIM_COUNTER_DIR_UP;

    ItTim_Init_TimeBase( IT_TIM_REF,   IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ  );
    ItTim_Init_TimeBase( IT_TIM_SLAVE, IT_TIM_FREQ_HZ,     IT_TIM_LONG_REFRESH_HZ );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_CounterDirection( IT_TIM_SLAVE, TIM_COUNTER_DIR_DOWN ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_CounterDirection( IT_TIM_SLAVE, &counterDir ) );
    TEST_ASSERT_EQUAL( TIM_COUNTER_DIR_DOWN, counterDir );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_Counter( IT_TIM_SLAVE, IT_TIM_DOWN_START ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SLAVE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF   ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_10MS );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_SLAVE ) );

    /* 10 ms at 1 MHz: 40000 -> ~30000 */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_SLAVE, &counter ) );
    TEST_ASSERT_UINT32_WITHIN( IT_TIM_DOWN_TOL, IT_TIM_DOWN_EXPECTED, counter );
}


/**
 * \brief   Two timers count with ratio of their counter frequencies.
 *
 * \details TIM3 (1 MHz) and TIM14 (10 kHz) are started together and paused after
 *          50 ms.
 *
 * \par Expected results
 * - TIM14 counter = TIM3 counter / 100 +- 2.
 */
void It_Tim_Set_ClkInternal_TwoTimers_CountRatioMatchesFrequencies( void )
{
    tim_Counter_t refCounter    = 0u;
    tim_Counter_t singleCounter = 0u;

    /* 1 MHz reference and 10 kHz one-channel timer, both without overflow */
    ItTim_Init_TimeBase( IT_TIM_REF,    IT_TIM_REF_FREQ_HZ,  IT_TIM_REF_REFRESH_HZ  );
    ItTim_Init_TimeBase( IT_TIM_SINGLE, IT_TIM_SLOW_FREQ_HZ, IT_TIM_SLOW_REFRESH_HZ );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SINGLE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF    ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_50MS );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_REF    ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_SINGLE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_REF,    &refCounter    ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_SINGLE, &singleCounter ) );

    TEST_ASSERT_UINT32_WITHIN( IT_TIM_COUNT_TOL, refCounter / IT_TIM_SLOW_RATIO, singleCounter );
}


/**
 * \brief   One pulse mode stops the counter at update event.
 *
 * \details TIM1 (1 MHz, period 1 ms) in one pulse mode is started, the test waits
 *          until it stops.
 *
 * \par Expected results
 * - State inactive before timeout, update flag active, counter 0.
 */
void It_Tim_Set_OnePulseModeActive_CounterStopsAfterUpdate( void )
{
    tim_FunctionState_t periphState = TIM_FUNCTION_ACTIVE;
    tim_FlagState_t     updateFlag  = TIM_FLAG_INACTIVE;
    tim_Counter_t       counter     = 1u;

    ItTim_Init_TimeBase( IT_TIM_SLAVE, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_OnePulseModeActive( IT_TIM_SLAVE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SLAVE ) );

    for( uint32_t loopIdx = 0u;
         ( IT_TIM_WAIT_LOOPS     >  loopIdx     ) &&
         ( TIM_FUNCTION_INACTIVE != periphState );
         loopIdx++ )
    {
        TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_PeriphState( IT_TIM_SLAVE, &periphState ) );
    }

    TEST_ASSERT_EQUAL( TIM_FUNCTION_INACTIVE, periphState );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Flag( IT_TIM_SLAVE, TIM_IRQ_UPDATE, &updateFlag ) );
    TEST_ASSERT_EQUAL( TIM_FLAG_ACTIVE, updateFlag );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_SLAVE, &counter ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, counter );
}

/*--------------------------- Update event and flags -------------------------*/

/**
 * \brief   Software update event resets the counter and sets update flag.
 *
 * \details TIM3 counter preset to 500, update event generated, update flag cleared.
 *
 * \par Expected results
 * - Counter 0, update flag active after the event.
 * - Update flag inactive after clearing.
 */
void It_Tim_Generate_Event_Update_CounterResetAndFlagSet( void )
{
    tim_FlagState_t updateFlag = TIM_FLAG_INACTIVE;
    tim_Counter_t   counter    = 1u;

    ItTim_Init_TimeBase( IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_Counter( IT_TIM_REF, IT_TIM_COUNTER_PRESET ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_REF, TIM_EVENT_UPDATE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_REF, &counter ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, counter );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Flag( IT_TIM_REF, TIM_IRQ_UPDATE, &updateFlag ) );
    TEST_ASSERT_EQUAL( TIM_FLAG_ACTIVE, updateFlag );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Clear_Flag( IT_TIM_REF, TIM_IRQ_UPDATE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Flag( IT_TIM_REF, TIM_IRQ_UPDATE, &updateFlag ) );
    TEST_ASSERT_EQUAL( TIM_FLAG_INACTIVE, updateFlag );
}


/**
 * \brief   Counter overflow sets update flag.
 *
 * \details TIM14 (1 MHz, period 1 ms) is started, the test waits for update flag.
 *
 * \par Expected results
 * - Update flag inactive before start, active after overflow (before timeout).
 */
void It_Tim_Get_Flag_CounterOverflow_UpdateFlagActive( void )
{
    tim_FlagState_t updateFlag = TIM_FLAG_INACTIVE;

    ItTim_Init_TimeBase( IT_TIM_SINGLE, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Flag( IT_TIM_SINGLE, TIM_IRQ_UPDATE, &updateFlag ) );
    TEST_ASSERT_EQUAL( TIM_FLAG_INACTIVE, updateFlag );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SINGLE ) );
    ItTim_Wait_UpdateFlag( IT_TIM_SINGLE, &updateFlag );

    TEST_ASSERT_EQUAL( TIM_FLAG_ACTIVE, updateFlag );
}


/**
 * \brief   UIF remapping copies overflow flag to the counter register.
 *
 * \details TIM3 (1 MHz, period 1 ms) with UIF remap active. Reads counter with
 *          overflow flag, starts the timer, waits for overflow, pauses it and reads
 *          counter with overflow flag again.
 *
 * \par Expected results
 * - Overflow flag inactive before start.
 * - Overflow flag active after overflow, counter <= period (flag bit not part of the
 *   counter value).
 */
void It_Tim_Get_CounterWithOverflow_UifRemap_OverflowFlagInCounter( void )
{
    tim_FlagState_t overflowFlag = TIM_FLAG_INACTIVE;
    tim_FlagState_t updateFlag   = TIM_FLAG_INACTIVE;
    tim_Counter_t   counter      = 0u;

    ItTim_Init_TimeBase( IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UifRemapActive( IT_TIM_REF ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_CounterWithOverflow( IT_TIM_REF, &counter, &overflowFlag ) );
    TEST_ASSERT_EQUAL( TIM_FLAG_INACTIVE, overflowFlag );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );
    ItTim_Wait_UpdateFlag( IT_TIM_REF, &updateFlag );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_REF ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_CounterWithOverflow( IT_TIM_REF, &counter, &overflowFlag ) );
    TEST_ASSERT_EQUAL( TIM_FLAG_ACTIVE, overflowFlag );
    TEST_ASSERT_LESS_OR_EQUAL_UINT32( IT_TIM_PERIOD, counter );
}

/*---------------------------- Update interrupt ------------------------------*/

/**
 * \brief   Update interrupt calls the update callback.
 *
 * \details TIM14 (1 MHz, period 1 ms) with update callback and update interrupt
 *          enabled is started, the test waits for 3 callbacks.
 *
 * \par Expected results
 * - Update interrupt state active.
 * - Update callback called at least 3x.
 */
void It_Tim_Set_IrqActive_UpdateInterrupt_CallbackCalled( void )
{
    tim_FunctionState_t irqState = TIM_FUNCTION_INACTIVE;

    ItTim_Init_TimeBase( IT_TIM_SINGLE, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( IT_TIM_SINGLE, ItTim_UpdateCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_SINGLE, TIM_IRQ_UPDATE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_IrqState( IT_TIM_SINGLE, TIM_IRQ_UPDATE, &irqState ) );
    TEST_ASSERT_EQUAL( TIM_FUNCTION_ACTIVE, irqState );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SINGLE ) );
    ItTim_Wait_CallbackCount( &itTim_UpdateCallbackCnt, IT_TIM_UPDATE_CALLBACK_CNT );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_UPDATE_CALLBACK_CNT, itTim_UpdateCallbackCnt );
}


/**
 * \brief   Disabled update interrupt does not call the callback.
 *
 * \details TIM14 with update callback, update interrupt enabled and disabled. The
 *          timer is started, the test waits for update flag.
 *
 * \par Expected results
 * - Update flag active (overflow occurred, flag not cleared by interrupt handler).
 * - Update callback is not called.
 */
void It_Tim_Set_IrqInactive_UpdateInterrupt_CallbackNotCalled( void )
{
    tim_FlagState_t updateFlag = TIM_FLAG_INACTIVE;

    ItTim_Init_TimeBase( IT_TIM_SINGLE, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( IT_TIM_SINGLE, ItTim_UpdateCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive  ( IT_TIM_SINGLE, TIM_IRQ_UPDATE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqInactive( IT_TIM_SINGLE, TIM_IRQ_UPDATE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SINGLE ) );

    /* Overflow occurred (flag stays active - not cleared by interrupt handler) */
    ItTim_Wait_UpdateFlag( IT_TIM_SINGLE, &updateFlag );

    TEST_ASSERT_EQUAL( TIM_FLAG_ACTIVE, updateFlag );
    TEST_ASSERT_EQUAL_UINT32( 0u, itTim_UpdateCallbackCnt );
}


/**
 * \brief   Update callback rate matches refresh frequency.
 *
 * \details TIM14 (refresh 1 kHz) with update interrupt and reference TIM3 are started,
 *          TIM14 is paused after 50 ms.
 *
 * \par Expected results
 * - Update callback called 50x +- 2.
 */
void It_Tim_Set_UpdateCallback_UpdateRateMatchesRefreshFreq( void )
{
    ItTim_Init_TimeBase( IT_TIM_REF,    IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ );
    ItTim_Init_TimeBase( IT_TIM_SINGLE, IT_TIM_FREQ_HZ,     IT_TIM_REFRESH_HZ     );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( IT_TIM_SINGLE, ItTim_UpdateCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_SINGLE, TIM_IRQ_UPDATE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SINGLE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF    ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_50MS );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_SINGLE ) );

    /* 50 ms at 1 kHz refresh frequency */
    TEST_ASSERT_UINT32_WITHIN( IT_TIM_COUNT_TOL, IT_TIM_UPDATES_50MS, itTim_UpdateCallbackCnt );
}


/**
 * \brief   Repetition counter divides update event rate.
 *
 * \details TIM1 (1 MHz, period 100 us) with repetition counter 9 (update event every
 *          10th overflow = 1 ms) and update interrupt. TIM1 and reference TIM3 are
 *          started, TIM1 is paused after 50 ms.
 *
 * \par Expected results
 * - Repetition counter reads back 9.
 * - Update callback called 50x +- 2.
 */
void It_Tim_Set_RepetitionCounter_Rep9_UpdateRateDividedBy10( void )
{
    tim_RepCnt_t repetitionCnt = 0u;

    ItTim_Init_TimeBase( IT_TIM_REF, IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ );

    /* Counter period 100 us, update event every 10th overflow (1 ms) */
    ItTim_Init_TimeBase( IT_TIM_ADV, IT_TIM_FREQ_HZ, IT_TIM_REP_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_RepetitionCounter( IT_TIM_ADV, IT_TIM_REP_CNT ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_RepetitionCounter( IT_TIM_ADV, &repetitionCnt ) );
    TEST_ASSERT_EQUAL_UINT16( IT_TIM_REP_CNT, repetitionCnt );
    ItTim_Apply_UpdateEvent( IT_TIM_ADV );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( IT_TIM_ADV, ItTim_UpdateCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_ADV, TIM_IRQ_UPDATE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_ADV ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_50MS );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_ADV ) );

    TEST_ASSERT_UINT32_WITHIN( IT_TIM_COUNT_TOL, IT_TIM_UPDATES_50MS, itTim_UpdateCallbackCnt );
}

/*------------------------ Output compare and capture ------------------------*/

/**
 * \brief   Compare match calls capture / compare callback.
 *
 * \details TIM3 (1 MHz, period 1 ms) channel 1 in output frozen mode, compare value
 *          500, CC1 interrupt with callback enabled. The timer is started, the test
 *          waits for 2 callbacks.
 *
 * \par Expected results
 * - Compare value reads back 500.
 * - Callback called at least 2x, over-capture inactive.
 */
void It_Tim_Set_CompareValue_CompareMatch_CaptureCompareCallbackCalled( void )
{
    tim_PeriphConfig_t timConfig;
    tim_Counter_t      compareValue = 0u;

    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelState = TIM_FUNCTION_ACTIVE;
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelMode  = TIM_CHANNEL_MODE_OUTPUT_FROZEN;
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_CompareValue( IT_TIM_REF, TIM_CHANNEL_1, IT_TIM_COMPARE_VALUE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_CompareValue( IT_TIM_REF, TIM_CHANNEL_1, &compareValue ) );
    TEST_ASSERT_EQUAL_UINT32( IT_TIM_COMPARE_VALUE, compareValue );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK,
                       Tim_Set_CaptureCompareCallback( IT_TIM_REF, TIM_CHANNEL_1, ItTim_CaptureCompareCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_REF, TIM_IRQ_CAPTURE_COMPARE_CH1 ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );
    ItTim_Wait_CallbackCount( &itTim_CcCallbackCnt, IT_TIM_CC_CALLBACK_CNT );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_CC_CALLBACK_CNT, itTim_CcCallbackCnt );
    TEST_ASSERT_EQUAL( TIM_OVERCAPTURE_INACTIVE, itTim_CcOvercapture );
}


/**
 * \brief   Software capture event captures the counter.
 *
 * \details TIM3 channel 1 in input capture mode, counter preset to 432, CC1 flag
 *          cleared, CC1 event generated by software. Captured value is read.
 *
 * \par Expected results
 * - CC1 flag active after the event, captured value 432.
 * - CC1 flag cleared by reading of the captured value.
 */
void It_Tim_Get_CaptureValue_SoftwareCaptureEvent_CounterCaptured( void )
{
    tim_PeriphConfig_t timConfig;
    tim_Counter_t      captureValue = 0u;
    tim_FlagState_t    captureFlag  = TIM_FLAG_INACTIVE;

    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelState = TIM_FUNCTION_ACTIVE;
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelMode  = TIM_CHANNEL_MODE_INPUT_CAPTURE;
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_Counter( IT_TIM_REF, IT_TIM_CAPTURE_PRESET ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Clear_Flag( IT_TIM_REF, TIM_IRQ_CAPTURE_COMPARE_CH1 ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_REF, TIM_EVENT_CC1 ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Flag( IT_TIM_REF, TIM_IRQ_CAPTURE_COMPARE_CH1, &captureFlag ) );
    TEST_ASSERT_EQUAL( TIM_FLAG_ACTIVE, captureFlag );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_CaptureValue( IT_TIM_REF, TIM_CHANNEL_1, &captureValue ) );
    TEST_ASSERT_EQUAL_UINT32( IT_TIM_CAPTURE_PRESET, captureValue );

    /* Reading of the captured value clears capture flag (input capture mode) */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Flag( IT_TIM_REF, TIM_IRQ_CAPTURE_COMPARE_CH1, &captureFlag ) );
    TEST_ASSERT_EQUAL( TIM_FLAG_INACTIVE, captureFlag );
}


/**
 * \brief   Capture interrupt calls capture / compare callback.
 *
 * \details TIM3 channel 1 in input capture mode, CC1 interrupt with callback enabled,
 *          CC1 event generated by software.
 *
 * \par Expected results
 * - Callback called 1x, over-capture inactive (flag cleared by interrupt handler).
 */
void It_Tim_Set_CaptureCompareCallback_SoftwareCapture_CallbackCalled( void )
{
    tim_PeriphConfig_t timConfig;

    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelState = TIM_FUNCTION_ACTIVE;
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelMode  = TIM_CHANNEL_MODE_INPUT_CAPTURE;
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK,
                       Tim_Set_CaptureCompareCallback( IT_TIM_REF, TIM_CHANNEL_1, ItTim_CaptureCompareCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_REF, TIM_IRQ_CAPTURE_COMPARE_CH1 ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_REF, TIM_EVENT_CC1 ) );
    ItTim_Wait_CallbackCount( &itTim_CcCallbackCnt, 1u );

    /* Flag is cleared by the interrupt handler, no over-capture */
    TEST_ASSERT_EQUAL_UINT32( 1u, itTim_CcCallbackCnt );
    TEST_ASSERT_EQUAL( TIM_OVERCAPTURE_INACTIVE, itTim_CcOvercapture );
}

/*----------------------- Master / slave synchronization ---------------------*/

/**
 * \brief   Slave timer clocked by master trigger output.
 *
 * \details Master TIM3 with trigger output on UG bit, slave TIM1 clocked by ITR2
 *          (TIM3 TRGO, external clock mode 1) is started. 5 update events of TIM3
 *          are generated by software.
 *
 * \par Expected results
 * - TIM1 counter 5.
 */
void It_Tim_Set_ClockSource_ItrFromMasterUpdate_SlaveCountsMasterEvents( void )
{
    tim_PeriphConfig_t timConfig;
    tim_Counter_t      counter = 0u;

    /* Master: UG bit is used as trigger output */
    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_REF, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    timConfig.MasterTrigger = TIM_MASTER_TRIGGER_RESET;
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    /* Slave: clocked by master trigger output (external clock mode 1) */
    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_SLAVE, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    timConfig.ClockSource    = TIM_CLOCKSOURCE_EXTERNAL_CH_IN;
    timConfig.ExtClockSource = IT_TIM_SLAVE_ITR;
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_SLAVE ) );

    for( uint32_t eventIdx = 0u; IT_TIM_MASTER_EVENT_CNT > eventIdx; eventIdx++ )
    {
        TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_REF, TIM_EVENT_UPDATE ) );
        ItTim_WaitPinSettled();
    }

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_SLAVE, &counter ) );
    TEST_ASSERT_EQUAL_UINT32( IT_TIM_MASTER_EVENT_CNT, counter );
}


/**
 * \brief   Slave timer in trigger mode starts with master.
 *
 * \details Master TIM3 (1 MHz) with trigger output on counter enable, slave TIM1
 *          (1 MHz) in trigger mode with input ITR2. Reads slave configuration and
 *          state, starts TIM3 and waits 1 ms.
 *
 * \par Expected results
 * - Slave mode reads back trigger mode with ITR2, TIM1 inactive before TIM3 start.
 * - TIM1 active after TIM3 start, TIM1 counter = 1000 +- 50.
 */
void It_Tim_Set_SlaveMode_TriggerFromMasterEnable_SlaveStartsWithMaster( void )
{
    tim_PeriphConfig_t  timConfig;
    tim_FunctionState_t periphState = TIM_FUNCTION_ACTIVE;
    tim_SlaveMode_t     slaveMode   = TIM_SLAVE_MODE_DISABLE;
    tim_TriggerInput_t  triggerIn   = TIM_TRIGGER_INPUT_UNUSED;
    tim_Counter_t       counter     = 0u;

    /* Master: counter enable is used as trigger output */
    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_REF, IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ );
    timConfig.MasterTrigger = TIM_MASTER_TRIGGER_ENABLE;
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    /* Slave: counter started by rising edge of trigger input */
    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_SLAVE, IT_TIM_FREQ_HZ, IT_TIM_LONG_REFRESH_HZ );
    timConfig.SlaveMode         = TIM_SLAVE_MODE_TRIGGER;
    timConfig.SlaveTriggerInput = IT_TIM_SLAVE_ITR;
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_SlaveMode( IT_TIM_SLAVE, &slaveMode, &triggerIn ) );
    TEST_ASSERT_EQUAL( TIM_SLAVE_MODE_TRIGGER, slaveMode );
    TEST_ASSERT_EQUAL( IT_TIM_SLAVE_ITR, triggerIn );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_PeriphState( IT_TIM_SLAVE, &periphState ) );
    TEST_ASSERT_EQUAL( TIM_FUNCTION_INACTIVE, periphState );

    /* Start of master starts the slave */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_1MS );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_PeriphState( IT_TIM_SLAVE, &periphState ) );
    TEST_ASSERT_EQUAL( TIM_FUNCTION_ACTIVE, periphState );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_SLAVE, &counter ) );
    TEST_ASSERT_UINT32_WITHIN( IT_TIM_TRIGGER_TOL, IT_TIM_TIME_1MS, counter );
}

/*------------------------------ Output pin ----------------------------------*/

/**
 * \brief   Forced active output drives the pin high.
 *
 * \details TIM1 channel 1 in forced active mode, polarity high.
 *
 * \par Expected results
 * - Pin reads high.
 */
void It_Tim_Set_Mode_ForcedOutput_ForcedActive_PinReadsHigh( void )
{
    ItTim_Init_PinChannel( TIM_CHANNEL_MODE_OUTPUT_FORCED_ACTIVE, TIM_POLARITY_HIGH, TIM_POLARITY_LOW );

    ItTim_Check_PinLevel( GPIO_PIN_LEVEL_HIGH );
}


/**
 * \brief   Forced inactive output drives the pin low.
 *
 * \details TIM1 channel 1 in forced inactive mode, polarity high.
 *
 * \par Expected results
 * - Pin reads low.
 */
void It_Tim_Set_Mode_ForcedOutput_ForcedInactive_PinReadsLow( void )
{
    ItTim_Init_PinChannel( TIM_CHANNEL_MODE_OUTPUT_FORCED_INACTIVE, TIM_POLARITY_HIGH, TIM_POLARITY_LOW );

    ItTim_Check_PinLevel( GPIO_PIN_LEVEL_LOW );
}


/**
 * \brief   Output polarity low inverts the pin level.
 *
 * \details TIM1 channel 1 in forced active mode with polarity high, then polarity is
 *          changed to low.
 *
 * \par Expected results
 * - Polarity high: pin reads high.
 * - Polarity reads back low, pin reads low.
 */
void It_Tim_Set_OutputPolarity_LowForcedActive_PinReadsLow( void )
{
    tim_Polarity_t outputPolarity = TIM_POLARITY_HIGH;

    ItTim_Init_PinChannel( TIM_CHANNEL_MODE_OUTPUT_FORCED_ACTIVE, TIM_POLARITY_HIGH, TIM_POLARITY_LOW );
    ItTim_Check_PinLevel( GPIO_PIN_LEVEL_HIGH );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_OutputPolarity( IT_TIM_ADV, TIM_OUTPUT_1, TIM_POLARITY_LOW ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_OutputPolarity( IT_TIM_ADV, TIM_OUTPUT_1, &outputPolarity ) );
    TEST_ASSERT_EQUAL( TIM_POLARITY_LOW, outputPolarity );

    ItTim_Check_PinLevel( GPIO_PIN_LEVEL_LOW );
}


/**
 * \brief   Disabled main output drives idle level of the pin.
 *
 * \details TIM1 channel 1 in forced inactive mode, idle state high. Off-state in idle
 *          mode is enabled, main output is disabled and enabled again.
 *
 * \par Expected results
 * - Main output enabled: pin reads low.
 * - Main output disabled: state inactive, pin reads high (idle level).
 * - Main output enabled again: pin reads low.
 */
void It_Tim_Set_MainOutputInactive_OffStateIdleHigh_PinReadsIdleLevel( void )
{
    tim_FunctionState_t outputState = TIM_FUNCTION_ACTIVE;

    ItTim_Init_PinChannel( TIM_CHANNEL_MODE_OUTPUT_FORCED_INACTIVE, TIM_POLARITY_HIGH, TIM_POLARITY_HIGH );
    ItTim_Check_PinLevel( GPIO_PIN_LEVEL_LOW );

    /* Off-state in idle mode: output drives idle level when main output is disabled */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK,
                       Tim_Set_OffStateConfig( IT_TIM_ADV, TIM_FUNCTION_ACTIVE, TIM_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_MainOutputInactive( IT_TIM_ADV ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_MainOutputState( IT_TIM_ADV, &outputState ) );
    TEST_ASSERT_EQUAL( TIM_FUNCTION_INACTIVE, outputState );
    ItTim_Check_PinLevel( GPIO_PIN_LEVEL_HIGH );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_MainOutputActive( IT_TIM_ADV ) );
    ItTim_Check_PinLevel( GPIO_PIN_LEVEL_LOW );
}


/**
 * \brief   PWM with 0 % and 100 % duty cycle drives constant pin level.
 *
 * \details TIM1 channel 1 in PWM mode is started (initial duty cycle 0 %), then duty
 *          cycle 100 % is set and applied by update event. Pin level is sampled 1000x
 *          in both cases.
 *
 * \par Expected results
 * - 0 %: pin always low.
 * - 100 %: pin always high.
 */
void It_Tim_Set_PwmMode_DutyCycle_0And100Percent_PinConstantLevel( void )
{
    ItTim_Init_PinChannel( TIM_CHANNEL_MODE_OUTPUT_PWM, TIM_POLARITY_HIGH, TIM_POLARITY_LOW );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_ADV ) );

    /* PWM starts with 0 % duty cycle */
    for( uint32_t sampleIdx = 0u; IT_TIM_CONST_SAMPLES > sampleIdx; sampleIdx++ )
    {
        ItTim_Check_PinLevel( GPIO_PIN_LEVEL_LOW );
    }

    /* 100 % - compare value above period, applied at next update event */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_PwmMode_DutyCycle( IT_TIM_ADV, TIM_CHANNEL_1, IT_TIM_DUTY_100 ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_ADV, TIM_EVENT_UPDATE ) );

    for( uint32_t sampleIdx = 0u; IT_TIM_CONST_SAMPLES > sampleIdx; sampleIdx++ )
    {
        ItTim_Check_PinLevel( GPIO_PIN_LEVEL_HIGH );
    }
}


/**
 * \brief   PWM with 25 % duty cycle drives the pin according to the counter.
 *
 * \details TIM1 channel 1 in PWM mode 1 (1 MHz, period 1 ms), duty cycle 25 %. The
 *          timer is started and pin level is sampled 20000x together with the counter
 *          (samples near PWM edges and over counter overflow are not evaluated).
 *
 * \par Expected results
 * - Duty cycle reads back 25 %, compare value 250.
 * - Pin high while counter < compare value, low while counter >= compare value.
 * - At least 100 evaluated samples in both levels.
 */
void It_Tim_Set_PwmMode_DutyCycle_25Percent_PinFollowsCounter( void )
{
    const tim_Counter_t compareValue = ( ( IT_TIM_PERIOD + 1u ) * IT_TIM_DUTY_25 ) / IT_TIM_DUTY_100;
    const tim_Counter_t highEnd      = compareValue - IT_TIM_PWM_EDGE_MARGIN;
    const tim_Counter_t lowStart     = compareValue + IT_TIM_PWM_EDGE_MARGIN;
    const tim_Counter_t lowEnd       = IT_TIM_PERIOD - IT_TIM_PWM_EDGE_MARGIN;
    tim_CentiPercent_t  dutyCycle    = 0u;
    tim_Counter_t       compareRead  = 0u;
    uint32_t            highSamples  = 0u;
    uint32_t            lowSamples   = 0u;

    ItTim_Init_PinChannel( TIM_CHANNEL_MODE_OUTPUT_PWM, TIM_POLARITY_HIGH, TIM_POLARITY_LOW );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_PwmMode_DutyCycle( IT_TIM_ADV, TIM_CHANNEL_1, IT_TIM_DUTY_25 ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_PwmMode_DutyCycle( IT_TIM_ADV, TIM_CHANNEL_1, &dutyCycle ) );
    TEST_ASSERT_EQUAL_UINT16( IT_TIM_DUTY_25, dutyCycle );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_CompareValue( IT_TIM_ADV, TIM_CHANNEL_1, &compareRead ) );
    TEST_ASSERT_EQUAL_UINT32( compareValue, compareRead );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_ADV, TIM_EVENT_UPDATE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_ADV ) );

    /* PWM mode 1, up-counting: output high while counter < compare value. Pin
     * level is evaluated only if counter read before and after the pin read is
     * in the same PWM phase (not near edges, no counter overflow between). */
    for( uint32_t sampleIdx = 0u; IT_TIM_PWM_SAMPLES > sampleIdx; sampleIdx++ )
    {
        tim_Counter_t   counterBefore = 0u;
        tim_Counter_t   counterAfter  = 0u;
        gpio_PinLevel_t pinLevel      = GPIO_PIN_LEVEL_LOW;

        TEST_ASSERT_EQUAL( TIM_REQUEST_OK,  Tim_Get_Counter  ( IT_TIM_ADV, &counterBefore ) );
        TEST_ASSERT_EQUAL( GPIO_REQUEST_OK, Gpio_Get_PinLevel( IT_TIM_PWM_PORT, IT_TIM_PWM_PIN_ID, &pinLevel ) );
        TEST_ASSERT_EQUAL( TIM_REQUEST_OK,  Tim_Get_Counter  ( IT_TIM_ADV, &counterAfter  ) );

        if( counterAfter < counterBefore )
        {
            /* Counter overflow during the sample */
        }
        else if( ( IT_TIM_PWM_EDGE_MARGIN <= counterBefore ) &&
                 ( highEnd                >  counterAfter  )    )
        {
            TEST_ASSERT_EQUAL_MESSAGE( GPIO_PIN_LEVEL_HIGH, pinLevel, "PWM pin low while counter < compare value" );
            highSamples++;
        }
        else if( ( lowStart <= counterBefore ) &&
                 ( lowEnd   >  counterAfter  )    )
        {
            TEST_ASSERT_EQUAL_MESSAGE( GPIO_PIN_LEVEL_LOW, pinLevel, "PWM pin high while counter >= compare value" );
            lowSamples++;
        }
        else
        {
            /* Sample near PWM edge, not evaluated */
        }
    }

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_PWM_MIN_SAMPLES, highSamples );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_PWM_MIN_SAMPLES, lowSamples  );
}

/*------------------------ STM32C0 interrupt lines ---------------------------*/

/**
 * \brief   Both interrupt lines of TIM1 call their callbacks.
 *
 * \details TIM1 (1 MHz, period 1 ms, channel 1 output frozen) with update, trigger, break
 *          and CC1 callbacks and interrupts. Trigger, break and CC1 events are generated by
 *          software one after another, then the counter is started and the test waits for
 *          3 update callbacks.
 *
 * \par Expected results
 * - Line TIM1_BRK_UP_TRG_COM: trigger and break callbacks called 1x each, update callback
 *   at least 3x.
 * - Line TIM1_CC: capture / compare callback called 1x.
 */
void It_Tim_Set_IrqActive_Tim1BothLines_UpdateTriggerBreakCompareCallbacks( void )
{
    tim_PeriphConfig_t timConfig;

    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_ADV, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelState = TIM_FUNCTION_ACTIVE;
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelMode  = TIM_CHANNEL_MODE_OUTPUT_FROZEN;
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback ( IT_TIM_ADV, ItTim_UpdateCallback  ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_TriggerCallback( IT_TIM_ADV, ItTim_TriggerCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_BreakCallback  ( IT_TIM_ADV, ItTim_BreakCallback   ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK,
                       Tim_Set_CaptureCompareCallback( IT_TIM_ADV, TIM_CHANNEL_1, ItTim_CaptureCompareCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_ADV, TIM_IRQ_UPDATE              ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_ADV, TIM_IRQ_TRIGGER             ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_ADV, TIM_IRQ_BREAK               ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_ADV, TIM_IRQ_CAPTURE_COMPARE_CH1 ) );

    /* Line TIM1_BRK_UP_TRG_COM */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_ADV, TIM_EVENT_TRIGGER ) );
    ItTim_Wait_CallbackCount( &itTim_TriggerCallbackCnt, 1u );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_ADV, TIM_EVENT_BREAK ) );
    ItTim_Wait_CallbackCount( &itTim_BreakCallbackCnt, 1u );

    /* Line TIM1_CC */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( IT_TIM_ADV, TIM_EVENT_CC1 ) );
    ItTim_Wait_CallbackCount( &itTim_CcCallbackCnt, 1u );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_ADV ) );
    ItTim_Wait_CallbackCount( &itTim_UpdateCallbackCnt, IT_TIM_UPDATE_CALLBACK_CNT );

    TEST_ASSERT_EQUAL_UINT32( 1u, itTim_TriggerCallbackCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itTim_BreakCallbackCnt   );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_UPDATE_CALLBACK_CNT, itTim_UpdateCallbackCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itTim_CcCallbackCnt );
}


/**
 * \brief   TIM16 and TIM17 global interrupts are served on their own lines.
 *
 * \details TIM16 and TIM17 (1 MHz, refresh 1 kHz) with own update callbacks and update
 *          interrupts are started, the test waits for 3 callbacks of each timer.
 *
 * \par Expected results
 * - TIM16 and TIM17 update callbacks called at least 3x each.
 */
void It_Tim_Set_IrqActive_Tim16AndTim17_OwnLines_CallbacksCalled( void )
{
    ItTim_Init_TimeBase( IT_TIM_LINE_A, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    ItTim_Init_TimeBase( IT_TIM_LINE_B, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( IT_TIM_LINE_A, ItTim_UpdateCallback  ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( IT_TIM_LINE_B, ItTim_Update2Callback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_LINE_A, TIM_IRQ_UPDATE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_LINE_B, TIM_IRQ_UPDATE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_LINE_A ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_LINE_B ) );
    ItTim_Wait_CallbackCount( &itTim_UpdateCallbackCnt,  IT_TIM_UPDATE_CALLBACK_CNT );
    ItTim_Wait_CallbackCount( &itTim_Update2CallbackCnt, IT_TIM_UPDATE_CALLBACK_CNT );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_UPDATE_CALLBACK_CNT, itTim_UpdateCallbackCnt  );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_UPDATE_CALLBACK_CNT, itTim_Update2CallbackCnt );
}


/**
 * \brief   De-initialization of TIM16 keeps the interrupt of TIM17.
 *
 * \details TIM16 and TIM17 with update interrupts run 10 ms, TIM16 is de-initialized, the
 *          callback counters are cleared and the timers run another 50 ms (reference TIM3).
 * \note    Bug AB#981 (STM32F4 implementation): de-initialization of a timer disabled the NVIC
 *          line of another timer - every STM32C0 timer has its own line (TIM1 two lines).
 *
 * \par Expected results
 * - Tim_Deinit( TIM16 ): TIM_REQUEST_OK.
 * - TIM17 update callback called 50x +- 2 after the de-initialization, TIM16 callback not
 *   called.
 */
void It_Tim_Deinit_Tim16_Tim17InterruptKept( void )
{
    tim_PeriphConfig_t timConfig;

    ItTim_Init_TimeBase( IT_TIM_REF,    IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ );
    ItTim_Init_TimeBase( IT_TIM_LINE_A, IT_TIM_FREQ_HZ,     IT_TIM_REFRESH_HZ     );
    ItTim_Init_TimeBase( IT_TIM_LINE_B, IT_TIM_FREQ_HZ,     IT_TIM_REFRESH_HZ     );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( IT_TIM_LINE_A, ItTim_Update2Callback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( IT_TIM_LINE_B, ItTim_UpdateCallback  ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_LINE_A, TIM_IRQ_UPDATE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( IT_TIM_LINE_B, TIM_IRQ_UPDATE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_LINE_A ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_LINE_B ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF    ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_10MS );

    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_LINE_A, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Deinit( &timConfig ) );
    itTim_UpdateCallbackCnt  = 0u;
    itTim_Update2CallbackCnt = 0u;

    ItTim_Wait_RefTime( IT_TIM_TIME_10MS + IT_TIM_TIME_50MS );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Pause( IT_TIM_LINE_B ) );

    TEST_ASSERT_UINT32_WITHIN( IT_TIM_COUNT_TOL, IT_TIM_UPDATES_50MS, itTim_UpdateCallbackCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itTim_Update2CallbackCnt );
}


/**
 * \brief   TIM2 counts beyond 16 bits and calls its update callback on its own line.
 *
 * \details STM32C051 / C071 / C091 / C092 only (ignored on the other lines). TIM2 (1 MHz,
 *          refresh 1 Hz) with update callback and interrupt, counter preset to 0xFFFF. TIM2 and
 *          reference TIM3 are started, TIM2 counter is read after 1 ms. Then the counter is set
 *          1 ms before the end of the period and the test waits for the update callback.
 *
 * \par Expected results
 * - Period reads back 999999 (32-bit auto-reload).
 * - Counter >= 0xFFFF + 1000 after 1 ms (no overflow at 16 bits), no update callback.
 * - Update callback called after the end of the period.
 */
void It_Tim_Init_Tim2_32BitCounter_CountsBeyond16Bit( void )
{
#if defined(TIM2)
    tim_Counter_t period  = 0u;
    tim_Counter_t counter = 0u;

    ItTim_Init_TimeBase( IT_TIM_REF,    IT_TIM_REF_FREQ_HZ, IT_TIM_REF_REFRESH_HZ   );
    ItTim_Init_TimeBase( TIM_PERIPH_2,  IT_TIM_FREQ_HZ,     IT_TIM_32BIT_REFRESH_HZ );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Period( TIM_PERIPH_2, &period ) );
    TEST_ASSERT_EQUAL_UINT32( IT_TIM_32BIT_PERIOD, period );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( TIM_PERIPH_2, ItTim_UpdateCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( TIM_PERIPH_2, TIM_IRQ_UPDATE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_Counter( TIM_PERIPH_2, IT_TIM_16BIT_MAX ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( TIM_PERIPH_2 ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_TIM_REF   ) );
    ItTim_Wait_RefTime( IT_TIM_TIME_1MS );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( TIM_PERIPH_2, &counter ) );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_16BIT_MAX + IT_TIM_TIME_1MS, counter );
    TEST_ASSERT_EQUAL_UINT32( 0u, itTim_UpdateCallbackCnt );

    /* End of the period 1 ms later */
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_Counter( TIM_PERIPH_2, IT_TIM_32BIT_PERIOD - IT_TIM_TIME_1MS ) );
    ItTim_Wait_CallbackCount( &itTim_UpdateCallbackCnt, 1u );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( 1u, itTim_UpdateCallbackCnt );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C051 / C071 / C091 / C092 have TIM2" );
#endif /* TIM2 */
}


/**
 * \brief   TIM15 update interrupt calls the update callback (own line).
 *
 * \details STM32C091 / C092 only (ignored on the other lines). TIM15 (1 MHz, period 1 ms) with
 *          update callback and interrupt is started, the test waits for 3 callbacks.
 *
 * \par Expected results
 * - Update callback called at least 3x.
 */
void It_Tim_Set_IrqActive_Tim15UpdateInterrupt_CallbackCalled( void )
{
#if defined(TIM15)
    ItTim_Init_TimeBase( TIM_PERIPH_15, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_UpdateCallback( TIM_PERIPH_15, ItTim_UpdateCallback ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_IrqActive( TIM_PERIPH_15, TIM_IRQ_UPDATE ) );

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( TIM_PERIPH_15 ) );
    ItTim_Wait_CallbackCount( &itTim_UpdateCallbackCnt, IT_TIM_UPDATE_CALLBACK_CNT );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_TIM_UPDATE_CALLBACK_CNT, itTim_UpdateCallbackCnt );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C091 / C092 have TIM15" );
#endif /* TIM15 */
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Fills time base configuration of timer (internal clock, up-counting, no channels).
 *
 * \param timConfig   [out]: Timer configuration
 * \param periphId     [in]: Timer peripheral identification
 * \param timerFreq    [in]: Counter frequency [Hz]
 * \param refreshFreq  [in]: Refresh (counter period) frequency [Hz]
 */
static void ItTim_Get_TimeBaseConfig( tim_PeriphConfig_t * const timConfig,
                                      tim_PeriphId_t periphId,
                                      tim_FreqHz_t timerFreq,
                                      tim_FreqHz_t refreshFreq )
{
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_DefaultConfig( timConfig ) );

    timConfig->PeriphId         = periphId;
    timConfig->TimerFrequency   = timerFreq;
    timConfig->RefreshFrequency = refreshFreq;
}


/**
 * \brief Initializes time base of timer (see \ref ItTim_Get_TimeBaseConfig, \ref Tim_Init).
 *
 * \param periphId    [in]: Timer peripheral identification
 * \param timerFreq   [in]: Counter frequency [Hz]
 * \param refreshFreq [in]: Refresh (counter period) frequency [Hz]
 */
static void ItTim_Init_TimeBase( tim_PeriphId_t periphId, tim_FreqHz_t timerFreq, tim_FreqHz_t refreshFreq )
{
    tim_PeriphConfig_t timConfig;

    ItTim_Get_TimeBaseConfig( &timConfig, periphId, timerFreq, refreshFreq );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );
}


/**
 * \brief Initializes advanced timer with channel 1 output on IT_TIM_PWM_PIN.
 *
 * \param channelMode    [in]: Output channel mode
 * \param outputPolarity [in]: Output polarity
 * \param idleState      [in]: Output level when main output is disabled
 */
static void ItTim_Init_PinChannel( tim_ChannelMode_t channelMode,
                                   tim_Polarity_t outputPolarity,
                                   tim_Polarity_t idleState )
{
    tim_PeriphConfig_t timConfig;

    ItTim_Get_TimeBaseConfig( &timConfig, IT_TIM_ADV, IT_TIM_FREQ_HZ, IT_TIM_REFRESH_HZ );

    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelState   = TIM_FUNCTION_ACTIVE;
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].ChannelMode    = channelMode;
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].IoPin          = IT_TIM_PWM_PIN;
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].OutputPolarity = outputPolarity;
    timConfig.ChannelConfig[ TIM_CHANNEL_1 ].IdleState      = idleState;

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );
}


/**
 * \brief Generates update event (loads preloaded registers) and clears update flag.
 *
 * \param periphId [in]: Timer peripheral identification
 */
static void ItTim_Apply_UpdateEvent( tim_PeriphId_t periphId )
{
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Generate_Event( periphId, TIM_EVENT_UPDATE ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Clear_Flag( periphId, TIM_IRQ_UPDATE ) );
}


/**
 * \brief Waits until counter of the running reference timer reaches required time.
 *
 * \param waitTime_us [in]: Counter value of reference timer [us], below its period (62500 us)
 */
static void ItTim_Wait_RefTime( tim_Counter_t waitTime_us )
{
    tim_Counter_t refCounter = 0u;

    for( uint32_t loopIdx = 0u;
         ( IT_TIM_WAIT_LOOPS >  loopIdx    ) &&
         ( waitTime_us       >  refCounter );
         loopIdx++ )
    {
        TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_TIM_REF, &refCounter ) );
    }

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32_MESSAGE( waitTime_us, refCounter, "Reference timer does not count" );
}


/**
 * \brief Waits until the update flag of a running timer is set (or timeout).
 *
 * \param periphId   [in]:  Timer peripheral identification
 * \param updateFlag [out]: Last read state of the update flag
 */
static void ItTim_Wait_UpdateFlag( tim_PeriphId_t periphId, tim_FlagState_t * const updateFlag )
{
    *updateFlag = TIM_FLAG_INACTIVE;

    for( uint32_t loopIdx = 0u;
         ( IT_TIM_WAIT_LOOPS >  loopIdx     ) &&
         ( TIM_FLAG_ACTIVE   != *updateFlag );
         loopIdx++ )
    {
        TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Flag( periphId, TIM_IRQ_UPDATE, updateFlag ) );
    }
}


/**
 * \brief Waits until callback is called required count of times (or timeout).
 *
 * \param callbackCnt [in]: Callback call counter
 * \param expectedCnt [in]: Required count of callback calls
 */
static void ItTim_Wait_CallbackCount( volatile const uint32_t * const callbackCnt, uint32_t expectedCnt )
{
    for( volatile uint32_t loopIdx = 0u;
         ( IT_TIM_WAIT_LOOPS >  loopIdx      ) &&
         ( expectedCnt       >  *callbackCnt );
         loopIdx++ )
    {
        /* Busy wait */
    }
}


/**
 * \brief Waits until pin level (and timer synchronization logic) is settled.
 */
static void ItTim_WaitPinSettled( void )
{
    for( volatile uint32_t loopIdx = 0u; IT_TIM_SETTLE_LOOPS > loopIdx; loopIdx++ )
    {
        /* Busy wait */
    }
}


/**
 * \brief Checks actual level of timer output pin (input data register).
 *
 * \param expectedLevel [in]: Expected pin level
 */
static void ItTim_Check_PinLevel( gpio_PinLevel_t expectedLevel )
{
    gpio_PinLevel_t pinLevel = GPIO_PIN_LEVEL_LOW;

    ItTim_WaitPinSettled();

    TEST_ASSERT_EQUAL( GPIO_REQUEST_OK, Gpio_Get_PinLevel( IT_TIM_PWM_PORT, IT_TIM_PWM_PIN_ID, &pinLevel ) );
    TEST_ASSERT_EQUAL( expectedLevel, pinLevel );
}


/**
 * \brief Update interrupt callback - counts calls.
 */
static void ItTim_UpdateCallback( void )
{
    itTim_UpdateCallbackCnt++;
}


/**
 * \brief Update interrupt callback of the second timer - counts calls.
 */
static void ItTim_Update2Callback( void )
{
    itTim_Update2CallbackCnt++;
}


/**
 * \brief Capture / compare interrupt callback - counts calls, stores over-capture flag.
 *
 * \param overcaptureFlag [in]: Over-capture state
 */
static void ItTim_CaptureCompareCallback( tim_OvercaptureFlag_t overcaptureFlag )
{
    itTim_CcOvercapture = overcaptureFlag;
    itTim_CcCallbackCnt++;
}


/**
 * \brief Trigger interrupt callback - counts calls.
 */
static void ItTim_TriggerCallback( void )
{
    itTim_TriggerCallbackCnt++;
}


/**
 * \brief Break interrupt callback - counts calls.
 */
static void ItTim_BreakCallback( void )
{
    itTim_BreakCallbackCnt++;
}
