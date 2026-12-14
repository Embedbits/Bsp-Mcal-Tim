/**
 * \author Mr.Nobody
 * \file ItTarget_Tim.c
 * \ingroup Tim
 * \brief Target interface of Tim integration tests (IntegrationTesting_Target.h).
 *
 * The integration testing framework is independent of the target - this file
 * provides everything target specific of the test firmware:
 *  - entry point BspMain() called by StartUp, which runs the tests
 *  - ItTarget_Init() executed on every boot (one test case per boot)
 *  - fault handlers reporting faults by IntegrationTesting_ReportFault()
 *  - ItTarget_SystemReset() executed between the test cases
 *
 * Implementation for Cortex-M0+ (ARMv6-M, STM32C0) with EmBi NVIC module: the
 * only fault exception is HardFault (no MemManage / BusFault / UsageFault, no
 * fault status registers), the fault entry uses ARMv6-M Thumb instructions only.
 * StartUp has already initialized the vector table in RAM (Nvic_Init) and the
 * default clock (Rcc_Init) before BspMain().
 */

/* ============================= INCLUDES =================================== */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "IntegrationTesting_Target.h"      /* Target interface (self)        */
#include "stdlib.h"                         /* abort() replaced by the target */
#include "BspMain.h"                        /* Entry point called by StartUp  */
#include "Nvic_Port.h"                      /* Fault handlers, system reset   */
#include "DbgMcu_Port.h"                    /* Timer freeze in debug halt     */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void itTarget_FreezeInDebug      ( void );
static void itTarget_SetFaultHandlers   ( void );
static void itTarget_FaultEntry         ( void );
static void itTarget_FaultReport        ( const uint32_t * const stackFrame, uint32_t excNumber );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Index of stacked LR in exception stack frame (R0, R1, R2, R3, R12, LR, PC, xPSR) */
#define IT_TARGET_STACK_FRAME_LR            ( 5u )

/** Index of stacked PC in exception stack frame */
#define IT_TARGET_STACK_FRAME_PC            ( 6u )

/** Count of exception names (exception numbers 0 - 3) */
#define IT_TARGET_EXCEPTION_NAME_CNT        ( 4u )

/** Maximal count of registers reported with fault (Cortex-M0+ has no fault status registers) */
#define IT_TARGET_FAULT_REG_CNT             ( 2u )

/* ============================== MACROS ==================================== */

/* ========================== LOCAL VARIABLES =============================== */

/** Names of faults indexed by exception number */
static const char* const itTarget_ExceptionNameLut[ IT_TARGET_EXCEPTION_NAME_CNT ] =
{
    "Exception",                            /* 0 - not a fault                */
    "Exception",                            /* 1 - reset                      */
    "NMI",                                  /* 2                              */
    "HardFault"                             /* 3                              */
};

/** Core exceptions reported as failure of the test case */
static const nvic_CoreIrqList_t itTarget_FaultIrqLut[] =
{
    NVIC_CORE_IRQ_NMI,
    NVIC_CORE_IRQ_HARDFAULT
};

/** Count of core exceptions reported as failure */
#define IT_TARGET_FAULT_IRQ_CNT             ( sizeof( itTarget_FaultIrqLut ) / sizeof( itTarget_FaultIrqLut[ 0u ] ) )

/** Timers stopped while the core is halted (all timers of the device line) */
static const dbgMcu_Periph_t itTarget_FrozenTimLut[] =
{
    DBGMCU_PERIPH_TIM1,
#if defined(TIM2)
    DBGMCU_PERIPH_TIM2,
#endif
    DBGMCU_PERIPH_TIM3,
    DBGMCU_PERIPH_TIM14,
#if defined(TIM15)
    DBGMCU_PERIPH_TIM15,
#endif
    DBGMCU_PERIPH_TIM16,
    DBGMCU_PERIPH_TIM17
};

/** Count of timers stopped while the core is halted */
#define IT_TARGET_FROZEN_TIM_CNT            ( sizeof( itTarget_FrozenTimLut ) / sizeof( itTarget_FrozenTimLut[ 0u ] ) )

/* ======================== EXPORTED FUNCTIONS ============================== */

/**
 * \brief Entry point of the test firmware (called by StartUp).
 */
void BspMain( void )
{
    IntegrationTesting_Run();
}


/**
 * \brief Initialization of the target on every boot (IntegrationTesting_Target.h).
 *
 * Initializes everything the tests of Tim need: the timer freeze in debug halt and the fault handlers. The clocks
 * were set by StartUp (Rcc_Init), the timers, pins and interrupts are configured by the tests through the module.
 */
void ItTarget_Init( void )
{
    itTarget_FreezeInDebug();

    itTarget_SetFaultHandlers();
}


/**
 * \brief Resets the target between the test cases (IntegrationTesting_Target.h).
 */
void ItTarget_SystemReset( void )
{
    Nvic_Set_SystemReset();

    for( ;; )
    {
        /* Reset is in progress */
    }
}


/**
 * \brief Abnormal termination (replaces abort() of the C library).
 *
 * abort() of the C library raises SIGABRT by system calls _kill() / _getpid(),
 * which are not available on the target (nosys stubs, linker warnings). It is
 * linked even without explicit call - Unity uses setjmp(), which pulls the ARM
 * unwinder calling abort(). The abort is reported to the framework as a fault
 * of the running test case (address of the caller in LR).
 */
void abort( void )
{
    const integrationTesting_FaultReg_t faultReg = { "LR", (uint32_t)__builtin_return_address( 0u ) };

    IntegrationTesting_ReportFault( "abort", &faultReg, 1u );

    for( ;; )
    {
        /* Fault is reported, the framework resets the target */
    }
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Stops peripherals used by the tests while the core is halted.
 *
 * The tests of Tim measure time by timers (reference TIM3): every timer is stopped while the core is halted by the
 * debugger, so the counters, flags and interrupts of the timers stay consistent with each other. DbgMcu module
 * enables the DBGMCU clock (RCC DBGEN), which the freeze registers need on STM32C0.
 */
static void itTarget_FreezeInDebug( void )
{
    dbgMcu_Config_t dbgMcuConfig;

    (void)DbgMcu_Get_DefaultConfig( &dbgMcuConfig );

    for( uint32_t timIdx = 0u; IT_TARGET_FROZEN_TIM_CNT > timIdx; timIdx++ )
    {
        dbgMcuConfig.Freeze[ itTarget_FrozenTimLut[ timIdx ] ] = DBGMCU_FUNCTION_ACTIVE;
    }

    /* A failure leaves the timers running while halted, the tests are not halted while they measure */
    (void)DbgMcu_Init( &dbgMcuConfig );
}


/**
 * \brief Routes fault exceptions to \ref itTarget_FaultEntry.
 */
static void itTarget_SetFaultHandlers( void )
{
    for( uint32_t faultIdx = 0u; IT_TARGET_FAULT_IRQ_CNT > faultIdx; faultIdx++ )
    {
        (void)Nvic_Set_CoreIrq_Handler( itTarget_FaultIrqLut[ faultIdx ], itTarget_FaultEntry );
    }
}


/**
 * \brief Entry of fault exceptions - passes stack frame and exception number
 *        to \ref itTarget_FaultReport.
 *
 * \note Stack frame is on MSP or PSP according to EXC_RETURN (LR bit 2). ARMv6-M
 *       Thumb has no IT blocks and no TST with immediate - the bit is tested in a
 *       register and the report function is reached by BX (B range is limited).
 */
__attribute__((naked))
static void itTarget_FaultEntry( void )
{
    __asm volatile
    (
        "movs   r0, #4                              \n"
        "mov    r1, lr                              \n"
        "tst    r0, r1                              \n"
        "beq    1f                                  \n"
        "mrs    r0, psp                             \n"
        "b      2f                                  \n"
        "1:                                         \n"
        "mrs    r0, msp                             \n"
        "2:                                         \n"
        "mrs    r1, ipsr                            \n"
        "ldr    r2, =itTarget_FaultReport           \n"
        "bx     r2                                  \n"
    );
}


/**
 * \brief Collects fault registers and reports the fault to the framework.
 *
 * \param stackFrame [in]: Exception stack frame (R0, R1, R2, R3, R12, LR, PC, xPSR)
 * \param excNumber  [in]: Exception number (IPSR)
 */
__attribute__((used, noinline))
static void itTarget_FaultReport( const uint32_t * const stackFrame, uint32_t excNumber )
{
    integrationTesting_FaultReg_t   faultRegs[ IT_TARGET_FAULT_REG_CNT ];
    uint32_t                        faultRegCnt = 0u;
    const char*                     faultName   = itTarget_ExceptionNameLut[ 0u ];

    if( IT_TARGET_EXCEPTION_NAME_CNT > excNumber )
    {
        faultName = itTarget_ExceptionNameLut[ excNumber ];
    }
    else
    {
        /* Unknown exception - generic name */
    }

    faultRegs[ faultRegCnt++ ] = (integrationTesting_FaultReg_t){ "PC", stackFrame[ IT_TARGET_STACK_FRAME_PC ] };
    faultRegs[ faultRegCnt++ ] = (integrationTesting_FaultReg_t){ "LR", stackFrame[ IT_TARGET_STACK_FRAME_LR ] };

    IntegrationTesting_ReportFault( faultName, faultRegs, faultRegCnt );
}

/* =============================== TASKS ==================================== */
