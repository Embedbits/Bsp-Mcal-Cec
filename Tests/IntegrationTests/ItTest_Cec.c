/**
 * \author Mr.Nobody
 * \file ItTest_Cec.c
 * \ingroup Cec
 * \brief Integration tests of the Cec module on target.
 *
 * Cec module runs on the MCU together with the real CEC / GPIO / RCC / EXTI hardware. A
 * single board has no CEC peer and the line needs an external pull-up (HDMI-CEC open-drain
 * bus) that is not present on a bare Nucleo, so the tests verify what a single board can
 * prove without a peer: the module initializes and deinitializes without a fault, the GPIO
 * pin configuration does not fault, a transmission request is accepted and \ref Cec_Task can
 * be polled repeatedly without a fault (the result - not acknowledged, arbitration lost, or
 * still pending - depends on the external wiring and is not asserted here).
 *
 * Used resources:
 * - CEC (kernel clock from LSI, no external crystal needed)
 * - GPIO port B pin 6 (CEC line) - not externally wired, only the GPIO configuration is
 *   checked (no fault)
 *
 * \note On STM32H503 (no CEC peripheral) every test is ignored (`TEST_IGNORE_MESSAGE`),
 *       see the module README availability table.
 * \note Compiled for the target but not run on hardware, see the module report.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Cec_Port.h"                       /* Module under test              */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Interrupt priority used by the tests */
#define IT_CEC_IRQ_PRIO                      ( 3u )

/** Logical address used as the initiator of the test message */
#define IT_CEC_INITIATOR                     ( 4u )

/** Logical address used as the destination of the test message (no peer answers it) */
#define IT_CEC_DESTINATION                   ( 0u )

/** Opcode used by the test message (value not meaningful without a peer / protocol) */
#define IT_CEC_OPCODE                        ( 0x36u )

/** Count of \ref Cec_Task polls performed after a transmission request */
#define IT_CEC_TASK_POLL_CNT                 ( 10u )

/* ========================== LOCAL VARIABLES =============================== */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    /* No per-test state */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* =============================== TESTS ==================================== */

/**
 * \brief The module initializes with the default configuration.
 * \par Expected results
 * \ref Cec_Init returns \ref CEC_REQUEST_OK (LSE default clock source needs the backup domain
 * clock already running, same dependency pattern as Rtc_Init on this family).
 */
void It_Cec_Init_DefaultConfig_Succeeds( void )
{
#if defined(CEC)
    cec_Config_t cecConfig;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_DefaultConfig( &cecConfig ) );
    cecConfig.ClkSrc      = CEC_CLK_SRC_LSI;
    cecConfig.IrqPriority = IT_CEC_IRQ_PRIO;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &cecConfig ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief The CEC line pin is configured without a fault.
 * \par Expected results
 * \ref Cec_InitGpio returns \ref CEC_REQUEST_OK for PB6 (present on every STM32H5 line that
 * has CEC, see the module README pin table).
 */
void It_Cec_InitGpio_ValidPin_DoesNotFault( void )
{
#if defined(CEC)
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_InitGpio( CEC_LINE_PIN_PB6 ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief The module initializes with the CEC line pin configured by \ref Cec_Init itself.
 * \par Expected results
 * \ref Cec_Init returns \ref CEC_REQUEST_OK.
 */
void It_Cec_Init_WithPin_Succeeds( void )
{
#if defined(CEC)
    cec_Config_t cecConfig;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_DefaultConfig( &cecConfig ) );
    cecConfig.ClkSrc      = CEC_CLK_SRC_LSI;
    cecConfig.Pin          = CEC_LINE_PIN_PB6;
    cecConfig.IrqPriority = IT_CEC_IRQ_PRIO;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &cecConfig ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief A transmission request is accepted and the module can be polled without a fault.
 *
 * \details Without an externally wired peer and pull-up the transmission never completes
 *          normally on real hardware; the test only proves the request is accepted and that
 *          \ref Cec_Task does not fault while polled, not a particular transmission result.
 *
 * \par Expected results
 * \ref Cec_Set_TxMessage returns \ref CEC_REQUEST_OK, \ref Cec_Task can be called repeatedly
 * without a fault, \ref Cec_Get_TxState always returns \ref CEC_REQUEST_OK.
 */
void It_Cec_SetTxMessage_WithoutPeer_RequestAcceptedNoFault( void )
{
#if defined(CEC)
    cec_Config_t  cecConfig;
    cec_Message_t message = { 0u };
    cec_TxState_t txState = CEC_TX_STATE_IDLE;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_DefaultConfig( &cecConfig ) );
    cecConfig.ClkSrc      = CEC_CLK_SRC_LSI;
    cecConfig.IrqPriority = IT_CEC_IRQ_PRIO;
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &cecConfig ) );

    message.Initiator   = IT_CEC_INITIATOR;
    message.Destination = IT_CEC_DESTINATION;
    message.Opcode       = IT_CEC_OPCODE;
    message.OperandCnt   = 0u;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxMessage( &message ) );

    for( uint32_t pollIdx = 0u; IT_CEC_TASK_POLL_CNT > pollIdx; pollIdx++ )
    {
        Cec_Task();
        TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_TxState( &txState ) );
    }

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxAbort() );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief \ref Cec_Deinit after \ref Cec_Init can be called again (module left disabled).
 * \par Expected results
 * \ref Cec_Deinit returns \ref CEC_REQUEST_OK both times (idempotent: already deinitialized
 * the second time, the register side is unaffected since CECEN was already 0).
 */
void It_Cec_Deinit_CalledTwice_BothSucceed( void )
{
#if defined(CEC)
    cec_Config_t cecConfig;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_DefaultConfig( &cecConfig ) );
    cecConfig.ClkSrc      = CEC_CLK_SRC_LSI;
    cecConfig.IrqPriority = IT_CEC_IRQ_PRIO;
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &cecConfig ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}
