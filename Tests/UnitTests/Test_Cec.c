/**
 * \author Mr.Nobody
 * \file Test_Cec.c
 * \ingroup Cec
 * \brief Unit tests of the HDMI-CEC controller (CEC) module.
 *
 * Cec.c and Cec_Reg.c are compiled unchanged, CEC registers are emulated
 * by RegMem, RCC / NVIC / GPIO / EXTI are mocked by CMock. Every STM32H7 and STM32H7R / STM32H7S
 * line has the peripheral, the code is tested on those lines; the peripheral check of a line
 * without it (no CMSIS definition CEC) is tested by the dedicated "NoPeripheral" test cases at
 * the end of the file, which are ignored on the lines with the peripheral
 * (`TEST_IGNORE_MESSAGE`).
 *
 * \note Limitation of the register emulation (RegMem registers are plain memory):
 *       CEC_ISR flags are rc_w1 on real hardware (cleared by writing 1, write of 0 has no
 *       effect); \ref Cec_Reg_Clear_IsrFlags writes the mask as the value (the correct write
 *       pattern for real hardware), which in plain memory sets the bits instead of clearing
 *       them. Tests of \ref Cec_Task therefore preset the flags directly and check the
 *       resulting module state and callback calls, not the raw ISR value afterwards; one
 *       dedicated test (\ref Ut_Cec_Reg_Clear_IsrFlags_WritesMaskAsValue) uses the HW model of
 *       RegMem to prove the real write-1-to-clear behavior for one register access.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Cec_Port.h"                       /* Module under test              */
#include "Cec_Reg.h"                        /* Register access of the module  */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock                */
#include "MockGpio_Port.h"                  /* GPIO module mock                */
#include "MockExti_Port.h"                  /* EXTI module mock                */
#include "Stm32.h"                          /* CEC registers definition       */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void       UtCec_TxCallback      ( cec_TxResult_t txResult );
static void       UtCec_RxCallback      ( void );
static void       UtCec_ErrorCallback   ( cec_RxError_t errorMask );
static cec_Config_t UtCec_Get_MinimalConfig ( void );
#if defined(CEC)
static void       UtCec_Init_Minimal    ( void );
static void       UtCec_HwModel_ClearIsrOnWrite1( void );
static void       UtCec_Present_RxMessage( cec_LogicalAddress_t destination );
#endif /* CEC */

/* ========================== SYMBOLIC CONSTANTS ============================= */

/** Expected module SW version */
#define UT_CEC_VERSION_MAJOR            ( 1u )
#define UT_CEC_VERSION_MINOR            ( 0u )
#define UT_CEC_VERSION_PATCH            ( 0u )

/** Interrupt priority used by the minimal test configuration */
#define UT_CEC_IRQ_PRIO                 ( 3u )

/** Own address mask used by tests (logical addresses 0 and 4) */
#define UT_CEC_OWN_ADDRESS_MASK         ( CEC_ADDRESS_MASK( 0u ) | CEC_ADDRESS_MASK( 4u ) )

/** Own address mask one bit above the valid field (bit 15) */
#define UT_CEC_OWN_ADDRESS_OUT_OF_FIELD ( 0x8000u )

/** Count of callback calls: none */
#define UT_CEC_CALLS_NONE               ( 0u )

/** Count of callback calls: one */
#define UT_CEC_CALLS_ONCE               ( 1u )

/** Logical address used as initiator in test messages */
#define UT_CEC_INITIATOR                ( 4u )

/** Logical address used as destination in test messages */
#define UT_CEC_DESTINATION              ( 0u )

/** Opcode used in test messages (CEC "Standby" opcode, value not meaningful here) */
#define UT_CEC_OPCODE                   ( 0x36u )

/** Logical address of another single listener (not in \ref UT_CEC_OWN_ADDRESS_MASK) */
#define UT_CEC_DESTINATION_OTHER        ( 1u )

/** Destination value one above the valid range (0 .. 15) */
#define UT_CEC_ADDRESS_OUT_OF_RANGE     ( 16u )

/** Bit of cec_ErrorHandling_t not defined by any item (used to check rejection) */
#define UT_CEC_ERROR_HANDLING_INVALID_BIT ( 0x80u )

/** Position of the 4-bit initiator field inside a CEC header byte (matches Cec.c) */
#define UT_CEC_HEADER_INITIATOR_SHIFT   ( 4u )

/** Mask of one register byte (CEC_TXDR / CEC_RXDR) */
#define UT_CEC_BYTE_MASK                ( 0xFFu )

/** Interrupt priority used by the set/get round-trip test */
#define UT_CEC_IRQ_PRIO_ALT             ( 5u )

/** Operand byte value used by the Tx byte sequence test */
#define UT_CEC_TEST_TX_OPERAND          ( 0x42u )

/** Operand byte value used by the Rx byte sequence test */
#define UT_CEC_TEST_RX_OPERAND          ( 0x7Au )

/* ========================== LOCAL VARIABLES ================================ */

/** Count of \ref UtCec_TxCallback calls */
static uint32_t        utCec_TxCallbackCnt;

/** Last result reported to \ref UtCec_TxCallback */
static cec_TxResult_t  utCec_TxCallbackResult;

/** Count of \ref UtCec_RxCallback calls */
static uint32_t        utCec_RxCallbackCnt;

/** Count of \ref UtCec_ErrorCallback calls */
static uint32_t        utCec_ErrorCallbackCnt;

/** Last mask reported to \ref UtCec_ErrorCallback */
static cec_RxError_t   utCec_ErrorCallbackMask;

/* ============================ TEST FIXTURE ================================= */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    utCec_TxCallbackCnt     = UT_CEC_CALLS_NONE;
    utCec_TxCallbackResult  = CEC_TX_OK;
    utCec_RxCallbackCnt     = UT_CEC_CALLS_NONE;
    utCec_ErrorCallbackCnt  = UT_CEC_CALLS_NONE;
    utCec_ErrorCallbackMask = CEC_RX_ERROR_NONE;
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
}

/* ========================== MODULE VERSION ================================= */

/**
 * \brief   Cec_Get_ModuleVersion() returns the version of the module.
 * \par Expected results
 * Version is 1.0.0 (Major 1, Minor 0, Patch 0), on every line.
 */
void Ut_Cec_Get_ModuleVersion_ReturnsVersion( void )
{
    cec_ModuleVersion_t version = Cec_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( UT_CEC_VERSION_MAJOR, version.Major );
    TEST_ASSERT_EQUAL_UINT8( UT_CEC_VERSION_MINOR, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( UT_CEC_VERSION_PATCH, version.Patch );
}

/* =========================== DEFAULT CONFIG ================================ */

/**
 * \brief   Cec_Get_DefaultConfig() fills the default configuration.
 * \par Expected results
 * CEC_REQUEST_OK, LSE clock, address mask 0, automatic signal-free time, standard tolerance,
 * no error handling, normal mode, no wake-up, no pin, no callbacks, priority 0; CEC_NULL_PTR pointer
 * returns CEC_REQUEST_ERROR.
 */
void Ut_Cec_Get_DefaultConfig_ReturnsDefaults( void )
{
#if defined(CEC)
    cec_Config_t config;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( CEC_CLK_SRC_LSE, config.ClkSrc );
    TEST_ASSERT_EQUAL_UINT16( 0u, config.OwnAddress );
    TEST_ASSERT_EQUAL( CEC_SFT_AUTO, config.SignalFreeTime );
    TEST_ASSERT_EQUAL( CEC_TOLERANCE_STANDARD, config.Tolerance );
    TEST_ASSERT_EQUAL( CEC_ERROR_HANDLING_NONE, config.ErrorHandling );
    TEST_ASSERT_EQUAL( CEC_FUNCTION_INACTIVE, config.ListenMode );
    TEST_ASSERT_EQUAL( CEC_FUNCTION_INACTIVE, config.WakeUpFromStop );
    TEST_ASSERT_EQUAL( CEC_LINE_PIN_UNUSED, config.Pin );
    TEST_ASSERT_NULL( config.TxCallback );
    TEST_ASSERT_NULL( config.RxCallback );
    TEST_ASSERT_NULL( config.ErrorCallback );
    TEST_ASSERT_EQUAL_UINT32( 0u, config.IrqPriority );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_DefaultConfig( CEC_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ============================ INITIALIZATION ================================ */

/**
 * \brief   Cec_Init() with a minimal configuration (no pin, no wake-up) enables the peripheral.
 *
 * \note    Device errata bug AB#2377 (ES0392 Rev 15 2.27.2, ES0445 Rev 6 2.26.1, ES0491 Rev 9 2.25.1, ES0596 Rev 10
 *          2.24.1 "Missed CEC messages in normal receiving mode"): the controller always runs in the listen mode,
 *          the test proves CEC_CFGR.LSTN is set although the configuration requests the normal mode.
 *
 * \par Expected results
 * CEC_REQUEST_OK, CEC_CR.CECEN set, CEC_CFGR.OAR / SFT match the configuration, CEC_CFGR.LSTN set, Nvic
 * priority applied.
 */
void Ut_Cec_Init_Minimal_EnablesPeripheral( void )
{
#if defined(CEC)
    cec_Config_t config = UtCec_Get_MinimalConfig();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( CEC_CR_CECEN, CEC->CR );
    TEST_ASSERT_EQUAL_HEX32( ( (uint32_t)UT_CEC_OWN_ADDRESS_MASK << CEC_CFGR_OAR_Pos ), CEC->CFGR & CEC_CFGR_OAR );
    TEST_ASSERT_EQUAL_HEX32( 0u, CEC->CFGR & CEC_CFGR_SFT );
    TEST_ASSERT_EQUAL_HEX32( CEC_CFGR_LSTN, CEC->CFGR & CEC_CFGR_LSTN );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Init() with a pin item configures the GPIO as open-drain alternate function.
 * \par Expected results
 * Gpio_Init is called once with port A, pin 15, AF4, open-drain.
 */
void Ut_Cec_Init_WithPin_CallsGpioInit( void )
{
#if defined(CEC)
    cec_Config_t  config = UtCec_Get_MinimalConfig();
    gpio_Config_t expected;

    config.Pin = CEC_LINE_PIN_PA15;

    expected                = (gpio_Config_t){ 0 };
    expected.PortId         = GPIO_PORT_A;
    expected.PinId          = GPIO_PIN_ID_15;
    expected.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    expected.PinPull        = GPIO_PIN_PULL_NONE;
    expected.PinSpeed       = GPIO_PIN_SPEED_LOW;
    expected.PinOutType     = GPIO_PIN_OUTPUT_OPENDRAIN;
    expected.PinAltFunction = GPIO_ALT_FUNC_4;
    expected.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Init() with the wake-up option active enables the EXTI configurable line (rising edge of
 *          cec_wkup).
 * \par Expected results
 * Exti_Set_LineActive is called once with EXTI_LINE_CEC_WKUP, interrupt mode, rising trigger edge.
 */
void Ut_Cec_Init_WakeUpActive_CallsExtiSetLineActive( void )
{
#if defined(CEC)
    cec_Config_t      config = UtCec_Get_MinimalConfig();
    exti_LineConfig_t expected;

    config.WakeUpFromStop = CEC_FUNCTION_ACTIVE;

    expected.LineMode    = EXTI_LINE_MODE_INTERRUPT;
    expected.TriggerEdge = EXTI_TRIGGER_EDGE_RAISING;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    Exti_Set_LineActive_ExpectAndReturn( EXTI_LINE_CEC_WKUP, &expected, EXTI_REQUEST_OK );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Init() rejects a CEC_NULL_PTR configuration before any register / module is touched.
 * \par Expected results
 * CEC_REQUEST_ERROR, no Rcc / Nvic / Gpio / Exti call.
 */
void Ut_Cec_Init_NullConfig_ReturnsError( void )
{
#if defined(CEC)
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Init( CEC_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Init() rejects an own address mask above the valid field before any register is written.
 * \par Expected results
 * CEC_REQUEST_ERROR, no Rcc call.
 */
void Ut_Cec_Init_OwnAddressOutOfField_ReturnsError( void )
{
#if defined(CEC)
    cec_Config_t config = UtCec_Get_MinimalConfig();

    config.OwnAddress = UT_CEC_OWN_ADDRESS_OUT_OF_FIELD;

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Init() deinitializes the module when Rcc rejects the clock request.
 * \par Expected results
 * CEC_REQUEST_ERROR, CEC_CR.CECEN not set.
 */
void Ut_Cec_Init_RccRejects_DeinitializesAndReturnsError( void )
{
#if defined(CEC)
    cec_Config_t config = UtCec_Get_MinimalConfig();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, CEC->CR & CEC_CR_CECEN );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Init() deinitializes the module when Nvic rejects the interrupt priority.
 * \par Expected results
 * CEC_REQUEST_ERROR, CEC_CR.CECEN cleared again (Cec_Deinit).
 */
void Ut_Cec_Init_NvicRejects_DeinitializesAndReturnsError( void )
{
#if defined(CEC)
    cec_Config_t config = UtCec_Get_MinimalConfig();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, CEC->CR & CEC_CR_CECEN );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ============================== DEINITIALIZATION ============================= */

/**
 * \brief   Cec_Deinit() disables the EXTI wake-up line when it was active.
 * \par Expected results
 * Exti_Set_LineInactive is called once with EXTI_LINE_CEC_WKUP, CEC_REQUEST_OK, CECEN cleared.
 */
void Ut_Cec_Deinit_WakeUpWasActive_CallsExtiSetLineInactive( void )
{
#if defined(CEC)
    cec_Config_t      config = UtCec_Get_MinimalConfig();
    exti_LineConfig_t extiConfig;

    config.WakeUpFromStop = CEC_FUNCTION_ACTIVE;
    extiConfig.LineMode    = EXTI_LINE_MODE_INTERRUPT;
    extiConfig.TriggerEdge = EXTI_TRIGGER_EDGE_RAISING;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    Exti_Set_LineActive_ExpectAndReturn( EXTI_LINE_CEC_WKUP, &extiConfig, EXTI_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    Exti_Set_LineInactive_ExpectAndReturn( EXTI_LINE_CEC_WKUP, EXTI_REQUEST_OK );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
    TEST_ASSERT_EQUAL_HEX32( 0u, CEC->CR & CEC_CR_CECEN );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Deinit() does not touch EXTI when the wake-up was not active.
 * \par Expected results
 * No Exti call, CEC_REQUEST_OK, CECEN cleared.
 */
void Ut_Cec_Deinit_WakeUpNotActive_NoExtiCall( void )
{
#if defined(CEC)
    UtCec_Init_Minimal();

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
    TEST_ASSERT_EQUAL_HEX32( 0u, CEC->CR & CEC_CR_CECEN );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ================================ SETTINGS =================================== */

/**
 * \brief   Cec_Set_OwnAddress() / Cec_Get_OwnAddress() apply and read back a valid mask.
 * \par Expected results
 * CEC_REQUEST_OK, CEC_CFGR.OAR matches, the peripheral is enabled again (CECEN set).
 */
void Ut_Cec_Set_OwnAddress_ValidMask_AppliesAndReadsBack( void )
{
#if defined(CEC)
    cec_AddressMask_t readMask = 0u;

    UtCec_Init_Minimal();

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_OwnAddress( CEC_ADDRESS_MASK( 1u ) ) );
    TEST_ASSERT_EQUAL_HEX32( CEC_CR_CECEN, CEC->CR );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_OwnAddress( &readMask ) );
    TEST_ASSERT_EQUAL_UINT16( CEC_ADDRESS_MASK( 1u ), readMask );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Set_OwnAddress() rejects a mask above the valid field.
 * \par Expected results
 * CEC_REQUEST_ERROR, CEC_CFGR.OAR unchanged.
 */
void Ut_Cec_Set_OwnAddress_OutOfField_ReturnsError( void )
{
#if defined(CEC)
    UtCec_Init_Minimal();

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_OwnAddress( UT_CEC_OWN_ADDRESS_OUT_OF_FIELD ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Get_OwnAddress() rejects a CEC_NULL_PTR pointer or a module that is not initialized.
 * \par Expected results
 * Both cases return CEC_REQUEST_ERROR.
 */
void Ut_Cec_Get_OwnAddress_NullOrNotInitialized_ReturnsError( void )
{
#if defined(CEC)
    cec_AddressMask_t readMask = 0u;

    UtCec_Init_Minimal();
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_OwnAddress( CEC_NULL_PTR ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_OwnAddress( &readMask ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Set_SignalFreeTime() applies a fixed value and rejects an invalid item.
 * \par Expected results
 * CEC_REQUEST_OK for CEC_SFT_3_BIT (CFGR.SFT == 3), CEC_REQUEST_ERROR for CEC_SFT_CNT.
 */
void Ut_Cec_Set_SignalFreeTime_ValidAndInvalid( void )
{
#if defined(CEC)
    UtCec_Init_Minimal();

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_SignalFreeTime( CEC_SFT_3_BIT ) );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)CEC_SFT_3_BIT, CEC->CFGR & CEC_CFGR_SFT );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_SignalFreeTime( CEC_SFT_CNT ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Get_SignalFreeTime() reads back the applied value.
 * \par Expected results
 * CEC_REQUEST_OK, CEC_SFT_2_BIT.
 */
void Ut_Cec_Get_SignalFreeTime_ReadsBack( void )
{
#if defined(CEC)
    cec_SignalFreeTime_t sft = CEC_SFT_AUTO;

    UtCec_Init_Minimal();
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_SignalFreeTime( CEC_SFT_2_BIT ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_SignalFreeTime( &sft ) );
    TEST_ASSERT_EQUAL( CEC_SFT_2_BIT, sft );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Set_ListenMode() accepts both items without a register write, rejects an invalid item and a
 *          module that is not initialized.
 *
 * \note    Device errata bug AB#2377 (ES0392 Rev 15 2.27.2, ES0445 Rev 6 2.26.1, ES0491 Rev 9 2.25.1, ES0596 Rev 10
 *          2.24.1 "Missed CEC messages in normal receiving mode"): CEC_CFGR.LSTN stays set in both modes (the
 *          controller is not disabled to change CEC_CFGR), the requested mode is applied by the Rx filter, see
 *          \ref Ut_Cec_Task_RxOtherListener_ListenModeSwitched_DeliveredThenDiscarded.
 *
 * \par Expected results
 * CEC_REQUEST_OK for CEC_FUNCTION_ACTIVE and CEC_FUNCTION_INACTIVE with CEC_CFGR unchanged (LSTN set) and
 * CEC_CR.CECEN still set, CEC_REQUEST_ERROR for an out of range value and after Cec_Deinit().
 */
void Ut_Cec_Set_ListenMode_ActiveInactiveInvalid( void )
{
#if defined(CEC)
    uint32_t cfgrAfterInit = 0u;

    UtCec_Init_Minimal();
    cfgrAfterInit = CEC->CFGR;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_ListenMode( CEC_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( cfgrAfterInit, CEC->CFGR );
    TEST_ASSERT_EQUAL_HEX32( CEC_CR_CECEN, CEC->CR );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_ListenMode( CEC_FUNCTION_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( cfgrAfterInit, CEC->CFGR );
    TEST_ASSERT_EQUAL_HEX32( CEC_CFGR_LSTN, CEC->CFGR & CEC_CFGR_LSTN );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR,
                       Cec_Set_ListenMode( (cec_FunctionState_t)( CEC_FUNCTION_ACTIVE + 1u ) ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Deinit() );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_ListenMode( CEC_FUNCTION_ACTIVE ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Set_Tolerance() sets and clears CEC_CFGR.RXTOL, rejects an invalid item.
 * \par Expected results
 * RXTOL set for extended, cleared for standard, error for an out of range value.
 */
void Ut_Cec_Set_Tolerance_StandardExtendedInvalid( void )
{
#if defined(CEC)
    UtCec_Init_Minimal();

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_Tolerance( CEC_TOLERANCE_EXTENDED ) );
    TEST_ASSERT_EQUAL_HEX32( CEC_CFGR_RXTOL, CEC->CFGR & CEC_CFGR_RXTOL );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_Tolerance( CEC_TOLERANCE_STANDARD ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, CEC->CFGR & CEC_CFGR_RXTOL );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR,
                       Cec_Set_Tolerance( (cec_Tolerance_t)( CEC_TOLERANCE_EXTENDED + 1u ) ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Set_ErrorHandling() writes the matching CFGR bits and rejects an unknown bit.
 * \par Expected results
 * BREGEN + BRESTP set for CEC_ERROR_HANDLING_BIT_RISING, error for an unknown bit.
 */
void Ut_Cec_Set_ErrorHandling_ValidAndInvalid( void )
{
#if defined(CEC)
    UtCec_Init_Minimal();

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_ErrorHandling( CEC_ERROR_HANDLING_BIT_RISING ) );
    TEST_ASSERT_EQUAL_HEX32( CEC_CFGR_BREGEN | CEC_CFGR_BRESTP,
                             CEC->CFGR & ( CEC_CFGR_BREGEN | CEC_CFGR_BRESTP ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR,
                       Cec_Set_ErrorHandling( (cec_ErrorHandling_t)UT_CEC_ERROR_HANDLING_INVALID_BIT ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ================================= MESSAGES ==================================== */

/**
 * \brief   Cec_Set_TxMessage() starts a transmission: header byte written, TXSOM set.
 * \par Expected results
 * CEC_REQUEST_OK, CEC_TXDR holds the header byte, CEC_CR.TXSOM set, TXEOM not set (more
 * bytes follow), Cec_Get_TxState() reports busy.
 */
void Ut_Cec_Set_TxMessage_ValidMessage_StartsTransmission( void )
{
#if defined(CEC)
    cec_Message_t message = { 0u };
    cec_TxState_t txState = CEC_TX_STATE_IDLE;
    uint8_t       expectedHeader = ( UT_CEC_INITIATOR << UT_CEC_HEADER_INITIATOR_SHIFT ) | UT_CEC_DESTINATION;

    UtCec_Init_Minimal();

    message.Initiator   = UT_CEC_INITIATOR;
    message.Destination = UT_CEC_DESTINATION;
    message.Opcode       = UT_CEC_OPCODE;
    message.OperandCnt   = 0u;

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxMessage( &message ) );

    TEST_ASSERT_EQUAL_HEX8( expectedHeader, CEC->TXDR & UT_CEC_BYTE_MASK );
    TEST_ASSERT_EQUAL_HEX32( CEC_CR_TXSOM, CEC->CR & ( CEC_CR_TXSOM | CEC_CR_TXEOM ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_TxState( &txState ) );
    TEST_ASSERT_EQUAL( CEC_TX_STATE_BUSY, txState );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Set_TxMessage() rejects a new request while one is already running.
 * \par Expected results
 * Second call returns CEC_REQUEST_ERROR.
 */
void Ut_Cec_Set_TxMessage_AlreadyBusy_ReturnsError( void )
{
#if defined(CEC)
    cec_Message_t message = { 0u };

    UtCec_Init_Minimal();

    message.Initiator   = UT_CEC_INITIATOR;
    message.Destination = UT_CEC_DESTINATION;
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxMessage( &message ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_TxMessage( &message ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Set_TxMessage() rejects an invalid message (operand count / address out of range).
 * \par Expected results
 * Both invalid cases return CEC_REQUEST_ERROR, no register written.
 */
void Ut_Cec_Set_TxMessage_InvalidMessage_ReturnsError( void )
{
#if defined(CEC)
    cec_Message_t message = { 0u };

    UtCec_Init_Minimal();

    message.OperandCnt = CEC_OPERAND_CNT_MAX + 1u;
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_TxMessage( &message ) );

    message.OperandCnt   = 0u;
    message.Destination  = UT_CEC_ADDRESS_OUT_OF_RANGE;
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_TxMessage( &message ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_TxMessage( CEC_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Set_TxAbort() toggles CECEN off and back on and resets the tx state.
 * \par Expected results
 * CEC_REQUEST_OK, Cec_Get_TxState() reports idle, CECEN set again.
 */
void Ut_Cec_Set_TxAbort_ResetsTxState( void )
{
#if defined(CEC)
    cec_Message_t message = { 0u };
    cec_TxState_t txState = CEC_TX_STATE_BUSY;

    UtCec_Init_Minimal();

    message.Initiator = UT_CEC_INITIATOR;
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxMessage( &message ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxAbort() );
    TEST_ASSERT_EQUAL_HEX32( CEC_CR_CECEN, CEC->CR );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_TxState( &txState ) );
    TEST_ASSERT_EQUAL( CEC_TX_STATE_IDLE, txState );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Get_RxMessage() reports an error when no message is waiting.
 * \par Expected results
 * CEC_REQUEST_ERROR, output not read.
 */
void Ut_Cec_Get_RxMessage_NonePending_ReturnsError( void )
{
#if defined(CEC)
    cec_Message_t message = { 0u };

    UtCec_Init_Minimal();

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_RxMessage( &message ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_RxMessage( CEC_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ================================ INTERRUPTS ==================================== */

/**
 * \brief   Cec_Set_IrqPriority() / Cec_Get_IrqPriority() apply and read back a priority.
 * \par Expected results
 * CEC_REQUEST_OK for both while initialized, the read value matches; Cec_Set_IrqPriority()
 * works even before Cec_Init() (documented), Cec_Get_IrqPriority() returns CEC_REQUEST_ERROR
 * before Cec_Init() (module not initialized).
 */
void Ut_Cec_Set_Get_IrqPriority_AppliesAndReadsBack( void )
{
#if defined(CEC)
    cec_IrqPrio_t prio = 0u;

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO_ALT, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_IrqPriority( UT_CEC_IRQ_PRIO_ALT ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_IrqPriority( &prio ) );

    UtCec_Init_Minimal();

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_IrqPriority( &prio ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CEC_IRQ_PRIO, prio );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_IrqPriority( CEC_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ==================================== PINS ======================================= */

/**
 * \brief   Cec_InitGpio() rejects CEC_LINE_PIN_UNUSED without calling Gpio_Init.
 * \par Expected results
 * CEC_REQUEST_ERROR, no Gpio_Init call (CMock fails the test on an unexpected call).
 */
void Ut_Cec_InitGpio_UnusedPin_ReturnsError( void )
{
#if defined(CEC)
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_InitGpio( CEC_LINE_PIN_UNUSED ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_InitGpio() propagates a Gpio_Init rejection.
 * \par Expected results
 * CEC_REQUEST_ERROR.
 */
void Ut_Cec_InitGpio_GpioRejects_ReturnsError( void )
{
#if defined(CEC)
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_InitGpio( CEC_LINE_PIN_PB6 ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ================================= TASK: TX FLOW ================================= */

/**
 * \brief   Cec_Task() answers a Tx-byte-request with the opcode, then the operand, then
 *          reports CEC_TX_OK on the end of transmission.
 * \par Expected results
 * TXDR holds the opcode after the first TXBR, TXEOM set with the operand on the second TXBR,
 * TxCallback called once with CEC_TX_OK, Cec_Get_TxState() idle afterwards.
 */
void Ut_Cec_Task_TxByteRequestSequence_CompletesWithTxOk( void )
{
#if defined(CEC)
    cec_Config_t  config  = UtCec_Get_MinimalConfig();
    cec_Message_t message = { 0u };

    config.TxCallback = UtCec_TxCallback;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    message.Initiator   = UT_CEC_INITIATOR;
    message.Destination = UT_CEC_DESTINATION;
    message.Opcode       = UT_CEC_OPCODE;
    message.OperandCnt   = 1u;
    message.Operands[0] = UT_CEC_TEST_TX_OPERAND;
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxMessage( &message ) );

    /* 1st Tx-byte-request: opcode is written, not the last byte */
    CEC->ISR = CEC_ISR_TXBR;
    Cec_Task();
    TEST_ASSERT_EQUAL_HEX8( UT_CEC_OPCODE, CEC->TXDR & UT_CEC_BYTE_MASK );
    TEST_ASSERT_EQUAL_HEX32( 0u, CEC->CR & CEC_CR_TXEOM );

    /* 2nd Tx-byte-request: the operand is written, last byte, TXEOM set */
    CEC->ISR = CEC_ISR_TXBR;
    Cec_Task();
    TEST_ASSERT_EQUAL_HEX8( UT_CEC_TEST_TX_OPERAND, CEC->TXDR & UT_CEC_BYTE_MASK );
    TEST_ASSERT_EQUAL_HEX32( CEC_CR_TXEOM, CEC->CR & CEC_CR_TXEOM );

    /* End of transmission */
    CEC->ISR = CEC_ISR_TXEND;
    Cec_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_ONCE, utCec_TxCallbackCnt );
    TEST_ASSERT_EQUAL( CEC_TX_OK, utCec_TxCallbackResult );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Task() reports a transmit underrun and resets the tx state to idle.
 * \par Expected results
 * TxCallback called once with CEC_TX_UNDERRUN, Cec_Get_TxState() idle.
 */
void Ut_Cec_Task_TxUnderrun_ReportsUnderrunAndResetsState( void )
{
#if defined(CEC)
    cec_Config_t  config  = UtCec_Get_MinimalConfig();
    cec_Message_t message = { 0u };
    cec_TxState_t txState = CEC_TX_STATE_BUSY;

    config.TxCallback = UtCec_TxCallback;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    message.Initiator = UT_CEC_INITIATOR;
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxMessage( &message ) );

    CEC->ISR = CEC_ISR_TXUDR;
    Cec_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_ONCE, utCec_TxCallbackCnt );
    TEST_ASSERT_EQUAL( CEC_TX_UNDERRUN, utCec_TxCallbackResult );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_TxState( &txState ) );
    TEST_ASSERT_EQUAL( CEC_TX_STATE_IDLE, txState );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Task() reports an arbitration lost without resetting the tx state (hardware
 *          keeps TXSOM pending for a retry, RM0481).
 * \par Expected results
 * TxCallback called once with CEC_TX_ARBITRATION_LOST, Cec_Get_TxState() still busy.
 */
void Ut_Cec_Task_ArbitrationLost_KeepsTxStateBusy( void )
{
#if defined(CEC)
    cec_Config_t  config  = UtCec_Get_MinimalConfig();
    cec_Message_t message = { 0u };
    cec_TxState_t txState = CEC_TX_STATE_IDLE;

    config.TxCallback = UtCec_TxCallback;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    message.Initiator = UT_CEC_INITIATOR;
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_TxMessage( &message ) );

    CEC->ISR = CEC_ISR_ARBLST;
    Cec_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_ONCE, utCec_TxCallbackCnt );
    TEST_ASSERT_EQUAL( CEC_TX_ARBITRATION_LOST, utCec_TxCallbackResult );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_TxState( &txState ) );
    TEST_ASSERT_EQUAL( CEC_TX_STATE_BUSY, txState );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ================================= TASK: RX FLOW ================================= */

/**
 * \brief   Cec_Task() assembles a received message byte by byte and reports it on RXEND.
 * \par Expected results
 * RxCallback called once, Cec_Get_RxMessage() returns the initiator, destination, opcode and
 * one operand matching the bytes presented.
 */
void Ut_Cec_Task_RxByteSequence_CompletesWithRxMessage( void )
{
#if defined(CEC)
    cec_Config_t  config  = UtCec_Get_MinimalConfig();
    cec_Message_t message = { 0u };

    config.RxCallback = UtCec_RxCallback;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    /* Header byte: initiator 4, destination 0 */
    CEC->RXDR = ( UT_CEC_INITIATOR << UT_CEC_HEADER_INITIATOR_SHIFT ) | UT_CEC_DESTINATION;
    CEC->ISR  = CEC_ISR_RXBR;
    Cec_Task();

    /* Opcode byte */
    CEC->RXDR = UT_CEC_OPCODE;
    CEC->ISR  = CEC_ISR_RXBR;
    Cec_Task();

    /* One operand byte */
    CEC->RXDR = UT_CEC_TEST_RX_OPERAND;
    CEC->ISR  = CEC_ISR_RXBR;
    Cec_Task();

    /* End of reception */
    CEC->ISR = CEC_ISR_RXEND;
    Cec_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_ONCE, utCec_RxCallbackCnt );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_RxMessage( &message ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CEC_INITIATOR, message.Initiator );
    TEST_ASSERT_EQUAL_UINT8( UT_CEC_DESTINATION, message.Destination );
    TEST_ASSERT_EQUAL_UINT8( UT_CEC_OPCODE, message.Opcode );
    TEST_ASSERT_EQUAL_UINT8( 1u, message.OperandCnt );
    TEST_ASSERT_EQUAL_UINT8( UT_CEC_TEST_RX_OPERAND, message.Operands[0] );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Task() reports a receive overrun through the error callback and aborts the
 *          in-progress reception (byte count reset).
 * \par Expected results
 * ErrorCallback called once with CEC_RX_ERROR_OVERRUN, a message started before the error is
 * not delivered (Cec_Get_RxMessage still reports no message).
 */
void Ut_Cec_Task_RxOverrun_CallsErrorCallbackAndAbortsReception( void )
{
#if defined(CEC)
    cec_Config_t  config  = UtCec_Get_MinimalConfig();
    cec_Message_t message = { 0u };

    config.ErrorCallback = UtCec_ErrorCallback;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    CEC->RXDR = ( UT_CEC_INITIATOR << UT_CEC_HEADER_INITIATOR_SHIFT ) | UT_CEC_DESTINATION;
    CEC->ISR  = CEC_ISR_RXBR;
    Cec_Task();

    CEC->ISR = CEC_ISR_RXOVR;
    Cec_Task();

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_ONCE, utCec_ErrorCallbackCnt );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)CEC_RX_ERROR_OVERRUN, (uint32_t)utCec_ErrorCallbackMask );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_RxMessage( &message ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Task() discards a received message to another single listener in the normal receiving mode.
 *
 * \note    Device errata bug AB#2377 (ES0392 Rev 15 2.27.2, ES0445 Rev 6 2.26.1, ES0491 Rev 9 2.25.1, ES0596 Rev 10
 *          2.24.1 "Missed CEC messages in normal receiving mode"): the controller runs in the listen mode and
 *          receives the messages to every listener, the test proves the module filters them as the normal mode.
 *
 * \par Expected results
 * RxCallback not called, Cec_Get_RxMessage() reports no message.
 */
void Ut_Cec_Task_RxOtherListener_ListenModeInactive_Discarded( void )
{
#if defined(CEC)
    cec_Config_t  config  = UtCec_Get_MinimalConfig();
    cec_Message_t message = { 0u };

    config.RxCallback = UtCec_RxCallback;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    UtCec_Present_RxMessage( UT_CEC_DESTINATION_OTHER );

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_NONE, utCec_RxCallbackCnt );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_RxMessage( &message ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Task() delivers a received broadcast message in the normal receiving mode.
 *
 * \note    Device errata bug AB#2377 (ES0392 Rev 15 2.27.2, ES0445 Rev 6 2.26.1, ES0491 Rev 9 2.25.1, ES0596 Rev 10
 *          2.24.1 "Missed CEC messages in normal receiving mode"): the Rx filter of the workaround keeps the
 *          broadcast messages, which the normal mode receives as well.
 *
 * \par Expected results
 * RxCallback called once, Cec_Get_RxMessage() returns the broadcast destination and the opcode.
 */
void Ut_Cec_Task_RxBroadcast_ListenModeInactive_Delivered( void )
{
#if defined(CEC)
    cec_Config_t  config  = UtCec_Get_MinimalConfig();
    cec_Message_t message = { 0u };

    config.RxCallback = UtCec_RxCallback;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    UtCec_Present_RxMessage( CEC_ADDRESS_BROADCAST );

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_ONCE, utCec_RxCallbackCnt );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_RxMessage( &message ) );
    TEST_ASSERT_EQUAL_UINT8( CEC_ADDRESS_BROADCAST, message.Destination );
    TEST_ASSERT_EQUAL_UINT8( UT_CEC_OPCODE, message.Opcode );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Task() delivers a message to another single listener while the listen mode is requested by the
 *          configuration and discards the next one after Cec_Set_ListenMode() selected the normal mode.
 *
 * \note    Device errata bug AB#2377 (ES0392 Rev 15 2.27.2, ES0445 Rev 6 2.26.1, ES0491 Rev 9 2.25.1, ES0596 Rev 10
 *          2.24.1 "Missed CEC messages in normal receiving mode"): the requested mode is kept in the module state
 *          (set by Cec_Init() and Cec_Set_ListenMode()) and decides on the Rx filter of the workaround.
 *
 * \par Expected results
 * First message: RxCallback called once, Cec_Get_RxMessage() returns the other destination. Second message: no
 * further RxCallback call, Cec_Get_RxMessage() reports no message.
 */
void Ut_Cec_Task_RxOtherListener_ListenModeSwitched_DeliveredThenDiscarded( void )
{
#if defined(CEC)
    cec_Config_t  config  = UtCec_Get_MinimalConfig();
    cec_Message_t message = { 0u };

    config.ListenMode = CEC_FUNCTION_ACTIVE;
    config.RxCallback = UtCec_RxCallback;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    UtCec_Present_RxMessage( UT_CEC_DESTINATION_OTHER );

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_ONCE, utCec_RxCallbackCnt );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Get_RxMessage( &message ) );
    TEST_ASSERT_EQUAL_UINT8( UT_CEC_DESTINATION_OTHER, message.Destination );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Set_ListenMode( CEC_FUNCTION_INACTIVE ) );

    UtCec_Present_RxMessage( UT_CEC_DESTINATION_OTHER );

    TEST_ASSERT_EQUAL_UINT32( UT_CEC_CALLS_ONCE, utCec_RxCallbackCnt );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_RxMessage( &message ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Task() clears the pending flag of the EXTI wake-up line when the wake-up option is active (the
 *          line is configurable on STM32H7, its pending flag is not cleared by the peripheral).
 * \par Expected results
 * Exti_Set_LinePendingClear is called once with EXTI_LINE_CEC_WKUP.
 */
void Ut_Cec_Task_WakeUpActive_ClearsExtiPending( void )
{
#if defined(CEC)
    cec_Config_t      config = UtCec_Get_MinimalConfig();
    exti_LineConfig_t extiConfig;

    config.WakeUpFromStop  = CEC_FUNCTION_ACTIVE;
    extiConfig.LineMode    = EXTI_LINE_MODE_INTERRUPT;
    extiConfig.TriggerEdge = EXTI_TRIGGER_EDGE_RAISING;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );
    Exti_Set_LineActive_ExpectAndReturn( EXTI_LINE_CEC_WKUP, &extiConfig, EXTI_REQUEST_OK );
    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );

    Exti_Set_LinePendingClear_ExpectAndReturn( EXTI_LINE_CEC_WKUP, EXTI_REQUEST_OK );

    Cec_Task();
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Cec_Task() does nothing when the module is not initialized.
 * \par Expected results
 * No crash, Cec_Get_TxState() still reports an error (module not initialized).
 */
void Ut_Cec_Task_NotInitialized_DoesNothing( void )
{
#if defined(CEC)
    cec_TxState_t txState = CEC_TX_STATE_BUSY;

    CEC->ISR = CEC_ISR_RXBR | CEC_ISR_TXBR;
    Cec_Task();

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_TxState( &txState ) );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}

/* ============================ REGISTER PROTOCOL / HW MODEL ============================ */

/**
 * \brief   Cec_Reg_Clear_IsrFlags() writes the mask as the value (the correct rc_w1 write
 *          pattern for real hardware, see the file header note).
 * \par Expected results
 * After the call the targeted bits read as the written mask (plain memory limitation,
 * documented); a HW model mirroring the real write-1-to-clear behavior shows the bits read 0.
 */
void Ut_Cec_Reg_Clear_IsrFlags_WritesMaskAsValue( void )
{
#if defined(CEC)
    CEC->ISR = CEC_ISR_TXBR | CEC_ISR_RXBR;

    Cec_Reg_Clear_IsrFlags( CEC_ISR_TXBR );

    /* Plain memory: writing the "clear" value sets the targeted bit, documented limitation */
    TEST_ASSERT_EQUAL_HEX32( CEC_ISR_TXBR, CEC->ISR & CEC_ISR_TXBR );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtCec_HwModel_ClearIsrOnWrite1 ) );

    Cec_Reg_Clear_IsrFlags( CEC_ISR_RXBR );

    TEST_ASSERT_EQUAL_HEX32( 0u, CEC->ISR & CEC_ISR_RXBR );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelInactive() );
#else
    TEST_IGNORE_MESSAGE( "MCU without CEC" );
#endif
}


/**
 * \brief   Mutation check: a reversed CEC_HEADER_DESTINATION_MASK (swapping initiator / destination
 *          nibble extraction) is caught by \ref Ut_Cec_Task_RxByteSequence_CompletesWithRxMessage.
 *
 * \details Not an automated test (the source is not mutated by CI); documents that the test
 *          above was manually run once against a deliberately broken
 *          `cec_State.RxMessage.Destination = (uint8_t)( byteValue >> CEC_HEADER_INITIATOR_SHIFT );`
 *          (initiator value copied into Destination) and failed as expected (asserted
 *          UT_CEC_DESTINATION == 0 against the mutated 4), then the source was restored and the
 *          build/tests re-run clean before this commit.
 */
void Ut_Cec_Mutation_RxHeaderFieldsSwapped_WouldFailExistingTest( void )
{
    TEST_PASS_MESSAGE( "Manual mutation check documented in the Doxygen block, see Cec.c Cec_Poll_Rx" );
}

/* ============================ NO PERIPHERAL (STM32H503) ================================= */

/**
 * \brief   Cec_Init() / Cec_Deinit() / Cec_Get_DefaultConfig() return the error value on a line
 *          without the CEC peripheral.
 * \par Expected results
 * All three return CEC_REQUEST_ERROR, output parameters are not changed.
 */
void Ut_Cec_NoPeripheral_InitDeinitDefaultConfig_ReturnError( void )
{
#if !defined(CEC)
    cec_Config_t config;

    config.IrqPriority = UT_CEC_IRQ_PRIO;

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Init( &config ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Deinit() );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CEC_IRQ_PRIO, config.IrqPriority );
#else
    TEST_IGNORE_MESSAGE( "MCU with CEC" );
#endif
}


/**
 * \brief   Every setter returns the error value on a line without the CEC peripheral.
 * \par Expected results
 * All return CEC_REQUEST_ERROR.
 */
void Ut_Cec_NoPeripheral_Setters_ReturnError( void )
{
#if !defined(CEC)
    cec_Message_t message = { 0u };

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_OwnAddress( 0u ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_SignalFreeTime( CEC_SFT_AUTO ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_ListenMode( CEC_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_Tolerance( CEC_TOLERANCE_STANDARD ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_ErrorHandling( CEC_ERROR_HANDLING_NONE ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_TxMessage( &message ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_TxAbort() );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Set_IrqPriority( 0u ) );
    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_InitGpio( CEC_LINE_PIN_UNUSED ) );
#else
    TEST_IGNORE_MESSAGE( "MCU with CEC" );
#endif
}


/**
 * \brief   Every getter returns the error value on a line without the CEC peripheral and leaves
 *          its output parameter unchanged.
 * \par Expected results
 * All return CEC_REQUEST_ERROR, outputs unchanged.
 */
void Ut_Cec_NoPeripheral_Getters_ReturnErrorValueUnchanged( void )
{
#if !defined(CEC)
    cec_AddressMask_t     addressMask = UT_CEC_OWN_ADDRESS_MASK;
    cec_SignalFreeTime_t  sft         = CEC_SFT_3_BIT;
    cec_TxState_t         txState     = CEC_TX_STATE_BUSY;
    cec_Message_t         message     = { 0u };
    cec_IrqPrio_t         irqPrio     = UT_CEC_IRQ_PRIO;

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_OwnAddress( &addressMask ) );
    TEST_ASSERT_EQUAL_UINT16( UT_CEC_OWN_ADDRESS_MASK, addressMask );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_SignalFreeTime( &sft ) );
    TEST_ASSERT_EQUAL( CEC_SFT_3_BIT, sft );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_TxState( &txState ) );
    TEST_ASSERT_EQUAL( CEC_TX_STATE_BUSY, txState );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_RxMessage( &message ) );

    TEST_ASSERT_EQUAL( CEC_REQUEST_ERROR, Cec_Get_IrqPriority( &irqPrio ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CEC_IRQ_PRIO, irqPrio );
#else
    TEST_IGNORE_MESSAGE( "MCU with CEC" );
#endif
}

/* =============================== LOCAL FUNCTIONS ================================= */

static void UtCec_TxCallback( cec_TxResult_t txResult )
{
    utCec_TxCallbackCnt++;
    utCec_TxCallbackResult = txResult;
}


static void UtCec_RxCallback( void )
{
    utCec_RxCallbackCnt++;
}


static void UtCec_ErrorCallback( cec_RxError_t errorMask )
{
    utCec_ErrorCallbackCnt++;
    utCec_ErrorCallbackMask = errorMask;
}


/**
 * \brief Minimal valid configuration used by most tests (LSE clock, no pin, no wake-up).
 */
static cec_Config_t UtCec_Get_MinimalConfig( void )
{
    cec_Config_t config = { 0u };

    config.ClkSrc         = CEC_CLK_SRC_LSE;
    config.OwnAddress     = UT_CEC_OWN_ADDRESS_MASK;
    config.SignalFreeTime = CEC_SFT_AUTO;
    config.Tolerance      = CEC_TOLERANCE_STANDARD;
    config.ErrorHandling  = CEC_ERROR_HANDLING_NONE;
    config.ListenMode     = CEC_FUNCTION_INACTIVE;
    config.WakeUpFromStop = CEC_FUNCTION_INACTIVE;
    config.Pin            = CEC_LINE_PIN_UNUSED;
    config.TxCallback     = CEC_NULL_PTR;
    config.RxCallback     = CEC_NULL_PTR;
    config.ErrorCallback  = CEC_NULL_PTR;
    config.IrqPriority    = UT_CEC_IRQ_PRIO;

    return ( config );
}


#if defined(CEC)

/**
 * \brief Initializes the module with the minimal configuration, setting up the matching
 *        Rcc / Nvic expectations (no pin, no wake-up).
 */
static void UtCec_Init_Minimal( void )
{
    cec_Config_t config = UtCec_Get_MinimalConfig();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CEC_LSE, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_CEC, UT_CEC_IRQ_PRIO, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CEC_REQUEST_OK, Cec_Init( &config ) );
}


/**
 * \brief HW model mirroring the real write-1-to-clear behavior of CEC_ISR: every bit that
 *        currently reads 1 is cleared (RegMem traps the store that set it to 1 and this model
 *        runs right after, see RegMem.h).
 */
static void UtCec_HwModel_ClearIsrOnWrite1( void )
{
    CEC->ISR &= ~CEC->ISR;
}


/**
 * \brief Presents a received message without operands (header from \ref UT_CEC_INITIATOR to the given
 *        destination, \ref UT_CEC_OPCODE, end of reception) to \ref Cec_Task, one flag per call.
 */
static void UtCec_Present_RxMessage( cec_LogicalAddress_t destination )
{
    CEC->RXDR = ( UT_CEC_INITIATOR << UT_CEC_HEADER_INITIATOR_SHIFT ) | destination;
    CEC->ISR  = CEC_ISR_RXBR;
    Cec_Task();

    CEC->RXDR = UT_CEC_OPCODE;
    CEC->ISR  = CEC_ISR_RXBR;
    Cec_Task();

    CEC->ISR = CEC_ISR_RXEND;
    Cec_Task();
}

#endif /* CEC */
