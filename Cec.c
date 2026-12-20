/**
 * \author Mr.Nobody
 * \file Cec.c
 * \ingroup Cec
 * \brief Cec module functionality (STM32H7 and STM32H7R / STM32H7S).
 *
 * HDMI-CEC message tx/rx, bit timing tolerance, signal-free-time handling, error
 * detection, listen mode and wake-up from Stop mode (HDMI-CEC 1.4, RM0433 chapter 59,
 * the same controller in RM0399, RM0455, RM0468 and RM0477).
 *
 * The peripheral exists on every STM32H7 and STM32H7R / STM32H7S line; every public
 * function still checks it (`#if defined(CEC)`, the CMSIS instance macro) and without it
 * only returns \ref CEC_REQUEST_ERROR, keeping its signature (\ref Cec_Task does nothing,
 * \ref Cec_Get_ModuleVersion returns the version).
 *
 * The EXTI wake-up line of the CEC is configurable on STM32H7 (direct on STM32H5): it is
 * enabled for the rising edge and \ref Cec_Task clears its pending flag.
 *
 * Deviation from the master README (reported, not a silent change of the public
 * interface):
 * - No real NVIC interrupt vector is wired (no \ref Nvic_Set_PeriphIrq_Handler /
 *   \ref Nvic_Set_PeriphIrq_Active call): \ref Cec_Init only sets the interrupt
 *   priority. \ref Cec_Task polls CEC_ISR instead and services the transmit / receive
 *   / error flow from there, matching the precedent already used by the Rtc and Tamp
 *   modules of this wave (see their module reports). The hardware status flags are
 *   set regardless of CEC_IER, so polling observes the same events a real ISR would.
 * - A CEC message is modeled as header + opcode + operands (2 .. 16 bytes); the
 *   single-byte "ping" message (header only, no opcode byte at all) described by the
 *   HDMI-CEC 1.4 specification is not distinguished by \ref cec_Message_t and is not
 *   produced by \ref Cec_Set_TxMessage.
 * - CEC_CFGR.SFTOPT (automatic SFT timer start at the end of the previous
 *   transmission/reception instead of at TXSOM) is not exposed in \ref cec_Config_t
 *   (not listed by the specification's configuration struct); it is left at its
 *   reset value (0, SFT timer starts at TXSOM).
 *
 */
/* ============================== INCLUDES ================================== */
#include "Cec.h"                            /* Self include                   */
#include "Cec_Port.h"                       /* Own port file include          */
#include "Cec_Types.h"                      /* Module types definitions       */
#include "Cec_Reg.h"                        /* Register access                */
#include "Rcc_Port.h"                       /* Kernel clock selection          */
#include "Nvic_Port.h"                      /* Interrupt priority              */
#include "Gpio_Port.h"                      /* CEC line pin                    */
#include "Exti_Port.h"                      /* Wake-up from Stop mode          */
#include "Stm32.h"                          /* CEC register bit masks         */
/* ============================== TYPEDEFS ================================== */

#if defined(CEC)

/* ======================== FORWARD DECLARATIONS ============================ */

static cec_RequestState_t Cec_Check_Config     ( const cec_Config_t * const cecConfig );
static cec_RequestState_t Cec_Select_ClkPeriph ( cec_ClkSource_t clkSrc, rcc_PeriphId_t * const periphId );
static cec_RequestState_t Cec_Set_ClockActive  ( cec_ClkSource_t clkSrc );
static cec_RequestState_t Cec_Modify_Cfgr       ( uint32_t cfgrMask, uint32_t cfgrValue );

static void Cec_Poll_Tx     ( uint32_t isrFlags );
static void Cec_Poll_Rx     ( uint32_t isrFlags );
static void Cec_Poll_Errors ( uint32_t isrFlags );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** \brief Highest valid value of \ref cec_AddressMask_t (bits 0 .. 14, CEC_CFGR.OAR) */
#define CEC_OWN_ADDRESS_MASK_MAX    ( 0x7FFFu )

/** \brief Mask of every bit defined by \ref cec_ErrorHandling_t */
#define CEC_ERROR_HANDLING_MASK_ALL ( (uint32_t)CEC_ERROR_HANDLING_BIT_RISING    | \
                                      (uint32_t)CEC_ERROR_HANDLING_LONG_PERIOD   | \
                                      (uint32_t)CEC_ERROR_HANDLING_NO_BROADCAST  | \
                                      (uint32_t)CEC_ERROR_HANDLING_STOP_ON_ERROR   )

/** \brief Count of bytes already present before the operands (header + opcode) */
#define CEC_MESSAGE_HEADER_BYTES    ( 2u )

/** \brief Register value without any bit set */
#define CEC_REG_BITS_CLEAR_RAW      ( 0u )

/** \brief Mask covering every bit of a 32-bit register */
#define CEC_REG_FULL_MASK_RAW       ( 0xFFFFFFFFu )

/** \brief Position of the 4-bit initiator field inside the CEC header byte */
#define CEC_HEADER_INITIATOR_SHIFT  ( 4u )

/** \brief Mask of the 4-bit destination field inside the CEC header byte */
#define CEC_HEADER_DESTINATION_MASK ( 0x0Fu )

/** \brief Byte index of the message header (\ref cec_State_t.TxByteCnt / RxByteCnt) */
#define CEC_BYTE_IDX_HEADER         ( 0u )

/** \brief Byte index of the message opcode */
#define CEC_BYTE_IDX_OPCODE         ( 1u )

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/** \brief Module runtime state */
static cec_State_t cec_State =
{
    .Initialized      = CEC_FUNCTION_INACTIVE,
    .WakeUpFromStop   = CEC_FUNCTION_INACTIVE,
    .ListenMode       = CEC_FUNCTION_INACTIVE,
    .TxCallback       = CEC_NULL_PTR,
    .RxCallback       = CEC_NULL_PTR,
    .ErrorCallback    = CEC_NULL_PTR,
    .RxMessagePending = CEC_FLAG_INACTIVE,
    .RxByteCnt        = 0u,
    .TxState          = CEC_TX_STATE_IDLE,
    .TxByteCnt        = 0u,
    .IrqPriority      = 0u,
};

#endif /* CEC */

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Returns module SW version
 *
 * \return Module SW version
 */
cec_ModuleVersion_t Cec_Get_ModuleVersion( void )
{
    cec_ModuleVersion_t retVersion;

    retVersion.Major = 1u;
    retVersion.Minor = 0u;
    retVersion.Patch = 0u;

    return ( retVersion );
}


/**
 * \brief Main task of the module: polls the CEC interrupt and status register and
 *        services the transmit / receive / error flow (see the Cec.c file header
 *        deviation note on why this is polled instead of a wired NVIC vector).
 */
void Cec_Task( void )
{
#if defined(CEC)
    if( CEC_FUNCTION_ACTIVE == cec_State.Initialized )
    {
        const uint32_t isrFlags = Cec_Reg_Get_IsrFlags();

        Cec_Poll_Tx( isrFlags );
        Cec_Poll_Rx( isrFlags );
        Cec_Poll_Errors( isrFlags );

        if( CEC_FUNCTION_ACTIVE == cec_State.WakeUpFromStop )
        {
            /* The wake-up line is configurable on STM32H7: its pending flag keeps the CPU interrupt active
             * (and a next Stop mode would end at once) until it is cleared (RM0433 20.4) */
            (void)Exti_Set_LinePendingClear( EXTI_LINE_CEC_WKUP );
        }
        else
        {
            /* Wake-up from Stop mode not used */
        }
    }
    else
    {
        /* Module not initialized, nothing to poll */
    }
#endif /* CEC */

    return;
}


/**
 * \brief Fills a configuration with the module defaults.
 *
 * \param cecConfig [out]: Configuration filled with the defaults
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR for \ref CEC_NULL_PTR
 */
cec_RequestState_t Cec_Get_DefaultConfig( cec_Config_t * const cecConfig )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( CEC_NULL_PTR != cecConfig )
    {
        cecConfig->ClkSrc         = CEC_CLK_SRC_LSE;
        cecConfig->OwnAddress     = 0u;
        cecConfig->SignalFreeTime = CEC_SFT_AUTO;
        cecConfig->Tolerance      = CEC_TOLERANCE_STANDARD;
        cecConfig->ErrorHandling  = CEC_ERROR_HANDLING_NONE;
        cecConfig->ListenMode     = CEC_FUNCTION_INACTIVE;
        cecConfig->WakeUpFromStop = CEC_FUNCTION_INACTIVE;
        cecConfig->Pin            = CEC_LINE_PIN_UNUSED;
        cecConfig->TxCallback     = CEC_NULL_PTR;
        cecConfig->RxCallback     = CEC_NULL_PTR;
        cecConfig->ErrorCallback  = CEC_NULL_PTR;
        cecConfig->IrqPriority    = 0u;

        retState = CEC_REQUEST_OK;
    }
    else
    {
        /* Invalid output pointer, no action required */
    }
#else
    (void)cecConfig;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Initializes the HDMI-CEC controller: kernel clock, the pin (if requested),
 *        the addresses, the timing, the error handling, the listen mode, the wake-up
 *        from Stop mode and the interrupt priority, then enables the controller.
 *
 * \param cecConfig [in]: Requested configuration, never \ref CEC_NULL_PTR
 * \return \ref CEC_REQUEST_OK once every step succeeded and was verified, otherwise
 *         \ref CEC_REQUEST_ERROR (the module is deinitialized, nothing stays applied)
 */
cec_RequestState_t Cec_Init( const cec_Config_t * const cecConfig )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    cec_RequestState_t checkState = CEC_REQUEST_ERROR;

    checkState = Cec_Check_Config( cecConfig );

    if( CEC_REQUEST_OK == checkState )
    {
        cec_RequestState_t clkState  = Cec_Set_ClockActive( cecConfig->ClkSrc );
        cec_RequestState_t pinState  = CEC_REQUEST_OK;
        cec_RequestState_t cfgState  = CEC_REQUEST_ERROR;
        cec_RequestState_t prioState = CEC_REQUEST_ERROR;
        cec_RequestState_t wkupState = CEC_REQUEST_OK;

        if( CEC_LINE_PIN_UNUSED != cecConfig->Pin )
        {
            pinState = Cec_InitGpio( cecConfig->Pin );
        }
        else
        {
            /* The application configures the pin itself */
        }

        if( ( CEC_REQUEST_OK == clkState ) &&
            ( CEC_REQUEST_OK == pinState )    )
        {
            uint32_t cfgrValue = CEC_REG_BITS_CLEAR_RAW;

            cfgrValue |= ( (uint32_t)cecConfig->OwnAddress << CEC_CFGR_OAR_Pos ) & CEC_CFGR_OAR;
            cfgrValue |= ( (uint32_t)cecConfig->SignalFreeTime << CEC_CFGR_SFT_Pos ) & CEC_CFGR_SFT;

            if( CEC_TOLERANCE_EXTENDED == cecConfig->Tolerance )
            {
                cfgrValue |= CEC_CFGR_RXTOL;
            }
            else
            {
                /* Standard tolerance, bit left cleared */
            }

            /* Device errata "Missed CEC messages in normal receiving mode": the controller always runs in the
             * listen mode, the messages to other single listeners are discarded by Cec_Poll_Rx unless the listen
             * mode is requested (cec_State.ListenMode) */
            cfgrValue |= CEC_CFGR_LSTN;

            if( 0u != ( (uint32_t)cecConfig->ErrorHandling & (uint32_t)CEC_ERROR_HANDLING_BIT_RISING ) )
            {
                cfgrValue |= ( CEC_CFGR_BREGEN | CEC_CFGR_BRESTP );
            }
            else
            {
                /* No error-bit generation on a bit rising error */
            }

            if( 0u != ( (uint32_t)cecConfig->ErrorHandling & (uint32_t)CEC_ERROR_HANDLING_LONG_PERIOD ) )
            {
                cfgrValue |= CEC_CFGR_LBPEGEN;
            }
            else
            {
                /* No error-bit generation on a long bit period error */
            }

            if( 0u != ( (uint32_t)cecConfig->ErrorHandling & (uint32_t)CEC_ERROR_HANDLING_NO_BROADCAST ) )
            {
                cfgrValue |= CEC_CFGR_BRDNOGEN;
            }
            else
            {
                /* Error-bit generation not suppressed on a broadcast message */
            }

            if( 0u != ( (uint32_t)cecConfig->ErrorHandling & (uint32_t)CEC_ERROR_HANDLING_STOP_ON_ERROR ) )
            {
                cfgrValue |= CEC_CFGR_BRESTP;
            }
            else
            {
                /* Reception not stopped on a bit rising error */
            }

            const cec_RequestState_t disState = Cec_Reg_Set_Disable();

            if( CEC_REQUEST_OK == disState )
            {
                cfgState = Cec_Reg_Set_Config( cfgrValue, CEC_REG_BITS_CLEAR_RAW );
            }
            else
            {
                cfgState = CEC_REQUEST_ERROR;
            }
        }
        else
        {
            cfgState = CEC_REQUEST_ERROR;
        }

        if( CEC_REQUEST_OK == cfgState )
        {
            cfgState = Cec_Reg_Set_Enable();
        }
        else
        {
            /* Already failed above, the peripheral is not enabled */
        }

        if( CEC_REQUEST_OK == cfgState )
        {
            const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_CEC,
                                                                           cecConfig->IrqPriority );

            if( NVIC_REQUEST_OK == nvicState )
            {
                prioState = CEC_REQUEST_OK;
            }
            else
            {
                prioState = CEC_REQUEST_ERROR;
            }
        }
        else
        {
            /* Already failed above, the priority is not applied */
        }

        if( ( CEC_REQUEST_OK      == prioState                 ) &&
            ( CEC_FUNCTION_ACTIVE == cecConfig->WakeUpFromStop )    )
        {
            exti_LineConfig_t extiConfig;

            /* Configurable line on STM32H7 (85, 54 on STM32H7R / H7S): rising edge of cec_wkup */
            extiConfig.LineMode    = EXTI_LINE_MODE_INTERRUPT;
            extiConfig.TriggerEdge = EXTI_TRIGGER_EDGE_RAISING;

            const exti_RequestState_t extiState = Exti_Set_LineActive( EXTI_LINE_CEC_WKUP, &extiConfig );

            if( EXTI_REQUEST_OK == extiState )
            {
                wkupState = CEC_REQUEST_OK;
            }
            else
            {
                wkupState = CEC_REQUEST_ERROR;
            }
        }
        else
        {
            /* Wake-up not requested, or a previous step already failed */
        }

        if( ( CEC_REQUEST_OK == prioState ) &&
            ( CEC_REQUEST_OK == wkupState )    )
        {
            cec_State.TxCallback       = cecConfig->TxCallback;
            cec_State.RxCallback       = cecConfig->RxCallback;
            cec_State.ErrorCallback    = cecConfig->ErrorCallback;
            cec_State.IrqPriority      = cecConfig->IrqPriority;
            cec_State.WakeUpFromStop   = cecConfig->WakeUpFromStop;
            cec_State.ListenMode       = cecConfig->ListenMode;
            cec_State.RxMessagePending = CEC_FLAG_INACTIVE;
            cec_State.RxByteCnt        = 0u;
            cec_State.TxState          = CEC_TX_STATE_IDLE;
            cec_State.TxByteCnt        = 0u;
            cec_State.Initialized      = CEC_FUNCTION_ACTIVE;

            retState = CEC_REQUEST_OK;
        }
        else
        {
            /* One of the steps failed, nothing stays half-configured */
            (void)Cec_Deinit();
            retState = CEC_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid configuration, nothing is written */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)cecConfig;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Deinitializes the module: disables the wake-up line (if it was active) and
 *        the CEC peripheral, and resets the runtime state.
 *
 * \return \ref CEC_REQUEST_OK if every step succeeded, otherwise \ref CEC_REQUEST_ERROR
 */
cec_RequestState_t Cec_Deinit( void )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    cec_RequestState_t wkupState = CEC_REQUEST_OK;
    cec_RequestState_t disState  = CEC_REQUEST_ERROR;

    if( CEC_FUNCTION_ACTIVE == cec_State.WakeUpFromStop )
    {
        const exti_RequestState_t extiState = Exti_Set_LineInactive( EXTI_LINE_CEC_WKUP );

        if( EXTI_REQUEST_OK == extiState )
        {
            wkupState = CEC_REQUEST_OK;
        }
        else
        {
            wkupState = CEC_REQUEST_ERROR;
        }
    }
    else
    {
        /* Wake-up was not active, no action required */
    }

    disState = Cec_Reg_Set_Disable();

    if( ( CEC_REQUEST_OK == wkupState ) &&
        ( CEC_REQUEST_OK == disState  )    )
    {
        retState = CEC_REQUEST_OK;
    }
    else
    {
        retState = CEC_REQUEST_ERROR;
    }

    cec_State.Initialized      = CEC_FUNCTION_INACTIVE;
    cec_State.WakeUpFromStop   = CEC_FUNCTION_INACTIVE;
    cec_State.ListenMode       = CEC_FUNCTION_INACTIVE;
    cec_State.TxCallback       = CEC_NULL_PTR;
    cec_State.RxCallback       = CEC_NULL_PTR;
    cec_State.ErrorCallback    = CEC_NULL_PTR;
    cec_State.RxMessagePending = CEC_FLAG_INACTIVE;
    cec_State.RxByteCnt        = 0u;
    cec_State.TxState          = CEC_TX_STATE_IDLE;
    cec_State.TxByteCnt        = 0u;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Sets the bit mask of the logical addresses accepted as the destination of a
 *        received message (CEC_CFGR.OAR). The peripheral is briefly disabled and
 *        re-enabled (mandatory to write CEC_CFGR, RM0433), any on-going reception or
 *        transmission is aborted by this.
 *
 * \param addressMask [in]: Bit mask, `CEC_OWN_ADDRESS_MASK_MAX` at most
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR otherwise
 */
cec_RequestState_t Cec_Set_OwnAddress( cec_AddressMask_t addressMask )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( CEC_OWN_ADDRESS_MASK_MAX >= addressMask )
    {
        const uint32_t value = ( (uint32_t)addressMask << CEC_CFGR_OAR_Pos ) & CEC_CFGR_OAR;

        retState = Cec_Modify_Cfgr( CEC_CFGR_OAR, value );
    }
    else
    {
        /* Mask out of its register field, nothing is written */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)addressMask;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Returns the bit mask of the accepted logical addresses.
 *
 * \param addressMask [out]: Current bit mask
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR for \ref CEC_NULL_PTR
 *         or when the module is not initialized
 */
cec_RequestState_t Cec_Get_OwnAddress( cec_AddressMask_t * const addressMask )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( ( CEC_NULL_PTR        != addressMask           ) &&
        ( CEC_FUNCTION_ACTIVE == cec_State.Initialized )    )
    {
        const uint32_t cfgrValue = Cec_Get_RegVal( CEC_REG_CFGR, CEC_CFGR_OAR );

        *addressMask = (cec_AddressMask_t)( cfgrValue >> CEC_CFGR_OAR_Pos );
        retState     = CEC_REQUEST_OK;
    }
    else
    {
        /* Invalid output pointer or module not initialized */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)addressMask;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Sets the idle time required before a transmission (CEC_CFGR.SFT).
 *
 * \param signalFreeTime [in]: Requested signal-free time
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR otherwise
 */
cec_RequestState_t Cec_Set_SignalFreeTime( cec_SignalFreeTime_t signalFreeTime )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( CEC_SFT_CNT > signalFreeTime )
    {
        const uint32_t value = ( (uint32_t)signalFreeTime << CEC_CFGR_SFT_Pos ) & CEC_CFGR_SFT;

        retState = Cec_Modify_Cfgr( CEC_CFGR_SFT, value );
    }
    else
    {
        /* Not a valid item, nothing is written */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)signalFreeTime;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Returns the currently configured signal-free time.
 *
 * \param signalFreeTime [out]: Current signal-free time
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR for \ref CEC_NULL_PTR
 *         or when the module is not initialized
 */
cec_RequestState_t Cec_Get_SignalFreeTime( cec_SignalFreeTime_t * const signalFreeTime )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( ( CEC_NULL_PTR        != signalFreeTime        ) &&
        ( CEC_FUNCTION_ACTIVE == cec_State.Initialized )    )
    {
        const uint32_t cfgrValue = Cec_Get_RegVal( CEC_REG_CFGR, CEC_CFGR_SFT );

        *signalFreeTime = (cec_SignalFreeTime_t)( cfgrValue >> CEC_CFGR_SFT_Pos );
        retState        = CEC_REQUEST_OK;
    }
    else
    {
        /* Invalid output pointer or module not initialized */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)signalFreeTime;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Switches the listen-only (sniffer) mode on or off.
 *
 * \note Device errata (ES0392 2.27.2, ES0445 2.26.1, ES0491 2.25.1, ES0596 2.24.1 "Missed CEC messages in normal
 *       receiving mode"): the controller always runs in the listen mode (CEC_CFGR.LSTN set by \ref Cec_Init), the
 *       requested mode only decides whether the messages to other single listeners are delivered (listen mode)
 *       or discarded (normal mode); no register is written.
 *
 * \param listenMode [in]: \ref CEC_FUNCTION_ACTIVE selects the listen mode
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR when the module is not initialized or the item is
 *         not valid
 */
cec_RequestState_t Cec_Set_ListenMode( cec_FunctionState_t listenMode )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( ( CEC_FUNCTION_ACTIVE == cec_State.Initialized ) &&
        ( CEC_FUNCTION_ACTIVE >= listenMode            )    )
    {
        cec_State.ListenMode = listenMode;

        retState = CEC_REQUEST_OK;
    }
    else
    {
        /* Module not initialized or not a valid item, nothing is changed */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)listenMode;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Sets the bit timing tolerance of the received bits (CEC_CFGR.RXTOL).
 *
 * \param tolerance [in]: Requested tolerance
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR otherwise
 */
cec_RequestState_t Cec_Set_Tolerance( cec_Tolerance_t tolerance )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( CEC_TOLERANCE_EXTENDED == tolerance )
    {
        retState = Cec_Modify_Cfgr( CEC_CFGR_RXTOL, CEC_CFGR_RXTOL );
    }
    else if( CEC_TOLERANCE_STANDARD == tolerance )
    {
        retState = Cec_Modify_Cfgr( CEC_CFGR_RXTOL, CEC_REG_BITS_CLEAR_RAW );
    }
    else
    {
        /* Not a valid item, nothing is written */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)tolerance;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Sets the error bit generation / stop on error options (CEC_CFGR.BREGEN /
 *        LBPEGEN / BRDNOGEN / BRESTP).
 *
 * \param errorHandling [in]: OR of \ref cec_ErrorHandling_t bits
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR otherwise
 */
cec_RequestState_t Cec_Set_ErrorHandling( cec_ErrorHandling_t errorHandling )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( CEC_REG_BITS_CLEAR_RAW == ( (uint32_t)errorHandling & ~CEC_ERROR_HANDLING_MASK_ALL ) )
    {
        uint32_t cfgrValue = CEC_REG_BITS_CLEAR_RAW;

        if( 0u != ( (uint32_t)errorHandling & (uint32_t)CEC_ERROR_HANDLING_BIT_RISING ) )
        {
            cfgrValue |= ( CEC_CFGR_BREGEN | CEC_CFGR_BRESTP );
        }
        else
        {
            /* No error-bit generation on a bit rising error */
        }

        if( 0u != ( (uint32_t)errorHandling & (uint32_t)CEC_ERROR_HANDLING_LONG_PERIOD ) )
        {
            cfgrValue |= CEC_CFGR_LBPEGEN;
        }
        else
        {
            /* No error-bit generation on a long bit period error */
        }

        if( 0u != ( (uint32_t)errorHandling & (uint32_t)CEC_ERROR_HANDLING_NO_BROADCAST ) )
        {
            cfgrValue |= CEC_CFGR_BRDNOGEN;
        }
        else
        {
            /* Error-bit generation not suppressed on a broadcast message */
        }

        if( 0u != ( (uint32_t)errorHandling & (uint32_t)CEC_ERROR_HANDLING_STOP_ON_ERROR ) )
        {
            cfgrValue |= CEC_CFGR_BRESTP;
        }
        else
        {
            /* Reception not stopped on a bit rising error */
        }

        retState = Cec_Modify_Cfgr( ( CEC_CFGR_BREGEN | CEC_CFGR_LBPEGEN | CEC_CFGR_BRDNOGEN | CEC_CFGR_BRESTP ),
                                    cfgrValue );
    }
    else
    {
        /* Unknown bit set, nothing is written */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)errorHandling;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Requests the transmission of a CEC message (header + opcode + operands).
 *
 * The request only starts the transmission: \ref Cec_Task services the following
 * bytes and \ref cec_State_t.TxCallback (set by \ref Cec_Init) reports the result.
 *
 * \param message [in]: Message to send, never \ref CEC_NULL_PTR
 * \return \ref CEC_REQUEST_OK once the first byte (header) was written, \ref
 *         CEC_REQUEST_ERROR for an invalid message, when the module is not
 *         initialized or when a transmission is already running
 */
cec_RequestState_t Cec_Set_TxMessage( const cec_Message_t * const message )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( ( CEC_NULL_PTR          != message               ) &&
        ( CEC_OPERAND_CNT_MAX   >= message->OperandCnt   ) &&
        ( CEC_ADDRESS_BROADCAST >= message->Initiator    ) &&
        ( CEC_ADDRESS_BROADCAST >= message->Destination  ) &&
        ( CEC_FUNCTION_ACTIVE   == cec_State.Initialized ) &&
        ( CEC_TX_STATE_IDLE     == cec_State.TxState     )    )
    {
        const uint8_t headerByte = (uint8_t)( ( (uint32_t)message->Initiator << CEC_HEADER_INITIATOR_SHIFT ) |
                                              ( (uint32_t)message->Destination & CEC_HEADER_DESTINATION_MASK ) );

        cec_State.TxMessage = *message;
        cec_State.TxByteCnt = 0u;
        cec_State.TxState   = CEC_TX_STATE_BUSY;

        Cec_Reg_Set_TxByte( headerByte );
        Cec_Reg_Set_TxStart( CEC_FLAG_INACTIVE );
        cec_State.TxByteCnt = CEC_BYTE_IDX_OPCODE;

        retState = CEC_REQUEST_OK;
    }
    else
    {
        /* Invalid message, module not initialized, or a transmission already runs */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)message;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Aborts the current transmission request (CEC_CR.CECEN toggled off and back
 *        on; CEC_CFGR / CEC_IER are not cleared by this, RM0433).
 *
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR otherwise
 */
cec_RequestState_t Cec_Set_TxAbort( void )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( CEC_FUNCTION_ACTIVE == cec_State.Initialized )
    {
        cec_RequestState_t disState = Cec_Reg_Set_Disable();
        cec_RequestState_t enState  = Cec_Reg_Set_Enable();

        if( ( CEC_REQUEST_OK == disState ) &&
            ( CEC_REQUEST_OK == enState  )    )
        {
            retState = CEC_REQUEST_OK;
        }
        else
        {
            retState = CEC_REQUEST_ERROR;
        }

        cec_State.TxState   = CEC_TX_STATE_IDLE;
        cec_State.TxByteCnt = 0u;
    }
    else
    {
        /* Module not initialized, no action required */
        retState = CEC_REQUEST_ERROR;
    }
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Returns the state of the current / last transmission request.
 *
 * \param txState [out]: Current state
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR for \ref CEC_NULL_PTR
 *         or when the module is not initialized
 */
cec_RequestState_t Cec_Get_TxState( cec_TxState_t * const txState )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( ( CEC_NULL_PTR        != txState               ) &&
        ( CEC_FUNCTION_ACTIVE == cec_State.Initialized )    )
    {
        *txState = cec_State.TxState;
        retState = CEC_REQUEST_OK;
    }
    else
    {
        /* Invalid output pointer or module not initialized */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)txState;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Reads the last fully received message and clears the pending flag.
 *
 * \note Deliberate exception to the module's general "getters have no side effects"
 *       principle (AGENT_RULES.md Section 5): a received CEC message is a one-deep
 *       queue, not a live register value, so reading it has the same one-shot
 *       "consume" semantics as reading a UART receive FIFO - a second read without a
 *       new message in between is expected to, and does, return
 *       \ref CEC_REQUEST_ERROR instead of the same message again. The master README
 *       already documents this ("the module stores one received message until it is
 *       read"), this note only makes the exception to the getter rule explicit.
 *
 * \param message [out]: Received message
 * \return \ref CEC_REQUEST_OK if a message was waiting, \ref CEC_REQUEST_ERROR for
 *         \ref CEC_NULL_PTR, when the module is not initialized, or when no message
 *         is waiting
 */
cec_RequestState_t Cec_Get_RxMessage( cec_Message_t * const message )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( ( CEC_NULL_PTR        != message                    ) &&
        ( CEC_FUNCTION_ACTIVE == cec_State.Initialized      ) &&
        ( CEC_FLAG_ACTIVE     == cec_State.RxMessagePending )    )
    {
        *message                   = cec_State.RxMessage;
        cec_State.RxMessagePending = CEC_FLAG_INACTIVE;
        retState                   = CEC_REQUEST_OK;
    }
    else
    {
        /* Invalid output pointer, module not initialized, or no message is waiting */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)message;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Sets the CEC interrupt priority (applied immediately, independent of
 *        \ref Cec_Init).
 *
 * \param irqPriority [in]: Requested priority (0 - highest)
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR otherwise
 */
cec_RequestState_t Cec_Set_IrqPriority( cec_IrqPrio_t irqPriority )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    const nvic_RequestState_t  nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_CEC, irqPriority );

    if( NVIC_REQUEST_OK == nvicState )
    {
        cec_State.IrqPriority = irqPriority;
        retState              = CEC_REQUEST_OK;
    }
    else
    {
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)irqPriority;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Returns the CEC interrupt priority applied by \ref Cec_Init or \ref
 *        Cec_Set_IrqPriority.
 *
 * \param irqPriority [out]: Current priority
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR for \ref CEC_NULL_PTR
 *         or when the module is not initialized
 */
cec_RequestState_t Cec_Get_IrqPriority( cec_IrqPrio_t * const irqPriority )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    if( ( CEC_NULL_PTR        != irqPriority           ) &&
        ( CEC_FUNCTION_ACTIVE == cec_State.Initialized )    )
    {
        *irqPriority = cec_State.IrqPriority;
        retState     = CEC_REQUEST_OK;
    }
    else
    {
        /* Invalid output pointer or module not initialized, no action required */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)irqPriority;
#endif /* CEC */

    return ( retState );
}


/**
 * \brief Configures the GPIO pin used as the CEC line (open-drain alternate
 *        function, the bus is pulled up externally per the HDMI-CEC specification).
 *
 * \param linePin [in]: Pin item, never \ref CEC_LINE_PIN_UNUSED
 * \return \ref CEC_REQUEST_OK on success, \ref CEC_REQUEST_ERROR otherwise
 */
cec_RequestState_t Cec_InitGpio( cec_LinePin_t linePin )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

#if defined(CEC)
    const cec_LinePinInfo_t *pinInfo     = CEC_NULL_PTR;
    cec_RequestState_t       lookupState = CEC_REQUEST_ERROR;

    if( CEC_LINE_PIN_UNUSED != linePin )
    {
        lookupState = Cec_Reg_Get_LinePinInfo( linePin, &pinInfo );
    }
    else
    {
        /* Unused pin item, lookupState stays CEC_REQUEST_ERROR */
    }

    if( ( CEC_LINE_PIN_UNUSED != linePin     ) &&
        ( CEC_REQUEST_OK      == lookupState )    )
    {
        gpio_Config_t       gpioConfig;
        gpio_RequestState_t gpioState;

        gpioConfig.PortId         = pinInfo->GpioPort;
        gpioConfig.PinId          = pinInfo->GpioPin;
        gpioConfig.PinMode        = GPIO_PIN_MODE_ALTERNATE;
        gpioConfig.PinPull        = GPIO_PIN_PULL_NONE;
        gpioConfig.PinSpeed       = GPIO_PIN_SPEED_LOW;
        gpioConfig.PinOutType     = GPIO_PIN_OUTPUT_OPENDRAIN;
        gpioConfig.PinAltFunction = pinInfo->AltFunc;
        gpioConfig.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;
        gpioState                = Gpio_Init( &gpioConfig );

        if( GPIO_REQUEST_OK == gpioState )
        {
            retState = CEC_REQUEST_OK;
        }
        else
        {
            /* Gpio rejected the configuration, nothing else changed */
            retState = CEC_REQUEST_ERROR;
        }
    }
    else
    {
        /* Unused pin item or unknown pin item, nothing is configured */
        retState = CEC_REQUEST_ERROR;
    }
#else
    (void)linePin;
#endif /* CEC */

    return ( retState );
}

/* =========================== LOCAL FUNCTIONS ============================== */

#if defined(CEC)

/**
 * \brief Checks every field of a \ref Cec_Init configuration before a register is
 *        written.
 */
static cec_RequestState_t Cec_Check_Config( const cec_Config_t * const cecConfig )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

    if( CEC_NULL_PTR != cecConfig )
    {
        const uint32_t unknownErrorBits = ( (uint32_t)cecConfig->ErrorHandling &
                                            ~CEC_ERROR_HANDLING_MASK_ALL );

        if( ( CEC_CLK_SRC_CNT          >  cecConfig->ClkSrc         ) &&
            ( CEC_OWN_ADDRESS_MASK_MAX >= cecConfig->OwnAddress     ) &&
            ( CEC_SFT_CNT              >  cecConfig->SignalFreeTime ) &&
            ( CEC_REG_BITS_CLEAR_RAW   == unknownErrorBits          )    )
        {
            retState = CEC_REQUEST_OK;
        }
        else
        {
            retState = CEC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = CEC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Maps a \ref cec_ClkSource_t item to the matching \ref rcc_PeriphId_t item
 *        (the Rcc enumeration already combines the peripheral clock enable with the
 *        kernel clock source selection for CEC, see Rcc_Types.h).
 */
static cec_RequestState_t Cec_Select_ClkPeriph( cec_ClkSource_t clkSrc, rcc_PeriphId_t * const periphId )
{
    cec_RequestState_t retState = CEC_REQUEST_OK;

    if( CEC_CLK_SRC_LSE == clkSrc )
    {
        *periphId = RCC_PERIPH_CEC_LSE;
    }
    else if( CEC_CLK_SRC_CSI_DIV == clkSrc )
    {
        *periphId = RCC_PERIPH_CEC_CSI_DIV122;
    }
    else if( CEC_CLK_SRC_LSI == clkSrc )
    {
        *periphId = RCC_PERIPH_CEC_LSI;
    }
    else
    {
        /* Not a valid item, caller already checked this with Cec_Check_Config */
        retState = CEC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Enables the kernel clock of the requested source through Rcc.
 */
static cec_RequestState_t Cec_Set_ClockActive( cec_ClkSource_t clkSrc )
{
    cec_RequestState_t retState  = CEC_REQUEST_ERROR;
    rcc_PeriphId_t      periphId = RCC_PERIPH_CEC_LSE;

    retState = Cec_Select_ClkPeriph( clkSrc, &periphId );

    if( CEC_REQUEST_OK == retState )
    {
        const rcc_RequestState_t rccState = Rcc_Set_PeriphActive( periphId );

        if( RCC_REQUEST_OK == rccState )
        {
            retState = CEC_REQUEST_OK;
        }
        else
        {
            retState = CEC_REQUEST_ERROR;
        }
    }
    else
    {
        /* Already failed above, Rcc is not touched */
    }

    return ( retState );
}


/**
 * \brief Disables the peripheral, modifies a field of CEC_CFGR (read-modify-write;
 *        CEC_CFGR is not cleared by CECEN = 0, RM0433) and re-enables it.
 */
static cec_RequestState_t Cec_Modify_Cfgr( uint32_t cfgrMask, uint32_t cfgrValue )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

    if( CEC_FUNCTION_ACTIVE == cec_State.Initialized )
    {
        const uint32_t      curValue = Cec_Get_RegVal( CEC_REG_CFGR, CEC_REG_FULL_MASK_RAW );
        const uint32_t      newValue = ( curValue & ~cfgrMask ) | ( cfgrValue & cfgrMask );
        cec_RequestState_t disState = Cec_Reg_Set_Disable();
        cec_RequestState_t cfgState = CEC_REQUEST_ERROR;
        cec_RequestState_t enState  = CEC_REQUEST_ERROR;

        if( CEC_REQUEST_OK == disState )
        {
            cfgState = Cec_Reg_Set_Config( newValue, CEC_REG_BITS_CLEAR_RAW );
        }
        else
        {
            cfgState = CEC_REQUEST_ERROR;
        }

        if( CEC_REQUEST_OK == cfgState )
        {
            enState = Cec_Reg_Set_Enable();
        }
        else
        {
            /* Already failed above, the peripheral stays disabled */
        }

        if( CEC_REQUEST_OK == enState )
        {
            retState = CEC_REQUEST_OK;
        }
        else
        {
            retState = CEC_REQUEST_ERROR;
        }
    }
    else
    {
        /* Module not initialized, no action required */
        retState = CEC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Services a pending Tx-byte-request / end-of-transmission / transmission
 *        error flag (CEC_ISR.TXBR / TXEND / TXUDR / TXERR / TXACKE / ARBLST).
 */
static void Cec_Poll_Tx( uint32_t isrFlags )
{
    if( ( CEC_TX_STATE_BUSY == cec_State.TxState           ) &&
        ( 0u                != ( isrFlags & CEC_ISR_TXBR ) )    )
    {
        const uint8_t totalBytes = (uint8_t)( CEC_MESSAGE_HEADER_BYTES + cec_State.TxMessage.OperandCnt );
        const uint8_t byteIdx    = cec_State.TxByteCnt;

        if( byteIdx < totalBytes )
        {
            uint8_t          nextByte = 0u;
            cec_FlagState_t  lastByte = CEC_FLAG_INACTIVE;

            if( CEC_BYTE_IDX_OPCODE == byteIdx )
            {
                nextByte = cec_State.TxMessage.Opcode;
            }
            else
            {
                nextByte = cec_State.TxMessage.Operands[ byteIdx - CEC_MESSAGE_HEADER_BYTES ];
            }

            if( ( byteIdx + 1u ) == totalBytes )
            {
                lastByte = CEC_FLAG_ACTIVE;
            }
            else
            {
                lastByte = CEC_FLAG_INACTIVE;
            }

            if( CEC_FLAG_ACTIVE == lastByte )
            {
                Cec_Reg_Set_TxEom();
            }
            else
            {
                /* Not the last byte, TXEOM stays cleared */
            }

            Cec_Reg_Set_TxByte( nextByte );
            cec_State.TxByteCnt = (uint8_t)( byteIdx + 1u );
        }
        else
        {
            /* No more bytes to send, the hardware will report TXEND */
        }

        Cec_Reg_Clear_IsrFlags( CEC_ISR_TXBR );
    }
    else
    {
        /* No Tx-byte-request pending */
    }

    if( 0u != ( isrFlags & CEC_ISR_TXEND ) )
    {
        cec_State.TxState = CEC_TX_STATE_IDLE;
        Cec_Reg_Clear_IsrFlags( CEC_ISR_TXEND );

        if( CEC_NULL_PTR != cec_State.TxCallback )
        {
            cec_State.TxCallback( CEC_TX_OK );
        }
        else
        {
            /* No callback registered */
        }
    }
    else
    {
        /* No end of transmission pending */
    }

    if( 0u != ( isrFlags & ( CEC_ISR_TXACKE | CEC_ISR_TXERR | CEC_ISR_TXUDR | CEC_ISR_ARBLST ) ) )
    {
        cec_TxResult_t txResult = CEC_TX_ERROR;

        if( 0u != ( isrFlags & CEC_ISR_ARBLST ) )
        {
            txResult = CEC_TX_ARBITRATION_LOST;
        }
        else if( 0u != ( isrFlags & CEC_ISR_TXACKE ) )
        {
            txResult = CEC_TX_NOT_ACKNOWLEDGED;
        }
        else if( 0u != ( isrFlags & CEC_ISR_TXUDR ) )
        {
            txResult = CEC_TX_UNDERRUN;
        }
        else
        {
            txResult = CEC_TX_ERROR;
        }

        if( 0u == ( isrFlags & CEC_ISR_ARBLST ) )
        {
            /* Arbitration lost keeps TXSOM pending for a retry (RM0433), every
               other cause already cleared TXSOM/TXEOM in hardware */
            cec_State.TxState = CEC_TX_STATE_IDLE;
        }
        else
        {
            /* Transmission retried by hardware, state stays busy */
        }

        Cec_Reg_Clear_IsrFlags( isrFlags & ( CEC_ISR_TXACKE | CEC_ISR_TXERR | CEC_ISR_TXUDR | CEC_ISR_ARBLST ) );

        if( CEC_NULL_PTR != cec_State.TxCallback )
        {
            cec_State.TxCallback( txResult );
        }
        else
        {
            /* No callback registered */
        }
    }
    else
    {
        /* No transmission failure pending */
    }
}


/**
 * \brief Services a pending Rx-byte-received / end-of-reception flag (CEC_ISR.RXBR /
 *        RXEND).
 */
static void Cec_Poll_Rx( uint32_t isrFlags )
{
    if( 0u != ( isrFlags & CEC_ISR_RXBR ) )
    {
        const uint8_t byteValue = Cec_Reg_Get_RxByte();
        const uint8_t byteIdx   = cec_State.RxByteCnt;

        if( CEC_BYTE_IDX_HEADER == byteIdx )
        {
            cec_State.RxMessage.Initiator   = (uint8_t)( byteValue >> CEC_HEADER_INITIATOR_SHIFT );
            cec_State.RxMessage.Destination = (uint8_t)( byteValue & CEC_HEADER_DESTINATION_MASK );
        }
        else if( CEC_BYTE_IDX_OPCODE == byteIdx )
        {
            cec_State.RxMessage.Opcode = byteValue;
        }
        else if( ( CEC_MESSAGE_HEADER_BYTES + CEC_OPERAND_CNT_MAX ) > byteIdx )
        {
            cec_State.RxMessage.Operands[ byteIdx - CEC_MESSAGE_HEADER_BYTES ] = byteValue;
        }
        else
        {
            /* Message longer than the operand buffer, extra bytes are discarded */
        }

        if( ( CEC_MESSAGE_HEADER_BYTES + CEC_OPERAND_CNT_MAX ) > byteIdx )
        {
            cec_State.RxByteCnt = (uint8_t)( byteIdx + 1u );
        }
        else
        {
            /* Byte count already saturated at the operand buffer limit */
        }

        Cec_Reg_Clear_IsrFlags( CEC_ISR_RXBR );
    }
    else
    {
        /* No Rx-byte-received pending */
    }

    if( 0u != ( isrFlags & CEC_ISR_RXEND ) )
    {
        const uint8_t              byteCnt     = cec_State.RxByteCnt;
        const cec_LogicalAddress_t destination = cec_State.RxMessage.Destination;
        const uint32_t             ownAddress  = Cec_Get_RegVal( CEC_REG_CFGR, CEC_CFGR_OAR ) >> CEC_CFGR_OAR_Pos;
        uint32_t                   ownMatch    = 0u;

        if( CEC_ADDRESS_BROADCAST > destination )
        {
            ownMatch = ( ownAddress & (uint32_t)CEC_ADDRESS_MASK( destination ) );
        }
        else
        {
            /* Broadcast destination, not in the own address mask */
        }

        cec_State.RxByteCnt = 0u;

        Cec_Reg_Clear_IsrFlags( CEC_ISR_RXEND );

        /* Device errata "Missed CEC messages in normal receiving mode": the controller runs in the listen mode,
         * a message to another single listener is discarded unless the listen mode is requested */
        if( ( CEC_FUNCTION_ACTIVE   != cec_State.ListenMode ) &&
            ( CEC_ADDRESS_BROADCAST != destination          ) &&
            ( 0u                    == ownMatch             )    )
        {
            /* Message to another single listener, discarded */
        }
        else
        {
            if( CEC_MESSAGE_HEADER_BYTES > byteCnt )
            {
                cec_State.RxMessage.OperandCnt = 0u;
            }
            else
            {
                cec_State.RxMessage.OperandCnt = (uint8_t)( byteCnt - CEC_MESSAGE_HEADER_BYTES );
            }

            cec_State.RxMessagePending = CEC_FLAG_ACTIVE;

            if( CEC_NULL_PTR != cec_State.RxCallback )
            {
                cec_State.RxCallback();
            }
            else
            {
                /* No callback registered */
            }
        }
    }
    else
    {
        /* No end of reception pending */
    }
}


/**
 * \brief Services the pending receive error flags (CEC_ISR.RXOVR / BRE / SBPE / LBPE /
 *        RXACKE). Every one of them aborts the on-going reception (RM0433).
 */
static void Cec_Poll_Errors( uint32_t isrFlags )
{
    const uint32_t errorBits = isrFlags & ( CEC_ISR_RXOVR | CEC_ISR_BRE | CEC_ISR_SBPE |
                                            CEC_ISR_LBPE | CEC_ISR_RXACKE );

    if( 0u != errorBits )
    {
        cec_RxError_t errorMask = CEC_RX_ERROR_NONE;

        if( 0u != ( errorBits & CEC_ISR_RXOVR ) )
        {
            errorMask = (cec_RxError_t)( (uint32_t)errorMask | (uint32_t)CEC_RX_ERROR_OVERRUN );
        }
        else
        {
            /* Not pending */
        }

        if( 0u != ( errorBits & CEC_ISR_BRE ) )
        {
            errorMask = (cec_RxError_t)( (uint32_t)errorMask | (uint32_t)CEC_RX_ERROR_BIT_RISING );
        }
        else
        {
            /* Not pending */
        }

        if( 0u != ( errorBits & CEC_ISR_SBPE ) )
        {
            errorMask = (cec_RxError_t)( (uint32_t)errorMask | (uint32_t)CEC_RX_ERROR_SHORT_PERIOD );
        }
        else
        {
            /* Not pending */
        }

        if( 0u != ( errorBits & CEC_ISR_LBPE ) )
        {
            errorMask = (cec_RxError_t)( (uint32_t)errorMask | (uint32_t)CEC_RX_ERROR_LONG_PERIOD );
        }
        else
        {
            /* Not pending */
        }

        if( 0u != ( errorBits & CEC_ISR_RXACKE ) )
        {
            errorMask = (cec_RxError_t)( (uint32_t)errorMask | (uint32_t)CEC_RX_ERROR_MISSING_ACK );
        }
        else
        {
            /* Not pending */
        }

        cec_State.RxByteCnt = 0u;
        Cec_Reg_Clear_IsrFlags( errorBits );

        if( CEC_NULL_PTR != cec_State.ErrorCallback )
        {
            cec_State.ErrorCallback( errorMask );
        }
        else
        {
            /* No callback registered */
        }
    }
    else
    {
        /* No receive error pending */
    }
}

#endif /* CEC */

/* =========================== INTERRUPT HANDLERS =========================== */

/* ================================ TASKS =================================== */
