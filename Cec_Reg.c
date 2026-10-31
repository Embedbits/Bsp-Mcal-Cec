/**
 * \author Mr.Nobody
 * \file Cec_Reg.c
 * \ingroup Cec
 * \brief Cec module Reg component functionality.
 *
 * Register access of the module: generic accessors (bounds checked register ID)
 * and the register protocol of the HDMI-CEC controller. The registers are written
 * only here, the masks come from the CMSIS device header.
 *
 * Properties of the registers, which the protocol respects (RM0481 chapter 65,
 * "HDMI-CEC controller (CEC)"):
 * - CEC_CR.CECEN is set and cleared by software; CECEN = 0 clears all other bits of
 *   CEC_CR and aborts any on-going reception or transmission.
 * - CEC_CFGR and CEC_IER are "mandatory to write only when CECEN = 0" (RM0481 65.7.2
 *   and 65.7.6), so the configuration is applied with the peripheral disabled and
 *   CECEN is set last by \ref Cec_Reg_Set_Enable.
 * - CEC_ISR flags are rc_w1 (cleared by writing 1, writing 0 has no effect); the unit
 *   tests model this with a RegMem write callback (see the module README).
 * - CEC_TXDR is write-only, CEC_RXDR is read-only (no read-back possible for either).
 *
 */
/* ============================== INCLUDES ================================== */
#include "Cec_Reg.h"                        /* Self include                   */
#include "Cec_Types.h"                      /* Module types definitions       */
#include "Stm32.h"                          /* CEC registers definition       */
/* ============================== TYPEDEFS ================================== */

#if defined(CEC)

/** \brief Structure type used to store physical address of CEC registers.
 * This array is used to reduce size of configuration array. With this style
 * the registers are referenced through enumeration.
 *
 */
typedef struct
{
    cec_RegId_t         RegId;   /**< Peripheral register ID      */
    volatile uint32_t * RegAddr; /**< Peripheral register address */
}   cec_RegList_t;

/* ======================== FORWARD DECLARATIONS ============================ */

static cec_RequestState_t  Cec_Reg_Wait_RegVal   ( cec_RegId_t regId, uint32_t regMask, uint32_t regValue );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** \brief Count of read-back iterations of a written register value */
#define CEC_REG_READBACK_TIMEOUT_RAW   ( 0x1000u )

/** \brief Register value without any bit set (masked register value of an inactive bit field) */
#define CEC_REG_BITS_CLEAR             ( 0u )

/** \brief Mask covering every bit of a 32-bit register (CEC_CFGR, CEC_IER full write) */
#define CEC_REG_FULL_MASK              ( 0xFFFFFFFFu )

/** \brief Mask covering the one data byte of CEC_TXDR / CEC_RXDR */
#define CEC_REG_BYTE_MASK              ( 0xFFu )

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/** \brief CEC registers configuration structure
 *
 * This structure is used to store addresses of CEC registers.
 * It is used to reduce code size while referring to CEC registers.
 */
static const cec_RegList_t             cec_RegList[] =
{
    { .RegId = CEC_REG_CR   , .RegAddr = &(CEC->CR  ) }, /**< CEC control register             */
    { .RegId = CEC_REG_CFGR , .RegAddr = &(CEC->CFGR) }, /**< CEC configuration register       */
    { .RegId = CEC_REG_TXDR , .RegAddr = &(CEC->TXDR) }, /**< CEC Tx data register              */
    { .RegId = CEC_REG_RXDR , .RegAddr = &(CEC->RXDR) }, /**< CEC Rx data register              */
    { .RegId = CEC_REG_ISR  , .RegAddr = &(CEC->ISR ) }, /**< CEC interrupt and status register */
    { .RegId = CEC_REG_IER  , .RegAddr = &(CEC->IER ) }, /**< CEC interrupt enable register     */
};

_Static_assert( (sizeof(cec_RegList) / sizeof(cec_RegList_t)) == CEC_REG_CNT,
                "Cec_Reg: cec_RegList has incorrect size." );

/** \brief CEC line pin lookup table (STM32CubeMX database, see Cec_Types.h file header). */
static const cec_LinePinInfo_t cec_LinePinList[] =
{
#if defined(STM32H523xx) || \
    defined(STM32H533xx) || \
    defined(STM32H543xx) || \
    defined(STM32H553xx) || \
    defined(STM32H562xx) || \
    defined(STM32H563xx) || \
    defined(STM32H573xx) || \
    defined(STM32H5E4xx) || \
    defined(STM32H5E5xx) || \
    defined(STM32H5F4xx) || \
    defined(STM32H5F5xx)
    { CEC_LINE_PIN_PA15, GPIO_PORT_A, GPIO_PIN_ID_15, GPIO_ALT_FUNC_4 },
    { CEC_LINE_PIN_PB6 , GPIO_PORT_B, GPIO_PIN_ID_6 , GPIO_ALT_FUNC_5 },
#endif
#if defined(STM32H5E4xx) || \
    defined(STM32H5E5xx) || \
    defined(STM32H5F4xx) || \
    defined(STM32H5F5xx)
    { CEC_LINE_PIN_PD9 , GPIO_PORT_D, GPIO_PIN_ID_9 , GPIO_ALT_FUNC_5 },
#endif
};

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Sets the register bit with given mask.
 *
 * \param regId   [in]: CEC register ID
 * \param bitMask [in]: Mask to apply to the register
 */
void Cec_Set_RegBit( cec_RegId_t regId, uint32_t bitMask )
{
    if( CEC_REG_CNT > regId )
    {
        *cec_RegList[regId].RegAddr |= bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Resets the register bit with given mask.
 *
 * \param regId   [in]: CEC register ID
 * \param bitMask [in]: Mask to apply to the register
 */
void Cec_Reset_RegBit( cec_RegId_t regId, uint32_t bitMask )
{
    if( CEC_REG_CNT > regId )
    {
        *cec_RegList[regId].RegAddr &= ~bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register bit value with given mask.
 *
 * \param regId   [in]: CEC register ID
 * \param bitMask [in]: Mask to apply to the register
 * \return Register bit value with applied mask, no bit set for invalid register ID
 */
uint32_t Cec_Get_RegBit( cec_RegId_t regId, uint32_t bitMask )
{
    uint32_t retValue = CEC_REG_BITS_CLEAR;

    if( CEC_REG_CNT > regId )
    {
        retValue = ( *cec_RegList[regId].RegAddr & bitMask );
    }
    else
    {
        /* Invalid register ID, no bit is set */
        retValue = CEC_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Updates the register value with given mask and value.
 *
 * \param regId    [in]: CEC register ID
 * \param regMask  [in]: Mask to apply to the register
 * \param regValue [in]: Value to set in the register
 */
void Cec_Set_RegVal( cec_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    if( CEC_REG_CNT > regId )
    {
        /* Set the register value with mask */
        *cec_RegList[regId].RegAddr = ( ( *cec_RegList[regId].RegAddr & ~regMask ) |
                                        ( regValue & regMask ) );
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register value with given mask.
 *
 * \param regId   [in]: CEC register ID.
 * \param regMask [in]: Mask to apply to the register
 * \return Register value with applied mask, no bit set for invalid register ID
 */
uint32_t Cec_Get_RegVal( cec_RegId_t regId, uint32_t regMask )
{
    uint32_t retValue = CEC_REG_BITS_CLEAR;

    if( CEC_REG_CNT > regId )
    {
        /* Get the register value with mask */
        retValue = ( *cec_RegList[regId].RegAddr & regMask );
    }
    else
    {
        /* Invalid register ID, no bit is set */
        retValue = CEC_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Clears the whole CEC_CR register (CECEN = 0 also clears TXSOM / TXEOM and aborts any
 *        on-going reception or transmission, RM0481: "CECEN = 0 disables the CEC peripheral,
 *        clears all bits of CEC_CR register") and verifies it by read-back.
 *
 * \return \ref CEC_REQUEST_OK once CEC_CR reads back 0 within the timeout, otherwise
 *         \ref CEC_REQUEST_ERROR.
 */
cec_RequestState_t Cec_Reg_Set_Disable( void )
{
    Cec_Set_RegVal( CEC_REG_CR, CEC_REG_FULL_MASK, CEC_REG_BITS_CLEAR );

    return ( Cec_Reg_Wait_RegVal( CEC_REG_CR, CEC_REG_FULL_MASK, CEC_REG_BITS_CLEAR ) );
}


/**
 * \brief Writes CEC_CFGR and CEC_IER and verifies them by read-back.
 *
 * Mandatory precondition (RM0481 65.7.2 / 65.7.6): CECEN must already be 0, the
 * caller (\ref Cec.c) always calls \ref Cec_Reg_Set_Disable first.
 *
 * \param cfgrValue [in]: Full value of CEC_CFGR (already positioned)
 * \param ierValue  [in]: Full value of CEC_IER (already positioned)
 *
 * \return \ref CEC_REQUEST_OK if both registers read back as written within the
 *         timeout, otherwise \ref CEC_REQUEST_ERROR.
 */
cec_RequestState_t Cec_Reg_Set_Config( uint32_t cfgrValue, uint32_t ierValue )
{
    cec_RequestState_t cfgrState = CEC_REQUEST_ERROR;
    cec_RequestState_t ierState  = CEC_REQUEST_ERROR;
    cec_RequestState_t retState  = CEC_REQUEST_ERROR;

    Cec_Set_RegVal( CEC_REG_CFGR, CEC_REG_FULL_MASK, cfgrValue );
    cfgrState = Cec_Reg_Wait_RegVal( CEC_REG_CFGR, CEC_REG_FULL_MASK, cfgrValue );

    Cec_Set_RegVal( CEC_REG_IER, CEC_REG_FULL_MASK, ierValue );
    ierState = Cec_Reg_Wait_RegVal( CEC_REG_IER, CEC_REG_FULL_MASK, ierValue );

    if( ( CEC_REQUEST_OK == cfgrState ) &&
        ( CEC_REQUEST_OK == ierState )     )
    {
        retState = CEC_REQUEST_OK;
    }
    else
    {
        retState = CEC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Sets CEC_CR.CECEN and verifies it by read-back.
 *
 * \return \ref CEC_REQUEST_OK once CECEN reads back 1 within the timeout, otherwise
 *         \ref CEC_REQUEST_ERROR.
 */
cec_RequestState_t Cec_Reg_Set_Enable( void )
{
    Cec_Set_RegBit( CEC_REG_CR, CEC_CR_CECEN );

    return ( Cec_Reg_Wait_RegVal( CEC_REG_CR, CEC_CR_CECEN, CEC_CR_CECEN ) );
}


/**
 * \brief Writes one byte to the write-only Tx data register.
 *
 * \param txByte [in]: Byte to transmit next
 */
void Cec_Reg_Set_TxByte( uint8_t txByte )
{
    Cec_Set_RegVal( CEC_REG_TXDR, CEC_REG_BYTE_MASK, ( uint32_t ) txByte );
}


/**
 * \brief Reads the last byte received from the read-only Rx data register.
 *
 * \return Last byte received on the CEC line
 */
uint8_t Cec_Reg_Get_RxByte( void )
{
    return ( ( uint8_t ) Cec_Get_RegVal( CEC_REG_RXDR, CEC_REG_BYTE_MASK ) );
}


/**
 * \brief Sets CEC_CR.TXSOM (and optionally TXEOM) to start a transmission.
 *
 * TXEOM must already be set before TXSOM for a one-byte message (ping, RM0481
 * "TXEOM must be set before writing transmission data to TXDR"); the caller writes
 * TXDR before calling this function either way.
 *
 * \param withEom [in]: \ref CEC_FLAG_ACTIVE also sets TXEOM (last / only byte)
 */
void Cec_Reg_Set_TxStart( cec_FlagState_t withEom )
{
    if( CEC_FLAG_ACTIVE == withEom )
    {
        Cec_Set_RegBit( CEC_REG_CR, ( CEC_CR_TXSOM | CEC_CR_TXEOM ) );
    }
    else
    {
        Cec_Set_RegBit( CEC_REG_CR, CEC_CR_TXSOM );
    }
}


/**
 * \brief Sets CEC_CR.TXEOM to mark the last byte of an on-going transmission.
 */
void Cec_Reg_Set_TxEom( void )
{
    Cec_Set_RegBit( CEC_REG_CR, CEC_CR_TXEOM );
}


/**
 * \brief Returns the full CEC_ISR (every pending flag).
 *
 * \return Current value of CEC_ISR
 */
uint32_t Cec_Reg_Get_IsrFlags( void )
{
    return ( Cec_Get_RegVal( CEC_REG_ISR, CEC_REG_FULL_MASK ) );
}


/**
 * \brief Clears the given CEC_ISR flags.
 *
 * The flags are rc_w1 (cleared by writing 1), so the mask itself is written as the
 * value (writing 0 to a bit has no effect on the hardware).
 *
 * \param flagMask [in]: Mask of the flags to clear
 */
void Cec_Reg_Clear_IsrFlags( uint32_t flagMask )
{
    Cec_Set_RegVal( CEC_REG_ISR, flagMask, flagMask );
}


/**
 * \brief Returns CEC_CR.CECEN as a module enumeration.
 *
 * \return \ref CEC_FUNCTION_ACTIVE if the peripheral is enabled, otherwise
 *         \ref CEC_FUNCTION_INACTIVE.
 */
cec_FunctionState_t Cec_Reg_Get_EnableState( void )
{
    cec_FunctionState_t retState = CEC_FUNCTION_INACTIVE;
    const uint32_t       bitValue = Cec_Get_RegBit( CEC_REG_CR, CEC_CR_CECEN );

    if( CEC_REG_BITS_CLEAR != bitValue )
    {
        retState = CEC_FUNCTION_ACTIVE;
    }
    else
    {
        retState = CEC_FUNCTION_INACTIVE;
    }

    return ( retState );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Waits until the register (bit field) reads back the required value.
 *
 * \param regId    [in]: CEC register ID
 * \param regMask  [in]: Mask of the checked bits
 * \param regValue [in]: Required value of the masked bits
 *
 * \return Returns \ref CEC_REQUEST_OK if the value was read back within the
 *         timeout. Otherwise returns \ref CEC_REQUEST_ERROR.
 */
static cec_RequestState_t Cec_Reg_Wait_RegVal( cec_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;

    for( uint32_t iterationCnt = 0u; CEC_REG_READBACK_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t actualValue = Cec_Get_RegVal( regId, regMask );

        if( ( regValue & regMask ) == actualValue )
        {
            retState = CEC_REQUEST_OK;
            break;
        }
        else
        {
            /* Register has not been updated yet */
            retState = CEC_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Looks up the GPIO port, pin and alternate function of a CEC line pin item.
 *
 * \param pinItem [in]:  Pin item, never \ref CEC_LINE_PIN_UNUSED
 * \param info    [out]: Set to the matching table row on success, untouched otherwise
 *
 * \return \ref CEC_REQUEST_OK if the pin item was found, \ref CEC_REQUEST_ERROR for
 *         \ref CEC_LINE_PIN_UNUSED, an unknown item or a \ref CEC_NULL_PTR output.
 */
cec_RequestState_t Cec_Reg_Get_LinePinInfo( cec_LinePin_t pinItem, const cec_LinePinInfo_t * * const info )
{
    cec_RequestState_t retState = CEC_REQUEST_ERROR;
    const uint32_t      rowCnt  = (uint32_t)( sizeof(cec_LinePinList) / sizeof(cec_LinePinInfo_t) );

    if( ( CEC_NULL_PTR != info ) &&
        ( CEC_LINE_PIN_UNUSED != pinItem ) )
    {
        for( uint32_t rowIdx = 0u; rowCnt > rowIdx; rowIdx++ )
        {
            if( pinItem == cec_LinePinList[rowIdx].PinItem )
            {
                *info    = &cec_LinePinList[rowIdx];
                retState = CEC_REQUEST_OK;
                break;
            }
            else
            {
                /* Not this row, keep searching */
            }
        }
    }
    else
    {
        /* Invalid pin item or output pointer, no action required */
    }

    return ( retState );
}

#endif /* CEC */

/* =========================== INTERRUPT HANDLERS =========================== */

/* ================================ TASKS =================================== */
