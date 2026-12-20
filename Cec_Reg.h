/**
 * \author Mr.Nobody
 * \file Cec_Reg.h
 * \ingroup Cec
 * \brief Cec module Reg component header file.
 *
 * This component contains functionality for register operations. It is private
 * to the module (the register access is not shared with other modules).
 *
 */

#ifndef CEC_REG_CEC_REG_H
#define CEC_REG_CEC_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Cec_Types.h"                      /* Module types definition        */
#include "Gpio_Types.h"                     /* GPIO port / pin / AF types     */
/* ============================= TYPEDEFS =================================== */

/** \brief One row of the CEC line pin lookup table (STM32CubeMX database, see
 *  Cec_Types.h file header). */
typedef struct
{
    cec_LinePin_t      PinItem;
    gpio_PortId_t      GpioPort;
    gpio_PinId_t       GpioPin;
    gpio_AltFunction_t AltFunc;
}   cec_LinePinInfo_t;

/** \brief List of CEC registers */
typedef enum
{
    CEC_REG_CR = 0u, /**< CEC control register              */
    CEC_REG_CFGR,    /**< CEC configuration register        */
    CEC_REG_TXDR,    /**< CEC Tx data register              */
    CEC_REG_RXDR,    /**< CEC Rx data register              */
    CEC_REG_ISR,     /**< CEC interrupt and status register */
    CEC_REG_IER,     /**< CEC interrupt enable register     */
    CEC_REG_CNT      /**< Count of available CEC registers  */
}   cec_RegId_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */

void                        Cec_Set_RegBit              ( cec_RegId_t regId, uint32_t bitMask );
void                        Cec_Reset_RegBit            ( cec_RegId_t regId, uint32_t bitMask );
uint32_t                    Cec_Get_RegBit              ( cec_RegId_t regId, uint32_t bitMask );

void                        Cec_Set_RegVal              ( cec_RegId_t regId, uint32_t regMask, uint32_t regValue );
uint32_t                    Cec_Get_RegVal              ( cec_RegId_t regId, uint32_t regMask );

/* ----------------------------- Register protocol -------------------------- */

cec_RequestState_t          Cec_Reg_Set_Disable         ( void );
cec_RequestState_t          Cec_Reg_Set_Config          ( uint32_t cfgrValue, uint32_t ierValue );
cec_RequestState_t          Cec_Reg_Set_Enable          ( void );

void                        Cec_Reg_Set_TxByte          ( uint8_t txByte );
uint8_t                     Cec_Reg_Get_RxByte          ( void );

void                        Cec_Reg_Set_TxStart         ( cec_FlagState_t withEom );
void                        Cec_Reg_Set_TxEom           ( void );

uint32_t                    Cec_Reg_Get_IsrFlags        ( void );
void                        Cec_Reg_Clear_IsrFlags      ( uint32_t flagMask );

cec_FunctionState_t         Cec_Reg_Get_EnableState     ( void );

/* ------------------------------- Pin lookup -------------------------------- */

cec_RequestState_t          Cec_Reg_Get_LinePinInfo     ( cec_LinePin_t pinItem,
                                                          const cec_LinePinInfo_t * * const info );

#ifdef __cplusplus
}
#endif

#endif /* CEC_REG_CEC_REG_H */
