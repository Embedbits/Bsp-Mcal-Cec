/**
 * \author Mr.Nobody
 * \file Cec.h
 * \ingroup Cec
 * \brief Cec module private header file.
 *
 * Holds the module state and the prototypes shared between Cec.c and Cec_Reg.c. Not
 * included by any other module.
 *
 */

#ifndef CEC_CEC_H
#define CEC_CEC_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== INCLUDES ================================== */
#include "Cec_Types.h"                       /* Module types definition        */
/* ============================== TYPEDEFS ================================== */

/** \brief Module runtime state, kept private to the module. */
typedef struct
{
    cec_FunctionState_t  Initialized;      /**< CEC_FUNCTION_ACTIVE once \ref Cec_Init succeeded           */
    cec_FunctionState_t  WakeUpFromStop;   /**< EXTI wake-up line applied by \ref Cec_Init                 */
    cec_FunctionState_t  ListenMode;       /**< Listen mode requested by the application (the controller
                                                always runs in the listen mode, device errata)              */
    cec_TxCallback_t    *TxCallback;       /**< \ref CEC_NULL_PTR if none                                  */
    cec_RxCallback_t    *RxCallback;       /**< \ref CEC_NULL_PTR if none                                  */
    cec_ErrorCallback_t *ErrorCallback;    /**< \ref CEC_NULL_PTR if none                                  */
    cec_Message_t        RxMessage;        /**< Last fully received message, see \ref RxMessagePending     */
    cec_FlagState_t      RxMessagePending; /**< \ref CEC_FLAG_ACTIVE until \ref Cec_Get_RxMessage reads it */
    cec_ByteCnt_t        RxByteCnt;        /**< Bytes stored in \ref RxMessage so far (ISR state)          */
    cec_TxState_t        TxState;          /**< State of the current / last transmission                   */
    cec_Message_t        TxMessage;        /**< Message being transmitted (ISR state)                      */
    cec_ByteCnt_t        TxByteCnt;        /**< Bytes of \ref TxMessage already pushed (ISR state)         */
    cec_IrqPrio_t        IrqPriority;      /**< CEC interrupt priority applied by \ref Cec_Init            */
}   cec_State_t;

/* ========================== SYMBOLIC CONSTANTS ============================ */

/* ========================== EXPORTED MACROS ================================ */

/* ========================== EXPORTED VARIABLES ============================= */

/* ========================= EXPORTED FUNCTIONS =============================== */

#ifdef __cplusplus
}
#endif

#endif /* CEC_CEC_H */
