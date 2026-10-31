/**
 * \author Mr.Nobody
 * \file Cec_Port.h
 * \ingroup Cec
 * \brief Cec module public interface.
 *
 * Public functions of the module, identical for all supported families (see README.md).
 *
 */

#ifndef CEC_CEC_PORT_H
#define CEC_CEC_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== INCLUDES ================================== */
#include "Cec_Types.h"                       /* Module types definition        */
/* ========================= EXPORTED FUNCTIONS ============================= */

/* --------------------------- Module management ---------------------------- */

cec_ModuleVersion_t  Cec_Get_ModuleVersion     ( void );

cec_RequestState_t   Cec_Init                  ( const cec_Config_t * const cecConfig );
cec_RequestState_t   Cec_Deinit                ( void );
void                 Cec_Task                  ( void );
cec_RequestState_t   Cec_Get_DefaultConfig     ( cec_Config_t * const cecConfig );

/* ------------------------------- Settings ---------------------------------- */

cec_RequestState_t   Cec_Set_OwnAddress        ( cec_AddressMask_t addressMask );
cec_RequestState_t   Cec_Get_OwnAddress        ( cec_AddressMask_t * const addressMask );
cec_RequestState_t   Cec_Set_SignalFreeTime    ( cec_SignalFreeTime_t signalFreeTime );
cec_RequestState_t   Cec_Get_SignalFreeTime    ( cec_SignalFreeTime_t * const signalFreeTime );
cec_RequestState_t   Cec_Set_ListenMode        ( cec_FunctionState_t listenMode );
cec_RequestState_t   Cec_Set_Tolerance         ( cec_Tolerance_t tolerance );
cec_RequestState_t   Cec_Set_ErrorHandling     ( cec_ErrorHandling_t errorHandling );

/* ------------------------------- Messages ----------------------------------- */

cec_RequestState_t   Cec_Set_TxMessage         ( const cec_Message_t * const message );
cec_RequestState_t   Cec_Set_TxAbort           ( void );
cec_RequestState_t   Cec_Get_TxState           ( cec_TxState_t * const txState );
cec_RequestState_t   Cec_Get_RxMessage         ( cec_Message_t * const message );

/* ------------------------------- Interrupts --------------------------------- */

cec_RequestState_t   Cec_Set_IrqPriority       ( cec_IrqPrio_t irqPriority );
cec_RequestState_t   Cec_Get_IrqPriority       ( cec_IrqPrio_t * const irqPriority );

/* ---------------------------------- Pins ------------------------------------ */

cec_RequestState_t   Cec_InitGpio              ( cec_LinePin_t linePin );

#ifdef __cplusplus
}
#endif

#endif /* CEC_CEC_PORT_H */
