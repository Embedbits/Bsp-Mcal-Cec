/**
 * \author Mr.Nobody
 * \file Cec_Types.h
 * \ingroup Cec
 * \brief Cec module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through the Port file.
 *
 * The pin table (\ref cec_LinePin_t) was generated from the STM32CubeMX database
 * (STM32H503..STM32H5F5 MCU files, GPIO IP Modes XML for the AF of every pin) by a
 * small generator script modeled on the project's other pin-table generators, never
 * hand-written: PA15 (AF4) and PB6 (AF5) exist on every STM32H5 line that has the
 * CEC peripheral, PD9 (AF5) only on H5E4 / H5E5 / H5F4 / H5F5.
 *
 */

/**
 * \defgroup Cec Cec
 * \brief Cec module
 */

#ifndef CEC_CEC_TYPES_H
#define CEC_CEC_TYPES_H
/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define CEC_NULL_PTR                          ( ( void* ) 0u )

/** Maximum count of operand bytes of a CEC message (HDMI-CEC 1.4, 14 operands) */
#define CEC_OPERAND_CNT_MAX                   ( 14u )

/** Logical address used for a broadcast message (CEC_ADDRESS_MASK is not used for it) */
#define CEC_ADDRESS_BROADCAST                  ( 15u )

/** Highest logical address that can be put in the own address mask (0 .. 14) */
#define CEC_ADDRESS_ID_MAX                     ( 14u )

/** \brief Bit mask of one logical address (0 .. \ref CEC_ADDRESS_ID_MAX), OR together for
 *  \ref cec_AddressMask_t. */
#define CEC_ADDRESS_MASK( addressId )          ( ( uint16_t ) ( 1u << ( addressId ) ) )

/* ========================== EXPORTED MACROS =============================== */

/* ============================== TYPEDEFS ================================== */

/** \brief Type signaling major version of SW module */
typedef uint8_t cec_MajorVersion_t;

/** \brief Type signaling minor version of SW module */
typedef uint8_t cec_MinorVersion_t;

/** \brief Type signaling patch version of SW module */
typedef uint8_t cec_PatchVersion_t;

/** \brief Type signaling actual version of SW module */
typedef struct
{
    cec_MajorVersion_t Major; /**< Major version */
    cec_MinorVersion_t Minor; /**< Minor version */
    cec_PatchVersion_t Patch; /**< Patch version */
}   cec_ModuleVersion_t;


/** Enumeration used to signal request processing state */
typedef enum
{
    CEC_REQUEST_ERROR = 0u, /**< Processing request failed  */
    CEC_REQUEST_OK          /**< Processing request succeed */
}   cec_RequestState_t;


/** Function status enumeration */
typedef enum
{
    CEC_FUNCTION_INACTIVE = 0u, /**< Function status is inactive */
    CEC_FUNCTION_ACTIVE         /**< Function status is active   */
}   cec_FunctionState_t;


/** Flag states enumeration */
typedef enum
{
    CEC_FLAG_INACTIVE = 0u, /**< Inactive flag state */
    CEC_FLAG_ACTIVE         /**< Active flag state   */
}   cec_FlagState_t;


/** \brief Interrupt priority type definition */
typedef uint32_t cec_IrqPrio_t;


/** \brief Logical address of a CEC device (0 .. 15, \ref CEC_ADDRESS_BROADCAST addresses every device) */
typedef uint8_t cec_LogicalAddress_t;


/** \brief Opcode byte of a CEC message */
typedef uint8_t cec_Opcode_t;


/** \brief One operand byte of a CEC message */
typedef uint8_t cec_OperandByte_t;


/** \brief Count of the operand bytes of a CEC message (0 .. \ref CEC_OPERAND_CNT_MAX) */
typedef uint8_t cec_OperandCnt_t;


/** \brief Count of the message bytes already moved by the transmit / receive state machine */
typedef uint8_t cec_ByteCnt_t;


/**
 * \brief List of pins usable as the CEC line on STM32H5 (STM32CubeMX database,
 *        pins existing only on some lines are guarded by the CMSIS device line)
 */
typedef enum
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
    CEC_LINE_PIN_PA15 = 0u, /**< CEC line on PA15, AF4 */
#endif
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
    CEC_LINE_PIN_PB6,       /**< CEC line on PB6, AF5  */
#endif
#if defined(STM32H5E4xx) || \
    defined(STM32H5E5xx) || \
    defined(STM32H5F4xx) || \
    defined(STM32H5F5xx)
    CEC_LINE_PIN_PD9,       /**< CEC line on PD9, AF5  */
#endif
    CEC_LINE_PIN_UNUSED     /**< No pin assigned       */
}   cec_LinePin_t;


/** \brief Kernel clock source of the CEC controller (RCC_CECSEL, RM0481). The peripheral
 *  clock enable is applied together with the source by \ref Rcc_Set_PeriphActive. */
typedef enum
{
    CEC_CLK_SRC_LSE = 0u, /**< LSE (32.768 kHz crystal), runs in Stop mode, the accurate source */
    CEC_CLK_SRC_CSI_DIV,  /**< CSI divided by 122 (~32.786 kHz), does not run in Stop mode      */
    CEC_CLK_SRC_LSI,      /**< LSI, does not run in Stop mode, a few percent accuracy           */
    CEC_CLK_SRC_CNT       /**< Count of available clock sources                                 */
}   cec_ClkSource_t;


/** \brief Signal-free time before a transmission (CEC_CFGR.SFT, RM0481). */
typedef enum
{
    CEC_SFT_AUTO = 0u, /**< Automatic (hardware adapts to the message history of the line) */
    CEC_SFT_1_BIT,     /**< Fixed 1 nominal bit period                                     */
    CEC_SFT_2_BIT,     /**< Fixed 2 nominal bit periods                                    */
    CEC_SFT_3_BIT,     /**< Fixed 3 nominal bit periods                                    */
    CEC_SFT_4_BIT,     /**< Fixed 4 nominal bit periods                                    */
    CEC_SFT_5_BIT,     /**< Fixed 5 nominal bit periods                                    */
    CEC_SFT_6_BIT,     /**< Fixed 6 nominal bit periods                                    */
    CEC_SFT_7_BIT,     /**< Fixed 7 nominal bit periods                                    */
    CEC_SFT_CNT        /**< Count of available signal-free time settings                   */
}   cec_SignalFreeTime_t;


/** \brief Bit timing tolerance of the received bits (CEC_CFGR.RXTOL, RM0481). */
typedef enum
{
    CEC_TOLERANCE_STANDARD = 0u, /**< Standard tolerance (HDMI-CEC 1.4 compliant devices)     */
    CEC_TOLERANCE_EXTENDED       /**< Extended tolerance (devices with a less accurate clock) */
}   cec_Tolerance_t;


/** \brief Error handling configuration bits (CEC_CFGR.BREGEN / LBPEGEN / BRDNOGEN / BRESTP,
 *  RM0481). OR the needed bits together, \ref CEC_ERROR_HANDLING_NONE leaves every generation
 *  and stop option disabled. */
typedef enum
{
    CEC_ERROR_HANDLING_NONE          = 0x00u, /**< No error bit generation, no stop on error      */
    CEC_ERROR_HANDLING_BIT_RISING    = 0x01u, /**< Error bit generated on a bit rising error      */
    CEC_ERROR_HANDLING_LONG_PERIOD   = 0x02u, /**< Error bit generated on a long bit period error */
    CEC_ERROR_HANDLING_NO_BROADCAST  = 0x04u, /**< No error bit generated on a broadcast message  */
    CEC_ERROR_HANDLING_STOP_ON_ERROR = 0x08u  /**< Reception stops on a bit rising error          */
}   cec_ErrorHandling_t;


/** \brief Bit mask of the logical addresses (0 .. \ref CEC_ADDRESS_ID_MAX) accepted as the
 *  destination of a received message (CEC_CFGR.OAR, RM0481). Build with \ref CEC_ADDRESS_MASK,
 *  OR several bits together for a device with several logical addresses. The broadcast
 *  address is always accepted regardless of this mask. */
typedef uint16_t cec_AddressMask_t;


/** \brief Transmission result reported to \ref cec_TxCallback_t. */
typedef enum
{
    CEC_TX_OK = 0u,          /**< Message sent and acknowledged                      */
    CEC_TX_NOT_ACKNOWLEDGED, /**< The destination did not acknowledge the message    */
    CEC_TX_ARBITRATION_LOST, /**< Another device won the arbitration of the bus      */
    CEC_TX_UNDERRUN,         /**< The next byte was not provided by software in time */
    CEC_TX_ERROR             /**< A transmit error reported by the hardware          */
}   cec_TxResult_t;


/** \brief State of the current / last transmission request (\ref Cec_Get_TxState). */
typedef enum
{
    CEC_TX_STATE_IDLE = 0u, /**< No transmission running, a new request is accepted   */
    CEC_TX_STATE_BUSY       /**< A transmission is running, a new request is rejected */
}   cec_TxState_t;


/** \brief Mask of the receive errors reported to \ref cec_ErrorCallback_t (CEC_ISR error bits,
 *  RM0481). OR of the bits that were pending when the callback was called. */
typedef enum
{
    CEC_RX_ERROR_NONE         = 0x00u, /**< No error (not used by the callback itself) */
    CEC_RX_ERROR_OVERRUN      = 0x01u, /**< A received byte was not read in time       */
    CEC_RX_ERROR_BIT_RISING   = 0x02u, /**< Bit rising error                           */
    CEC_RX_ERROR_SHORT_PERIOD = 0x04u, /**< Short bit period error                     */
    CEC_RX_ERROR_LONG_PERIOD  = 0x08u, /**< Long bit period error                      */
    CEC_RX_ERROR_MISSING_ACK  = 0x10u  /**< Missing acknowledge of a received message  */
}   cec_RxError_t;


/** \brief One CEC message: the header (initiator, destination), the opcode and the operands
 *  (HDMI-CEC 1.4, up to \ref CEC_OPERAND_CNT_MAX operand bytes). */
typedef struct
{
    cec_LogicalAddress_t Initiator;                       /**< Logical address of the sender (0 .. 15)              */
    cec_LogicalAddress_t Destination;                     /**< Receiver address, \ref CEC_ADDRESS_BROADCAST for all */
    cec_Opcode_t         Opcode;                          /**< Opcode byte, meaningless for a ping (no operands)    */
    cec_OperandByte_t    Operands[ CEC_OPERAND_CNT_MAX ]; /**< Operand bytes, \ref OperandCnt are valid             */
    cec_OperandCnt_t     OperandCnt;                      /**< Count of valid \ref Operands bytes                   */
}   cec_Message_t;


/** \brief Transmit result callback, called from the CEC interrupt. */
typedef void ( cec_TxCallback_t )( cec_TxResult_t txResult );

/** \brief Receive callback, called from the CEC interrupt once a complete message is stored. */
typedef void ( cec_RxCallback_t )( void );

/** \brief Receive error callback, called from the CEC interrupt on a receive error. */
typedef void ( cec_ErrorCallback_t )( cec_RxError_t errorMask );


/** \brief Full module configuration used by \ref Cec_Init. */
typedef struct
{
    cec_ClkSource_t      ClkSrc;         /**< Requested kernel clock source                                       */
    cec_AddressMask_t    OwnAddress;     /**< Bit mask of the accepted logical addresses                          */
    cec_SignalFreeTime_t SignalFreeTime; /**< Idle time required before a transmission                            */
    cec_Tolerance_t      Tolerance;      /**< Bit timing tolerance of the received bits                           */
    cec_ErrorHandling_t  ErrorHandling;  /**< Error bit generation / stop on error options                        */
    cec_FunctionState_t  ListenMode;     /**< \ref CEC_FUNCTION_ACTIVE selects the listen-only (sniffer) mode     */
    cec_FunctionState_t  WakeUpFromStop; /**< \ref CEC_FUNCTION_ACTIVE enables the EXTI wake-up on own address    */
    cec_LinePin_t        Pin;            /**< CEC line pin, \ref CEC_LINE_PIN_UNUSED leaves it to the application */
    cec_TxCallback_t    *TxCallback;     /**< \ref CEC_NULL_PTR disables the callback                             */
    cec_RxCallback_t    *RxCallback;     /**< \ref CEC_NULL_PTR disables the callback                             */
    cec_ErrorCallback_t *ErrorCallback;  /**< \ref CEC_NULL_PTR disables the callback                             */
    cec_IrqPrio_t        IrqPriority;    /**< CEC interrupt priority (0 - highest)                                */
}   cec_Config_t;

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */


#endif /* CEC_CEC_TYPES_H */
