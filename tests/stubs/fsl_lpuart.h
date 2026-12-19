#ifndef FSL_LPUART_H_
#define FSL_LPUART_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fsl_lpflexcomm.h"

typedef struct
{
    uint32_t dummy;
} LPUART_Type;

extern LPUART_Type g_mock_lpuart2;
#define LPUART2 (&g_mock_lpuart2)

typedef enum _lpuart_parity_mode
{
    kLPUART_ParityDisabled = 0x0U,
    kLPUART_ParityEven     = 0x2U,
    kLPUART_ParityOdd      = 0x3U,
} lpuart_parity_mode_t;

typedef enum _lpuart_data_bits
{
    kLPUART_EightDataBits = 0x0U,
    kLPUART_SevenDataBits = 0x1U,
} lpuart_data_bits_t;

typedef enum _lpuart_stop_bit_count
{
    kLPUART_OneStopBit = 0U,
    kLPUART_TwoStopBit = 1U,
} lpuart_stop_bit_count_t;

typedef struct _lpuart_config
{
    uint32_t baudRate_Bps;
    lpuart_parity_mode_t parityMode;
    lpuart_data_bits_t dataBitsCount;
    bool isMsb;
    lpuart_stop_bit_count_t stopBitCount;
    uint8_t txFifoWatermark;
    uint8_t rxFifoWatermark;
    bool enableTx;
    bool enableRx;
} lpuart_config_t;

enum _lpuart_interrupt_enable
{
    kLPUART_IdleLineInterruptEnable             = (1UL << 20),
    kLPUART_RxDataRegFullInterruptEnable        = (1UL << 21),
    kLPUART_TransmissionCompleteInterruptEnable = (1UL << 22),
    kLPUART_TxDataRegEmptyInterruptEnable       = (1UL << 23),
    kLPUART_ParityErrorInterruptEnable          = (1UL << 24),
    kLPUART_FramingErrorInterruptEnable         = (1UL << 25),
    kLPUART_NoiseErrorInterruptEnable           = (1UL << 26),
    kLPUART_RxOverrunInterruptEnable            = (1UL << 27),
};

enum _lpuart_flags
{
    kLPUART_ParityErrorFlag          = (1UL << 16),
    kLPUART_FramingErrorFlag         = (1UL << 17),
    kLPUART_NoiseErrorFlag           = (1UL << 18),
    kLPUART_RxOverrunFlag            = (1UL << 19),
    kLPUART_IdleLineFlag             = (1UL << 20),
    kLPUART_RxDataRegFullFlag        = (1UL << 21),
    kLPUART_TransmissionCompleteFlag = (1UL << 22),
    kLPUART_TxDataRegEmptyFlag       = (1UL << 23),
};

void LPUART_GetDefaultConfig(lpuart_config_t *config);
status_t LPUART_Init(LPUART_Type *base, const lpuart_config_t *config, uint32_t srcClock_Hz);
void LPUART_EnableInterrupts(LPUART_Type *base, uint32_t mask);
void LPUART_DisableInterrupts(LPUART_Type *base, uint32_t mask);
uint32_t LPUART_GetEnabledInterrupts(LPUART_Type *base);
uint32_t LPUART_GetStatusFlags(LPUART_Type *base);
status_t LPUART_ClearStatusFlags(LPUART_Type *base, uint32_t mask);
uint8_t LPUART_ReadByte(LPUART_Type *base);
void LPUART_WriteByte(LPUART_Type *base, uint8_t data);

#endif /* FSL_LPUART_H_ */
