#ifndef FSL_LP_FLEXCOMM_H_
#define FSL_LP_FLEXCOMM_H_

#include <stdint.h>

typedef int32_t status_t;

typedef enum
{
    LP_FLEXCOMM0_IRQn = 51,
    LP_FLEXCOMM2_IRQn = 53,
} IRQn_Type;

void NVIC_SetPriority(IRQn_Type IRQn, uint32_t priority);
status_t EnableIRQ(IRQn_Type interrupt);

enum
{
    kStatus_Success = 0,
    kStatus_Fail    = 1,
};

typedef enum
{
    LP_FLEXCOMM_PERIPH_NONE,
    LP_FLEXCOMM_PERIPH_LPUART,
    LP_FLEXCOMM_PERIPH_LPSPI,
    LP_FLEXCOMM_PERIPH_LPI2C,
    LP_FLEXCOMM_PERIPH_LPI2CAndLPUART = 7,
} LP_FLEXCOMM_PERIPH_T;

typedef void (*lpflexcomm_irq_handler_t)(uint32_t instance, void *handle);

void LP_FLEXCOMM_SetIRQHandler(uint32_t instance,
                               lpflexcomm_irq_handler_t handler,
                               void *lpflexcommHandle,
                               LP_FLEXCOMM_PERIPH_T periph);

#endif /* FSL_LP_FLEXCOMM_H_ */
