#ifndef BSP_DMA_TRANSFER_H
#define BSP_DMA_TRANSFER_H

#include "main.h"
#include "FreeRTOS.h"
#include "semphr.h"

typedef struct {
    StaticSemaphore_t semaphore_storage;
    SemaphoreHandle_t semaphore;
    volatile HAL_StatusTypeDef result;
} BspDmaTransfer;

/* Use a zero-initialized object for each serialized DMA transfer path. */
void BSP_DmaPrepare(BspDmaTransfer *transfer);
HAL_StatusTypeDef BSP_DmaWait(BspDmaTransfer *transfer, uint32_t timeout_ms);
void BSP_DmaCompleteFromISR(BspDmaTransfer *transfer, HAL_StatusTypeDef result);

#endif /* BSP_DMA_TRANSFER_H */
