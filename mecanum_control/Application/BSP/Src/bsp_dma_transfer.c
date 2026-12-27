#include "bsp_dma_transfer.h"

#include "task.h"

void BSP_DmaPrepare(BspDmaTransfer *transfer)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        if (transfer->semaphore == NULL) {
            transfer->semaphore = xSemaphoreCreateBinaryStatic(&transfer->semaphore_storage);
        }
        (void)xSemaphoreTake(transfer->semaphore, 0U);
    }
    transfer->result = HAL_BUSY;
}

HAL_StatusTypeDef BSP_DmaWait(BspDmaTransfer *transfer, uint32_t timeout_ms)
{
    if (transfer->semaphore != NULL) {
        (void)xSemaphoreTake(transfer->semaphore, pdMS_TO_TICKS(timeout_ms) + 1U);
    } else {
        const uint32_t start = HAL_GetTick();
        while (transfer->result == HAL_BUSY && HAL_GetTick() - start < timeout_ms) {
            /* Before the scheduler starts, DMA still completes by interrupt. */
        }
    }

    const HAL_StatusTypeDef result = transfer->result;
    return result == HAL_BUSY ? HAL_TIMEOUT : result;
}

void BSP_DmaCompleteFromISR(BspDmaTransfer *transfer, HAL_StatusTypeDef result)
{
    if (transfer->result != HAL_BUSY) {
        return;
    }

    transfer->result = result;
    if (transfer->semaphore != NULL) {
        BaseType_t task_woken = pdFALSE;
        (void)xSemaphoreGiveFromISR(transfer->semaphore, &task_woken);
        portYIELD_FROM_ISR(task_woken);
    }
}
