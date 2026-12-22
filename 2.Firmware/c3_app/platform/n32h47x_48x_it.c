#include "FreeRTOS.h"
#include "task.h"
#include "n32h47x_48x_dma.h"
#include "n32h47x_48x_fdcan.h"
#include "com_can.h"
#include "sys_control.h"
#include "axis.h"
#include "n32h47x_48x_cfg.h"

void Platform_RtosFail(void)
{
    __disable_irq();
    // CPU 异常时不依赖任务或下一拍中断关桥。
    if (RCC->AHBPCLKEN & RCC_AHBPCLKEN_ATIM1EN) ATIM1->BKDT &= ~TIM_BKDT_MOEN;
    __DSB();
    while (1) {
        __NOP();
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    (void)task_name;
    Platform_RtosFail();
}

void NMI_Handler(void)
{
    Platform_RtosFail();
}

void HardFault_Handler(void)
{
    Platform_RtosFail();
}

void MemManage_Handler(void)
{
    Platform_RtosFail();
}

void BusFault_Handler(void)
{
    Platform_RtosFail();
}

void UsageFault_Handler(void)
{
    Platform_RtosFail();
}

void DMA1_Channel1_IRQHandler(void)
{
    DMA_ClearFlag(DMA_FLAG_TC1, DMA1);
    axis_fast_control();
    platform_blanking_update();
    axis_fast_feedback();
}

void FDCAN1_INT0_IRQHandler(void)
{
    BaseType_t task_woken = pdFALSE;
    /* Clear first so a new frame can pend another interrupt during this batch. */
    FDCAN_ClearFlag(FDCAN1, FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE);
    if (FDCAN_GetFlag(FDCAN1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) == SET) {
        FDCAN_ClearFlag(FDCAN1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
        com_can_rx_lost_from_isr(&task_woken);
    }
    uint32_t pending = FDCAN_GetRxFifoFillLevel(FDCAN1, FDCAN_RX_FIFO0);
    while (pending != 0u) {
        com_can_frame_t frame = {0};
        FDCAN_RxHeaderType header;
        if (FDCAN_GetRxMsg(FDCAN1, FDCAN_RX_FIFO0, &header, frame.data) != SUCCESS) {
            com_can_rx_lost_from_isr(&task_woken);
            break;
        }
        if (header.IdType == FDCAN_STANDARD_ID && header.RxFrameType == FDCAN_DATA_FRAME) {
            sys_can_rx_isr(xTaskGetTickCountFromISR());
            frame.can_id = (uint16_t)header.ID;
            frame.dlc = (uint8_t)(header.DataLength >> FDCAN_ELEMENT_DLC_OFFSET);
            if (xQueueSendFromISR(com_can_rx_queue, &frame, &task_woken) != pdPASS)
                com_can_rx_lost_from_isr(&task_woken);
        }
        --pending;
    }
    portYIELD_FROM_ISR(task_woken);
}
