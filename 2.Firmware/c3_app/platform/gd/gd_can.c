#include "gd32c10x.h"
#include "sys_fault.h"
#include "gd_board.h"
#include "com_can.h"
#include "sys_control.h"
#include "task.h"
#include <string.h>

static bool configured;

bool gd_can_init(void)
{
    rcu_periph_clock_enable(RCU_CAN0);
    gpio_init(GPIOA, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_11);
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_12);
    can_deinit(CAN0);
    // C1 timing: APB1=60 MHz, 15 tq per bit, sample at 11/15.
    can_parameter_struct bus = {
        .working_mode = CAN_NORMAL_MODE, .auto_bus_off_recovery = ENABLE,
        .auto_retrans = DISABLE, .rec_fifo_overwrite = ENABLE, .trans_fifo_order = ENABLE,
        .resync_jump_width = 3, .time_segment_1 = 9, .time_segment_2 = 3, .prescaler = 4
    };
    can_fd_tdc_struct tdc = { .tdc_mode = CAN_TDCMOD_CALC_AND_OFFSET, .tdc_offset = 4, .tdc_filter = 4 };
    can_fdframe_struct fd = {
        .fd_frame = ENABLE, .excp_event_detect = ENABLE, .delay_compensation = ENABLE,
        .p_delay_compensation = &tdc, .iso_bosch = CAN_FDMOD_ISO, .esi_mode = CAN_ESIMOD_HARDWARE,
        .data_prescaler = 1, .data_time_segment_1 = 9, .data_time_segment_2 = 3,
        .data_resync_jump_width = 3
    };
    if (can_init(CAN0, &bus) != SUCCESS || can_fd_init(CAN0, &fd) != SUCCESS) return false;
    can1_filter_start_bank(28);
    can_filter_parameter_struct filter = {
        .filter_number = 0, .filter_fifo_number = CAN_FIFO0, .filter_enable = ENABLE,
        .filter_bits = CAN_FILTERBITS_32BIT, .filter_mode = CAN_FILTERMODE_MASK,
        .filter_list_high = com_can_node() << 5, .filter_mask_high = CAN_NODE_MASK << 5,
        .filter_mask_low = CAN_RFIFOMI_FF | CAN_RFIFOMI_FT
    };
    can_filter_init(&filter);
    configured = true;
    return true;
}

static void enable_rx(void)
{
    if (!configured) return;
    NVIC_SetPriority(CAN0_RX0_IRQn, IRQ_PRIORITY_RTOS_API);
    NVIC_EnableIRQ(CAN0_RX0_IRQn);
    can_interrupt_enable(CAN0, CAN_INTEN_RFNEIE0);
}

void CAN0_RX0_IRQHandler(void)
{
    BaseType_t wake = pdFALSE;
    uint32_t flags = CAN_RFIFO0(CAN0);
    if (flags & CAN_RFIFO0_RFO0) {
        CAN_RFIFO0(CAN0) = CAN_RFIFO0_RFO0;
        com_can_rx_lost_from_isr(&wake);
    }
    for (unsigned left = flags & CAN_RFIF_RFL_MASK; left; --left) {
        com_can_frame_t frame = {0};
        uint32_t id = CAN_RFIFOMI(CAN0, 0);
        frame.can_id = GET_RFIFOMI_SFID(id);
        frame.dlc = GET_RFIFOMP_DLENC(CAN_RFIFOMP(CAN0, 0));
        unsigned length = canfd_dlc_to_len(frame.dlc);
        for (unsigned i = 0; i < length; i += 4) {
            uint32_t data = CAN_RFIFOMDATA0(CAN0, 0);
            memcpy(frame.data+i, &data, 4);
        }
        CAN_RFIFO0(CAN0) = CAN_RFIFO0_RFD0;
        if (id & (CAN_RFIFOMI_FF | CAN_RFIFOMI_FT) || !can_rx_matches(frame.can_id, com_can_node())) continue;
        sys_can_rx_isr(xTaskGetTickCountFromISR());
        if (!com_can_push_from_isr(&frame,&wake))
            com_can_rx_lost_from_isr(&wake);
    }
    portYIELD_FROM_ISR(wake);
}

static bool send(com_can_frame_t *frame)
{
    unsigned length = canfd_dlc_to_len(frame->dlc);
    if (!configured || length > 64) return false;
    can_trasnmit_message_struct tx = {
        .tx_sfid = frame->can_id, .tx_dlen = length, .fd_flag = CAN_FDF_FDFRAME, .fd_brs = 1
    };
    memcpy(tx.tx_data, frame->data, length);
    return can_message_transmit(CAN0, &tx) != CAN_NOMAILBOX;
}
const com_can_ops_t com_can_ops = { .enable_rx_irq = enable_rx, .send_fifo = send };
