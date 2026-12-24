"""C3 single-frame control codes."""
ENABLE, DISABLE, ZERO, CALIBRATE, IDENTIFY, CLEAR = 1, 2, 3, 0xF1, 0xF2, 0xFF
NAMES = {ENABLE:'使能', DISABLE:'失能', ZERO:'标零', CALIBRATE:'编码器校准',
         IDENTIFY:'电机参数辨识', CLEAR:'清除错误'}

FAULT_NAMES = {
    2:"电流零偏异常", 3:"编码器异常",
    5:"控制指令异常", 6:"配置参数异常", 7:"电流异常", 8:"主任务超时",
    9:"电机过温", 10:"硬件刹车 BREAK", 11:"NTC 异常", 12:"编码器未校准",
    18:"驱动器过温",
    19:"绕组估算过温", 20:"CAN 通信超时",
    21:"母线欠压", 22:"母线过压", 23:"ADC 初始化或采样异常",
}


def fault_labels(mask, initial_fault):
    # Legacy 16-byte feedback omits the mask. A real zero always clears it.
    if mask < 0:
        mask = 1 << initial_fault if initial_fault and 0 < initial_fault < 32 else 0
    # Preserve the raw bitmap, group output-stage causes in the list.
    labels = []
    output = []
    for i in (1, 15, 16, 17):
        if mask & (1 << i):
            output.append(f"{i:02d}")
            mask &= ~(1 << i)
    if output:
        labels.append(f"{'/'.join(output)}   功率输出异常")
    return labels + [f"{code:02d}   {FAULT_NAMES.get(code, '未知故障')}"
            for code in range(mask.bit_length()) if mask & (1 << code)]
