#pragma once
#include "sys_fault.h"

// 系统动作。失能优先，其他操作每次只提交一项。
typedef enum {
#ifdef GD_SWEEP
    SYS_SWEEP = 256, // not representable by the control-word low byte
#endif
    SYS_ENABLE = 1, SYS_DISABLE = 2, SYS_ZERO = 0x03, SYS_CALIBRATE = 0xF1,
    SYS_IDENTIFY = 0xF2, SYS_CLEAR = 0xFF
} sys_action_t;

enum { SYS_INIT, SYS_SELF_CHECK, SYS_READY, SYS_SERVICE, SYS_FAULT };
enum { OP_IDLE, OP_RUNNING, OP_SUCCESS, OP_FAILED, OP_REJECTED, OP_INTERRUPTED, OP_QUEUED };
enum { OP_ZERO, OP_CALIB, OP_IDENT, OP_SAVE, OP_COUNT };

typedef struct {
    bool updating, calibrated;
    uint16_t action;
    uint8_t phase;
    uint8_t result;
    uint8_t op[OP_COUNT];
    // 本次上电各任务最近一次成功结果。独立于运行参数和快环交接用的联合体。
    axis_offline_ident_result_t identified;
    uint32_t calibration_result;
    uint32_t zero_result;
    uint32_t dirty_groups; // 未保存的配置组，位号见 sys_param_index_t
} sys_status_t;

extern sys_status_t sys_fb;

sys_errors_t sys_errors(void);

// 请求只用于检查存储释放条件，写入前还必须校验实际反馈和关桥状态。
bool sys_idle_requested(void);
bool sys_idle_confirmed(void);

// 主任务最近一次完整反馈。提交目标不表示快环已使用该目标。
typedef struct {
    float position_rad, speed_rad_s, output_torque_nm;
    float motor_c, driver_c;
    uint32_t errors;
} sys_motion_t;

sys_motion_t sys_exchange_target(const axis_mit_cmd_t *target);
bool sys_encoder_dirty(void);
uint32_t sys_action_receipt(void);
bool sys_action_ready(sys_action_t action);
bool sys_request(sys_action_t action);
// SDO 配置自动保存单键，显式请求可保存整组。返回值表示受理，完成结果看 OP_SAVE。
bool sys_save_request(void);
bool sys_save_group(unsigned group);

void sys_node_restart_arm(void);
bool sys_node_restart_due(void);
void sys_loop(void);
bool sys_update_permitted(void);
bool sys_update_idle(void);
bool sys_write_config(void *ram, const uint8_t *data, unsigned size);
bool sys_write_param(void *ram, const uint8_t *data, unsigned size);
