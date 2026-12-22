#ifndef SYS_PARAMS_H
#define SYS_PARAMS_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

/* 按组反馈状态。单字段只更新自己的短键，组请求保存所有成员。 */
typedef enum {
    PARAM_NODE_ID,
    PARAM_ENCODER,
    PARAM_AXIS,
    PARAM_CURRENT,
    PARAM_ENCODER_CALIB,
    PARAM_OFFLINE_IDENT,
    PARAM_RESISTANCE,
    PARAM_PROTECTION,
    PARAM_TORQUE,
    PARAM_COUNT,
} sys_param_index_t;

typedef struct {
    uint32_t loaded;
    uint32_t saved;
    uint32_t failed;
    uint32_t request;
} sys_params_status_t;

// 写后动作与持久化分组独立。机械标零保留校准，极对数同时改变角度和电机模型。
enum {
    SYS_FIELD_NONE, SYS_FIELD_MODEL, SYS_FIELD_GEOMETRY,
    SYS_FIELD_POLES, SYS_FIELD_ZERO, SYS_FIELD_PLL,
};

typedef struct {
    const char *key;
    void *ram;
    uint16_t size;
    uint8_t group;
    uint8_t effect;
    bool (*valid)(const uint8_t *data);
} sys_field_t;

extern const sys_field_t sys_fields[];
extern const size_t sys_field_count;
const void *sys_field_value(const void *ram, size_t size);
bool sys_fields_pending(void);
void sys_fields_before_load(void);
void sys_fields_after_load(void);
bool sys_field_defer(const sys_field_t *field, const uint8_t *data);
bool sys_fields_retry(const sys_field_t *replaced);
const sys_field_t *sys_field_find(const void *ram, size_t size);
// 仅由 System 在临界区内提交已通过字段校验且有变化的标量，跨组校验失败则不修改 RAM。
bool sys_field_apply(const sys_field_t *field, const uint8_t *data);
static inline bool sys_field_invalidates_calibration(const sys_field_t *field)
{
    return field->effect == SYS_FIELD_GEOMETRY || field->effect == SYS_FIELD_POLES;
}
extern const sys_field_t legacy_fields[];
extern const size_t legacy_field_count;

extern uint16_t node_id;
static inline bool sys_node_valid(uint16_t id) { return id >= 1 && id <= 127; }
extern volatile sys_params_status_t sys_params_status;

// 上电加载到各组件公开的 RAM 变量，先于外设初始化。
bool sys_params_load(void); // 返回编码器校准记录是否有效。

// 任务上下文提交。未失能或忙时立即返回 false，不排队。true 仅表示受理。
// 保存期间保持参数稳定，完成后核对 saved 和 failed。
bool sys_params_request_save(size_t index);
bool sys_params_request_field(const sys_field_t *field);
bool sys_params_request_all(void);
bool sys_params_busy(void);
bool sys_params_idle_confirmed(void);

// 主任务逐拍调用，返回 true 时只下发普通失能指令。
bool sys_params_poll(bool fresh);
void sys_params_task(void *argument);

// 片内 Flash 编程、擦除前复核。
bool sys_params_write_allowed(void);

#endif
