// GD has exactly one fixed FlashDB partition. No runtime registry or partition scan.
#include <stdbool.h>
#include "fal.h"
#include <string.h>

#define FAL_PART_MAGIC_WORD 0x45503130u
static const struct fal_partition partitions[] = FAL_PART_TABLE;
_Static_assert(sizeof partitions == sizeof partitions[0], "single GD KV partition");
_Static_assert(PARAMS_OFFSET + PARAMS_SIZE == FLASH_SIZE, "GD params layout");

int fal_init(void) { return 1; }
const struct fal_partition *fal_partition_find(const char *name)
{
    return name && !strcmp(name,partitions[0].name) ? partitions : NULL;
}
const struct fal_flash_dev *fal_flash_device_find(const char *name)
{
    return name && !strcmp(name,FAL_DEVICE_NAME) ? &internal_flash : NULL;
}
static bool allowed(const struct fal_partition *p,uint32_t off,size_t n)
{
    return p==partitions && off<PARAMS_SIZE && n<=PARAMS_SIZE-off;
}
int fal_partition_read(const struct fal_partition *p,uint32_t off,uint8_t *data,size_t n)
{
    if (!allowed(p,off,n)) return -1;
    return internal_flash.ops.read(PARAMS_OFFSET+off,data,n);
}
int fal_partition_write(const struct fal_partition *p,uint32_t off,const uint8_t *data,size_t n)
{
    if (!allowed(p,off,n)) return -1;
    return internal_flash.ops.write(PARAMS_OFFSET+off,data,n);
}
int fal_partition_erase(const struct fal_partition *p,uint32_t off,size_t n)
{
    if (!allowed(p,off,n)) return -1;
    return internal_flash.ops.erase(PARAMS_OFFSET+off,n);
}
