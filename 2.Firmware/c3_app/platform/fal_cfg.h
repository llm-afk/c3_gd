#ifndef FAL_CFG_H
#define FAL_CFG_H

#ifdef C3_GD
#define FLASH_SIZE 0x20000u
#define FLASH_PAGE_SIZE 0x400u
#define PARAMS_OFFSET 0x1E000u
#define PARAMS_SIZE 0x2000u
#define FAL_DEVICE_NAME "gdflash"
#else
#define FAL_DEVICE_NAME "n32flash"
#define FLASH_SIZE        0x80000u
#define FLASH_PAGE_SIZE   0x2000u

/* Partition offsets are in bytes from the start of internal Flash. */
#define PARAMS_OFFSET     0x6A000u
#define PARAMS_SIZE       0x16000u
#endif
extern const struct fal_flash_dev internal_flash;
#define FAL_PRINTF(...) ((void)0)
#define FAL_PART_HAS_TABLE_CFG
#define FAL_FLASH_DEV_TABLE { &internal_flash }
#define FAL_PART_TABLE { \
    { FAL_PART_MAGIC_WORD, "params", FAL_DEVICE_NAME, PARAMS_OFFSET, PARAMS_SIZE, 0 } \
}

#endif
