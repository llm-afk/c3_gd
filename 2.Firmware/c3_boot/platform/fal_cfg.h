#ifndef FAL_CFG_H
#define FAL_CFG_H

#define FLASH_SIZE        0x80000u
#define FLASH_PAGE_SIZE   0x2000u

/* Partition offsets are in bytes from the start of internal Flash. */
#define PARAMS_OFFSET     0x6A000u
#define PARAMS_SIZE       0x16000u
extern const struct fal_flash_dev internal_flash;
#define FAL_PRINTF(...) ((void)0)
#define FAL_PART_HAS_TABLE_CFG
#define FAL_FLASH_DEV_TABLE { &internal_flash }
#define FAL_PART_TABLE { \
    { FAL_PART_MAGIC_WORD, "params", "n32flash", PARAMS_OFFSET, PARAMS_SIZE, 0 } \
}

#endif
