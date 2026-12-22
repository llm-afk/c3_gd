#ifndef FDB_CFG_H
#define FDB_CFG_H

#define FDB_USING_KVDB
#ifdef C3_GD
// Four logical sectors. Avoid KV and sector caches on the small GD partition.
#define FDB_KV_CACHE_TABLE_SIZE 0
#define FDB_SECTOR_CACHE_TABLE_SIZE 0
#endif
#define FDB_USING_FAL_MODE
#define FDB_USING_TIMESTAMP_64BIT
#define FDB_WRITE_GRAN 64
#define FDB_PRINT(...) ((void)0)

#endif
