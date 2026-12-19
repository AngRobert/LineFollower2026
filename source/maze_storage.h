#ifndef MAZE_STORAGE_H
#define MAZE_STORAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "Config.h"
#include "maze.h"

/* Persistent internal Flash record stored in unused Bank 1 (PROGRAM_FLASH1).
 * Exact 512-byte size satisfies MCXN947 phrase (16 B), page (128 B), and
 * ROM API kFLASH_AlignementUnitProgram (512 B) alignment requirements. */
#define MAZE_STORAGE_MAGIC       0x4D415A45UL /* "MAZE" */
#define MAZE_STORAGE_VERSION     1U
#define MAZE_STORAGE_FLAG_VALID  (1U << 0U)
#define MAZE_STORAGE_RECORD_SIZE 512U

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t path_len;
    uint16_t finish_seg_ms;
    uint16_t flags;
    uint32_t run1_time_ms;
    char     path[MAZE_MAX_PATH];
    uint16_t seg_ms[MAZE_MAX_PATH];
    uint8_t  reserved[108];
    uint32_t crc32;
} maze_flash_record_t;

/* Pure serialization & CRC helpers (also unit-tested on host). */
uint32_t maze_storage_crc32(const uint8_t *data, size_t len);
bool     maze_storage_pack(const maze_solver_t *m, maze_flash_record_t *out_rec);
bool     maze_storage_unpack(const maze_flash_record_t *rec, maze_solver_t *m);

/* Hardware persistent Flash API (IDLE-only, NEVER call while motors are running). */
bool     maze_storage_init(void);
bool     maze_storage_load(maze_solver_t *m);
bool     maze_storage_save(const maze_solver_t *m);
bool     maze_storage_erase(void);
uint32_t maze_storage_address(void);

#endif /* MAZE_STORAGE_H */
