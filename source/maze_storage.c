#include "maze_storage.h"
#include <stddef.h>
#include <string.h>

#ifndef MAZE_STORAGE_HOST_MOCK
#include "fsl_common.h"
#include "fsl_device_registers.h"
#include "fsl_flash.h"
#include "fsl_cache_lpcac.h"
#endif

/* Compile-time layout guarantee for MCXN947 512-byte aligned Flash programming */
typedef char maze_flash_record_size_check_t[(sizeof(maze_flash_record_t) == MAZE_STORAGE_RECORD_SIZE) ? 1 : -1];

uint32_t maze_storage_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    if (data == NULL) {
        return 0U;
    }
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((crc & 1UL) != 0UL) {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            } else {
                crc >>= 1U;
            }
        }
    }
    return ~crc;
}

static bool is_valid_opt_move(char c)
{
    return (c == 'R') || (c == 'L') || (c == 'S');
}

bool maze_storage_pack(const maze_solver_t *m, maze_flash_record_t *out_rec)
{
    if ((m == NULL) || (out_rec == NULL)) {
        return false;
    }
    if (!m->has_solved_path || (m->path_len > MAZE_MAX_PATH)) {
        return false;
    }

    memset(out_rec, 0, sizeof(*out_rec));
    out_rec->magic         = MAZE_STORAGE_MAGIC;
    out_rec->version       = MAZE_STORAGE_VERSION;
    out_rec->path_len      = m->path_len;
    out_rec->finish_seg_ms = m->finish_seg_ms;
    out_rec->flags         = MAZE_STORAGE_FLAG_VALID;
    out_rec->run1_time_ms  = m->run1_time_ms;

    for (uint16_t i = 0U; i < m->path_len; i++) {
        if (!is_valid_opt_move(m->path[i])) {
            return false;
        }
        out_rec->path[i]   = m->path[i];
        out_rec->seg_ms[i] = m->seg_ms[i];
    }

    out_rec->crc32 = maze_storage_crc32((const uint8_t *)out_rec,
                                        offsetof(maze_flash_record_t, crc32));
    return true;
}

bool maze_storage_unpack(const maze_flash_record_t *rec, maze_solver_t *m)
{
    if ((rec == NULL) || (m == NULL)) {
        return false;
    }
    if ((rec->magic != MAZE_STORAGE_MAGIC) ||
        (rec->version != MAZE_STORAGE_VERSION) ||
        ((rec->flags & MAZE_STORAGE_FLAG_VALID) == 0U) ||
        (rec->path_len > MAZE_MAX_PATH)) {
        return false;
    }

    uint32_t expected_crc = maze_storage_crc32((const uint8_t *)rec,
                                               offsetof(maze_flash_record_t, crc32));
    if (rec->crc32 != expected_crc) {
        return false;
    }

    for (uint16_t i = 0U; i < rec->path_len; i++) {
        if (!is_valid_opt_move(rec->path[i])) {
            return false;
        }
    }

    /* Populate solved best-path state cleanly and arm Run 2 */
    m->path_len = rec->path_len;
    for (uint16_t i = 0U; i < rec->path_len; i++) {
        m->path[i]   = rec->path[i];
        m->seg_ms[i] = rec->seg_ms[i];
    }
    m->path[m->path_len] = '\0';
    /* Mirror saved optimal path into raw_path[] for IDLE telemetry readability */
    for (uint16_t i = 0U; i < rec->path_len; i++) {
        m->raw_path[i] = rec->path[i];
    }
    m->raw_len             = rec->path_len;
    m->raw_path[m->raw_len] = '\0';

    m->finish_seg_ms   = rec->finish_seg_ms;
    m->run1_time_ms    = rec->run1_time_ms;
    m->has_solved_path = true;
    m->run_mode        = (uint8_t)MAZE_MODE_RUN2_SPEED;
    return true;
}

#ifndef MAZE_STORAGE_HOST_MOCK

/* Use the second-to-last 8 KB sector in Bank 1 (0x001FC000 on 2 MB MCXN947),
 * matching NXP's official flashiap example and staying ~1.9 MB clear of firmware in Bank 0. */
#define MAZE_STORAGE_SECTOR_INDEX_FROM_END 2U

static flash_config_t s_flash_cfg;
static bool           s_storage_ready = false;
static uint32_t       s_storage_addr  = 0U;
static uint32_t       s_sector_size   = 0U;

/* 4-byte aligned static scratch buffer (zero dynamic allocation) */
static union {
    maze_flash_record_t rec;
    uint32_t            align32[MAZE_STORAGE_RECORD_SIZE / sizeof(uint32_t)];
} s_flash_buf;

/* Exact MCXN947 speculation buffer, Flash cache, and LPCAC invalidation from NXP flashiap.c */
static void storage_clear_caches(void)
{
    if (((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_MBECC_ERR_INST_MASK) == 0U) &&
        ((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_MBECC_ERR_DATA_MASK) == 0U)) {
        if ((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK) == 0U) {
            SYSCON->NVM_CTRL |= SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK;
            SYSCON->NVM_CTRL &= ~SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK;
        }
        if ((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK) == 0U) {
            SYSCON->NVM_CTRL |= SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK;
            SYSCON->NVM_CTRL &= ~SYSCON_NVM_CTRL_DIS_DATA_SPEC_MASK;
        }
    }

    if ((SYSCON->NVM_CTRL & SYSCON_NVM_CTRL_DIS_FLASH_CACHE_MASK) == 0U) {
        SYSCON->NVM_CTRL |= SYSCON_NVM_CTRL_CLR_FLASH_CACHE_MASK;
        SYSCON->NVM_CTRL &= ~SYSCON_NVM_CTRL_CLR_FLASH_CACHE_MASK;
    }

    if ((SYSCON->LPCAC_CTRL & SYSCON_LPCAC_CTRL_DIS_LPCAC_MASK) == 0U) {
        L1CACHE_InvalidateCodeCache();
    }

    __DSB();
    __ISB();
}

bool maze_storage_init(void)
{
    uint32_t pflash_base  = 0U;
    uint32_t pflash_total = 0U;
    uint32_t sector_size  = 0U;

    s_storage_ready = false;
    s_storage_addr  = 0U;
    s_sector_size   = 0U;
    memset(&s_flash_cfg, 0, sizeof(s_flash_cfg));

    if (FLASH_Init(&s_flash_cfg) != kStatus_Success) {
        return false;
    }
    if (FLASH_GetProperty(&s_flash_cfg, kFLASH_PropertyPflashBlockBaseAddr, &pflash_base) != kStatus_Success) {
        return false;
    }
    if (FLASH_GetProperty(&s_flash_cfg, kFLASH_PropertyPflashTotalSize, &pflash_total) != kStatus_Success) {
        return false;
    }
    if (FLASH_GetProperty(&s_flash_cfg, kFLASH_PropertyPflashSectorSize, &sector_size) != kStatus_Success) {
        return false;
    }
    if ((sector_size < MAZE_STORAGE_RECORD_SIZE) ||
        (pflash_total < (MAZE_STORAGE_SECTOR_INDEX_FROM_END * sector_size))) {
        return false;
    }

    s_sector_size   = sector_size;
    s_storage_addr  = pflash_base + (pflash_total - (MAZE_STORAGE_SECTOR_INDEX_FROM_END * sector_size));
    s_storage_ready = true;
    return true;
}

bool maze_storage_load(maze_solver_t *m)
{
    if (!s_storage_ready || (m == NULL)) {
        return false;
    }

    /* Blank-check via ROM API first so we never dereference erased ECC Flash directly */
    uint32_t primask = DisableGlobalIRQ();
    storage_clear_caches();
    status_t blank_st = FLASH_VerifyErase(&s_flash_cfg, s_storage_addr, MAZE_STORAGE_RECORD_SIZE);
    if (blank_st == kStatus_Success) {
        EnableGlobalIRQ(primask);
        return false;
    }

    memset(&s_flash_buf, 0, sizeof(s_flash_buf));
    status_t rd_st = FLASH_Read(&s_flash_cfg, s_storage_addr, (uint8_t *)&s_flash_buf.rec, MAZE_STORAGE_RECORD_SIZE);
    EnableGlobalIRQ(primask);

    if (rd_st != kStatus_Success) {
        return false;
    }
    return maze_storage_unpack(&s_flash_buf.rec, m);
}

bool maze_storage_save(const maze_solver_t *m)
{
    if (!s_storage_ready || (m == NULL)) {
        return false;
    }
    if (!maze_storage_pack(m, &s_flash_buf.rec)) {
        return false;
    }

    uint32_t failed_addr = 0U;
    uint32_t failed_data = 0U;
    uint32_t primask     = DisableGlobalIRQ();

    status_t st = FLASH_Erase(&s_flash_cfg, s_storage_addr, s_sector_size, kFLASH_ApiEraseKey);
    storage_clear_caches();
    if (st == kStatus_Success) {
        st = FLASH_Program(&s_flash_cfg, s_storage_addr, (uint8_t *)&s_flash_buf.rec, MAZE_STORAGE_RECORD_SIZE);
        storage_clear_caches();
    }
    if (st == kStatus_Success) {
        st = FLASH_VerifyProgram(&s_flash_cfg,
                                 s_storage_addr,
                                 MAZE_STORAGE_RECORD_SIZE,
                                 (const uint8_t *)&s_flash_buf.rec,
                                 &failed_addr,
                                 &failed_data);
    }

    EnableGlobalIRQ(primask);
    return (st == kStatus_Success);
}

bool maze_storage_erase(void)
{
    if (!s_storage_ready) {
        return false;
    }

    uint32_t primask = DisableGlobalIRQ();
    status_t st = FLASH_Erase(&s_flash_cfg, s_storage_addr, s_sector_size, kFLASH_ApiEraseKey);
    storage_clear_caches();
    if (st == kStatus_Success) {
        st = FLASH_VerifyErase(&s_flash_cfg, s_storage_addr, s_sector_size);
    }
    EnableGlobalIRQ(primask);
    return (st == kStatus_Success);
}

uint32_t maze_storage_address(void)
{
    return s_storage_addr;
}

#else /* MAZE_STORAGE_HOST_MOCK */

static uint8_t s_mock_flash[MAZE_STORAGE_RECORD_SIZE];
static bool    s_mock_erased = true;
static bool    s_mock_inited = false;

bool maze_storage_init(void)
{
    if (!s_mock_inited) {
        memset(s_mock_flash, 0xFF, sizeof(s_mock_flash));
        s_mock_erased = true;
        s_mock_inited = true;
    }
    return true;
}

bool maze_storage_load(maze_solver_t *m)
{
    if (!s_mock_inited || s_mock_erased || (m == NULL)) {
        return false;
    }
    maze_flash_record_t rec;
    memcpy(&rec, s_mock_flash, sizeof(rec));
    return maze_storage_unpack(&rec, m);
}

bool maze_storage_save(const maze_solver_t *m)
{
    if (!s_mock_inited || (m == NULL)) {
        return false;
    }
    maze_flash_record_t rec;
    if (!maze_storage_pack(m, &rec)) {
        return false;
    }
    memcpy(s_mock_flash, &rec, sizeof(rec));
    s_mock_erased = false;
    return true;
}

bool maze_storage_erase(void)
{
    if (!s_mock_inited) {
        return false;
    }
    memset(s_mock_flash, 0xFF, sizeof(s_mock_flash));
    s_mock_erased = true;
    return true;
}

uint32_t maze_storage_address(void)
{
    return 0x001FC000UL;
}

#endif /* MAZE_STORAGE_HOST_MOCK */
