/*
 * (   (  ( dub+special )  )   ) — Compile-Time Firmware Build Identity
 *
 * Stored in Flash .rodata (0 B SRAM). Kept strictly free of mode headers so
 * SMOKE=1 builds link cleanly. Zero developer/local paths ever embedded.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_BUILD_INFO_H
#define SP1_BUILD_INFO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SP1_FW_VER_MAJOR
#define SP1_FW_VER_MAJOR 0U
#endif
#ifndef SP1_FW_VER_MINOR
#define SP1_FW_VER_MINOR 9U
#endif
#ifndef SP1_FW_VER_PATCH
#define SP1_FW_VER_PATCH 0U
#endif
#ifndef SP1_GIT_SHA_STR
#define SP1_GIT_SHA_STR "unknown0"
#endif
#ifndef SP1_GIT_DIRTY
#define SP1_GIT_DIRTY 0U
#endif
#ifndef SP1_BUILD_EPOCH
#define SP1_BUILD_EPOCH 0UL
#endif

#define SP1_BUILD_INFO_MAGIC  0x49425053UL /* "SPBI" little-endian */

#define SP1_BUILD_FLAG_DIRTY   (1U << 0)
#define SP1_BUILD_FLAG_SPRING  (1U << 1)
#define SP1_BUILD_FLAG_BLEMIDI (1U << 2)
#define SP1_BUILD_FLAG_SMOKE   (1U << 3)

typedef struct __attribute__((packed)) {
    uint32_t magic;       /* [0..3]   SP1_BUILD_INFO_MAGIC */
    uint8_t  ver_major;   /* [4]      major version */
    uint8_t  ver_minor;   /* [5]      minor version */
    uint8_t  ver_patch;   /* [6]      patch version */
    uint8_t  build_flags; /* [7]      SP1_BUILD_FLAG_* */
    char     git_sha[8];  /* [8..15]  8-char ASCII short git SHA (space/NUL padded) */
    uint32_t build_epoch; /* [16..19] UTC UNIX timestamp (reproducible via SOURCE_DATE_EPOCH) */
    uint32_t reserved[3]; /* [20..31] 0 */
} sp1_build_info_t;

_Static_assert(sizeof(sp1_build_info_t) == 32U, "sp1_build_info_t must be 32 bytes");

const sp1_build_info_t *sp1_build_info_get(void);

#ifdef __cplusplus
}
#endif

#endif /* SP1_BUILD_INFO_H */
