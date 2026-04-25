/**
 * @file    bios_stubs.c
 * @brief   Minimal SYS/BIOS stubs for bare-metal link
 *
 * configuro(XDCtools)가 Windows 환경에서 실행 불가할 때 사용.
 * OSAL 라이브러리(libosal_xwr68xx.aer4f)가 요구하는 BIOS 심볼을
 * 최소 구현으로 제공한다.
 *
 * 정상적인 RTSC/configuro 환경이 가능해지면 이 파일을 제거하고
 * .cfg 기반 BIOS 빌드로 교체할 것.
 */

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

/* ================================================================== */
/*  Semaphore stubs                                                   */
/* ================================================================== */

typedef struct {
    volatile int32_t count;
} SemStub_t;

void ti_sysbios_knl_Semaphore_Params__init__S(void *dst, const void *src,
                                               uint32_t sz, uint32_t isz)
{
    if (dst != NULL) {
        memset(dst, 0, sz);
    }
}

void *ti_sysbios_knl_Semaphore_create(int32_t count, const void *params,
                                       void *eb)
{
    SemStub_t *sem = (SemStub_t *)malloc(sizeof(SemStub_t));
    if (sem != NULL) {
        sem->count = count;
    }
    return (void *)sem;
}

void ti_sysbios_knl_Semaphore_delete(void **handlePtr)
{
    if (handlePtr != NULL && *handlePtr != NULL) {
        free(*handlePtr);
        *handlePtr = NULL;
    }
}

int32_t ti_sysbios_knl_Semaphore_pend__E(void *handle, uint32_t timeout)
{
    SemStub_t *sem = (SemStub_t *)handle;
    if (sem == NULL) return 0;

    while (sem->count <= 0) {
        /* busy-wait (bare-metal fallback) */
    }
    sem->count--;
    return 1;
}

void ti_sysbios_knl_Semaphore_post__E(void *handle)
{
    SemStub_t *sem = (SemStub_t *)handle;
    if (sem != NULL) {
        sem->count++;
    }
}

/* ================================================================== */
/*  HWI (VIM) stubs                                                   */
/* ================================================================== */

void ti_sysbios_family_arm_v7r_vim_Hwi_Params__init__S(void *dst,
        const void *src, uint32_t sz, uint32_t isz)
{
    if (dst != NULL) {
        memset(dst, 0, sz);
    }
}

void *ti_sysbios_family_arm_v7r_vim_Hwi_create(int32_t intNum,
        void *hwiFxn, const void *params, void *eb)
{
    (void)intNum;
    (void)hwiFxn;
    (void)params;
    (void)eb;
    return NULL;
}

void ti_sysbios_family_arm_v7r_vim_Hwi_delete(void **handlePtr)
{
    if (handlePtr != NULL) {
        *handlePtr = NULL;
    }
}

uint32_t ti_sysbios_family_arm_v7r_vim_Hwi_disableInterrupt__E(uint32_t intNum)
{
    (void)intNum;
    return 0U;
}

/* ================================================================== */
/*  XDC Runtime stubs                                                 */
/* ================================================================== */

void xdc_runtime_Assert_raise__I(int32_t modId, const char *file, int32_t line,
                                  int32_t assertId)
{
    (void)modId;
    (void)file;
    (void)line;
    (void)assertId;
    while (1) { /* halt on assert */ }
}

void xdc_runtime_Error_init__E(void *eb)
{
    if (eb != NULL) {
        memset(eb, 0, 32);
    }
}

const uint16_t xdc_runtime_Main_Module__id__C = 0x8000U;

void *xdc_runtime_Memory_alloc__E(void *heap, uint32_t size, uint32_t align,
                                   void *eb)
{
    (void)heap;
    (void)align;
    (void)eb;
    return malloc(size);
}

void xdc_runtime_Memory_free__E(void *heap, void *block, uint32_t size)
{
    (void)heap;
    (void)size;
    if (block != NULL) {
        free(block);
    }
}
