/**
 * @file    awr6843aop_mss.cmd
 * @brief   AWR6843AOP MSS (ARM Cortex-R4F) Linker Command File
 *
 * Memory Map (SHMEM banks = 0):
 *   TCMA (Code)   : 512 KB @ 0x00000000
 *   TCMB (Data)   : 192 KB @ 0x08000000
 *   L3 RAM        : 768 KB @ 0x51000000  (6 banks x 128KB)
 *   HWA RAM       :  64 KB @ 0x52030000
 *   HS RAM        :  32 KB @ 0x52080000
 */

--stack_size=0x2000
--heap_size=0x4000

--retain="*(.intvecs)"

MEMORY
{
    VECTORS  (X)  : origin = 0x00000000, length = 0x00000100
    PROG_RAM (RX) : origin = 0x00000100, length = 0x0007FF00
    DATA_RAM (RW) : origin = 0x08000000, length = 0x00030000
    L3_RAM   (RW) : origin = 0x51000000, length = 0x000C0000
    HWA_RAM  (RW) : origin = 0x52030000, length = 0x00010000
    HS_RAM   (RW) : origin = 0x52080000, length = 0x00008000
}

SECTIONS
{
    .intvecs    : {} > VECTORS
    .text       : {} > PROG_RAM
    .const      : {} > PROG_RAM
    .cinit      : {} > PROG_RAM
    .pinit      : {} > PROG_RAM
    .switch     : {} > PROG_RAM

    .bss        : {} > DATA_RAM
    .data       : {} > DATA_RAM
    .sysmem     : {} > DATA_RAM
    .stack      : {} > DATA_RAM
    .neardata   : {} > DATA_RAM
    .rodata     : {} > DATA_RAM

    systemHeap  : {} > DATA_RAM
    .myFiqStack : {} > DATA_RAM

    .l3ram      : {} > L3_RAM
}
