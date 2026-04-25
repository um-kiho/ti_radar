/*----------------------------------------------------------------------------*/
/* Linker Settings                                                            */
--retain="*(.intvecs)"
--library="../configPkg/linker.cmd"

/* SYS/BIOS Cache module symbols (required by BIOS.obj) */
ti_sysbios_family_c64p_Cache_l1dSize = 0;
ti_sysbios_family_c64p_Cache_l1pSize = 0;
ti_sysbios_family_c64p_Cache_l2Size  = 0;
_ti_sysbios_family_c64p_Cache_l1dSize = ti_sysbios_family_c64p_Cache_l1dSize;
_ti_sysbios_family_c64p_Cache_l1pSize = ti_sysbios_family_c64p_Cache_l1pSize;
_ti_sysbios_family_c64p_Cache_l2Size  = ti_sysbios_family_c64p_Cache_l2Size;

/*----------------------------------------------------------------------------*/
/* Memory Map (xWR68xx DSS)                                                   */
MEMORY
{
    L1DSRAM      : origin = 0x00F00000, length = 0x00008000
    L2SRAM_UMAP0 : origin = 0x00800000, length = 0x00020000
    L2SRAM_UMAP1 : origin = 0x007E0000, length = 0x00020000
    L3SRAM       : origin = 0x20000000, length = 0x000C0000
    HSRAM        : origin = 0x21080000, length = 0x00008000
}

/*----------------------------------------------------------------------------*/
/* Section Configuration                                                      */
SECTIONS
{
    systemHeap : {} >> L2SRAM_UMAP0 | L2SRAM_UMAP1
    .text      : {} >> L2SRAM_UMAP1 | L2SRAM_UMAP0 | L1DSRAM
    .const     : {} >> L2SRAM_UMAP1 | L2SRAM_UMAP0 | L1DSRAM
    .switch    : {} >> L2SRAM_UMAP1 | L2SRAM_UMAP0 | L1DSRAM
    .fardata   : {} >> L2SRAM_UMAP1 | L2SRAM_UMAP0
    .far       : {} >> L2SRAM_UMAP1 | L2SRAM_UMAP0
    .neardata  : {} >> L2SRAM_UMAP1 | L2SRAM_UMAP0
    .cio       : {} >  L2SRAM_UMAP0
    .vecs      : {} >  L2SRAM_UMAP0
    .stack     : {} >  L2SRAM_UMAP0
    .bss       : {} >> L2SRAM_UMAP1 | L2SRAM_UMAP0
    .cinit     : {} >  L2SRAM_UMAP0
    .l3ram: {} >> L3SRAM
    .dpc_l1Heap  : { } > L1DSRAM
    .dpc_l2Heap: { } >> L2SRAM_UMAP0 | L2SRAM_UMAP1
    .demoSharedMem: { } >> HSRAM
}
/*----------------------------------------------------------------------------*/

