/* Add to STM32F765XX_FLASH.ld (see README "Memory plan").
 * 1) In MEMORY, next to SRAM (which already starts at 0x20020000, i.e. after DTCM):
 *      DTCM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
 * 2) In SECTIONS, before .bss: */
  .dtcm_bss (NOLOAD) :
  {
    . = ALIGN(4);
    *(.dtcm_bss .dtcm_bss.*)
    . = ALIGN(4);
  } >DTCM
/* NOLOAD: contents are not zeroed by the startup code; everything placed here is written before
 * it is read (integral image) or filled by cascade_init(). Without this section, build with
 * -DFD_NO_DTCM and everything stays in SRAM. */
