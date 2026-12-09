/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Copyright 2017-2026 NXP / LA9310 UE BSP
 * Strict no-PCIe runtime virtual-link (pcie_vlink) linker script.
 *
 * TCMU (0x2000_0000..0x2000_FFFF, 64 KiB) exclusive layout:
 *   0x2000_0000 .. 0x2000_00FF : BootROM boot header (.hshake_rsvd, 256 B)
 *   0x2000_0100 .. 0x2000_CFFF : Reserved / empty .cal_tbl (asserted 0 B)
 *   0x2000_D000 .. 0x2000_DFFF : Exclusive .vlink_ring (NOLOAD, 4 KiB, BAR2 +0xD000)
 *   0x2000_E000 .. 0x2000_EFFF : 4 KiB isolation guard page
 *   0x2000_F000 .. 0x2000_FFFF : BootROM br_data (4 KiB)
 */

OUTPUT_FORMAT("elf32-littlearm", "elf32-littlearm", "elf32-littlearm")
OUTPUT_ARCH(arm)

ENTRY(m4_startup)

STACK_SIZE = 0x1000;
HEAP_SIZE  = 0x200;

MEMORY
{
  m_startup     (RX)  : ORIGIN = 0x1F800000, LENGTH = 0x00000100
  m_interrupts  (RX)  : ORIGIN = 0x1F800100, LENGTH = 0x00000240
  m_text        (RX)  : ORIGIN = 0x1F800340, LENGTH = 0x00010000
  m_data        (RW)  : ORIGIN = 0x1F810340, LENGTH = 0x0000ACC0
  m_dtcm_boot   (RW)  : ORIGIN = 0x20000000, LENGTH = 0x00000100
  m_dtcm_cal    (RW)  : ORIGIN = 0x20000100, LENGTH = 0x0000CF00
  m_vlink_ring  (RW)  : ORIGIN = 0x2000D000, LENGTH = 0x00001000
  m_dtcm_guard  (R)   : ORIGIN = 0x2000E000, LENGTH = 0x00001000
  br_data       (R)   : ORIGIN = 0x2000F000, LENGTH = 0x00001000
}

PHDRS
{
  text PT_LOAD FLAGS(5); /* PF_R | PF_X */
  data PT_LOAD FLAGS(6); /* PF_R | PF_W */
}

SECTIONS
{
  .startup :
  {
    . = ALIGN(4);
    __m_startup_start = .;
    KEEP(*(.start_up))
    . = ALIGN(4);
    __m_startup_end = .;
  } > m_startup :text

  .interrupts :
  {
    __VECTOR_TABLE = .;
    . = ALIGN(4);
    __m_interrupts_start = .;
    KEEP(*(.isr_vector))
    . = ALIGN(4);
    __m_interrupts_end = .;
  } > m_interrupts :text

  .text :
  {
    . = ALIGN(4);
    __m_text_start = .;
    *(.text)
    *(.text*)
    *(.rodata)
    *(.rodata*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP (*(.init))
    KEEP (*(.fini))
    . = ALIGN(4);
  } > m_text :text

  .ARM.extab :
  {
    *(.ARM.extab* .gnu.linkonce.armextab.*)
  } > m_text :text

  .ARM :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } > m_text :text

  .ctors :
  {
    __CTOR_LIST__ = .;
    KEEP (*crtbegin.o(.ctors))
    KEEP (*crtbegin?.o(.ctors))
    KEEP (*(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors))
    KEEP (*(SORT(.ctors.*)))
    KEEP (*(.ctors))
    __CTOR_END__ = .;
  } > m_text :text

  .dtors :
  {
    __DTOR_LIST__ = .;
    KEEP (*crtbegin.o(.dtors))
    KEEP (*crtbegin?.o(.dtors))
    KEEP (*(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors))
    KEEP (*(SORT(.dtors.*)))
    KEEP (*(.dtors))
    __DTOR_END__ = .;
  } > m_text :text

  .preinit_array :
  {
    PROVIDE_HIDDEN (__preinit_array_start = .);
    KEEP (*(.preinit_array*))
    PROVIDE_HIDDEN (__preinit_array_end = .);
  } > m_text :text

  .init_array :
  {
    PROVIDE_HIDDEN (__init_array_start = .);
    KEEP (*(SORT(.init_array.*)))
    KEEP (*(.init_array*))
    PROVIDE_HIDDEN (__init_array_end = .);
  } > m_text :text

  .fini_array :
  {
    PROVIDE_HIDDEN (__fini_array_start = .);
    KEEP (*(SORT(.fini_array.*)))
    KEEP (*(.fini_array*))
    PROVIDE_HIDDEN (__fini_array_end = .);
    __m_text_end = .;
  } > m_text :text

  __etext = .;

  .data :
  {
    . = ALIGN(4);
    __DATA_RAM = .;
    __data_start__ = .;
    __m_data_start = .;
    *(.rfctrl)
    *(.rfctrl*)
    *(.data)
    *(.data*)
    KEEP(*(.jcr*))
    . = ALIGN(4);
    __data_end__ = .;
  } > m_data :data

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    __START_BSS = .;
    __bss_start__ = .;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    __bss_end__ = .;
    __END_BSS = .;
  } > m_data :data

  .heap (NOLOAD) :
  {
    . = ALIGN(8);
    __end__ = .;
    PROVIDE(end = .);
    __HeapBase = .;
    . += HEAP_SIZE;
    __HeapLimit = .;
  } > m_data :data

  .stack (NOLOAD) :
  {
    . = ALIGN(8);
    . += STACK_SIZE;
    __m_data_end = .;
  } > m_data :data

  __StackTop   = ORIGIN(m_data) + LENGTH(m_data);
  __StackLimit = __StackTop - STACK_SIZE;
  PROVIDE(__stack = __StackTop);

  /* TCMU BootROM boot header reservation (0x2000_0000 .. 0x2000_00FF) */
  .hshake_rsvd (NOLOAD) :
  {
    __m_dtcm_start = .;
    . += 0x100;
  } > m_dtcm_boot :NONE

  /* RFIC calibration table must stay 0 bytes (both payload and ELF footprint) in strict_vlink */
  .cal_tbl (NOLOAD) :
  {
    __rfic_cal_start = .;
    *(.cal_tbl)
    __rfic_cal_end = .;
  } > m_dtcm_cal :NONE

  /* Exclusive 4 KiB TCMU vlink ring window (0x2000_D000 .. 0x2000_DFFF) */
  .vlink_ring (NOLOAD) :
  {
    . = ALIGN(64);
    __vlink_ring_start = .;
    KEEP(*(.vlink_ring))
    KEEP(*(.vlink_ring*))
    . = ALIGN(64);
    __vlink_ring_end = .;
    __m_dtcm_end = .;
  } > m_vlink_ring :NONE

  .ARM.attributes 0 : { *(.ARM.attributes) }

  /* Hard link-time layout & non-overlap proofs */
  ASSERT(__m_text_end <= ORIGIN(m_data), "m_text overlapped m_data")
  ASSERT(__StackTop <= 0x1F81B000, "m_data overlapped legacy HIF/TCML top")
  ASSERT(__StackLimit >= __HeapLimit, "region m_data overflowed with stack and heap")
  ASSERT((__rfic_cal_end - __rfic_cal_start) == 0, "RFIC cal_tbl must be empty in strict_vlink")
  ASSERT(__vlink_ring_start == 0x2000D000, "vlink_ring must start at exact BAR2 TCMU offset 0xD000")
  ASSERT(__vlink_ring_end > __vlink_ring_start, "vlink_ring section must contain g_vlink_region")
  ASSERT(__vlink_ring_end <= 0x2000E000, "vlink_ring exceeded 4 KiB exclusive TCMU window")
  ASSERT(__vlink_ring_end <= ORIGIN(m_dtcm_guard), "vlink_ring overlapped guard page")
  ASSERT(ORIGIN(m_dtcm_guard) + LENGTH(m_dtcm_guard) == ORIGIN(br_data), "guard page must isolate br_data")
}
