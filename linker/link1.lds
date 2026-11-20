OUTPUT_ARCH("riscv")
ENTRY(_start)

MEMORY
{
  ram (rwx) : ORIGIN = 0x202000, LENGTH = 256K
}

/* Keep executable and writable ELF segments distinct. The target executes
 * from SRAM, but a correct ELF layout makes loader and size checks reliable. */
PHDRS
{
  text PT_LOAD FLAGS(5); /* read + execute */
  data PT_LOAD FLAGS(6); /* read + write */
}

SECTIONS
{
  __stack_size = 8K;
  __heap_size = 8K;

  .init :
  {
    KEEP(*(SORT_NONE(.init)))
  } >ram AT>ram :text

  .text :
  {
    *(.text.unlikely .text.unlikely.*)
    *(.text.startup .text.startup.*)
    *(.text .text.*)
    *(.gnu.linkonce.t.*)
  } >ram AT>ram :text

  .fini :
  {
    KEEP(*(SORT_NONE(.fini)))
  } >ram AT>ram :text

  PROVIDE(__etext = .);
  PROVIDE(_etext = .);
  PROVIDE(etext = .);

  .rodata :
  {
    *(.rdata)
    *(.rodata .rodata.*)
    *(.gnu.linkonce.r.*)
  } >ram AT>ram :text

  . = ALIGN(4);

  .preinit_array :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } >ram AT>ram :data

  .init_array :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*) SORT_BY_INIT_PRIORITY(.ctors.*)))
    KEEP(*(.init_array EXCLUDE_FILE(*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o) .ctors))
    PROVIDE_HIDDEN(__init_array_end = .);
  } >ram AT>ram :data

  .fini_array :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT_BY_INIT_PRIORITY(.fini_array.*) SORT_BY_INIT_PRIORITY(.dtors.*)))
    KEEP(*(.fini_array EXCLUDE_FILE(*crtbegin.o *crtbegin?.o *crtend.o *crtend?.o) .dtors))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } >ram AT>ram :data

  .ctors :
  {
    KEEP(*crtbegin.o(.ctors))
    KEEP(*crtbegin?.o(.ctors))
    KEEP(*(EXCLUDE_FILE(*crtend.o *crtend?.o) .ctors))
    KEEP(*(SORT(.ctors.*)))
    KEEP(*(.ctors))
  } >ram AT>ram :data

  .dtors :
  {
    KEEP(*crtbegin.o(.dtors))
    KEEP(*crtbegin?.o(.dtors))
    KEEP(*(EXCLUDE_FILE(*crtend.o *crtend?.o) .dtors))
    KEEP(*(SORT(.dtors.*)))
    KEEP(*(.dtors))
  } >ram AT>ram :data

  .lalign :
  {
    . = ALIGN(4);
    PROVIDE(_data_lma = .);
  } >ram AT>ram :data

  .dalign :
  {
    . = ALIGN(4);
    PROVIDE(_data = .);
  } >ram AT>ram :data

  .data :
  {
    *(.data .data.*)
    *(.gnu.linkonce.d.*)
  } >ram AT>ram :data

  .srodata :
  {
    PROVIDE(_gp = . + 0x800);
    *(.srodata.cst16)
    *(.srodata.cst8)
    *(.srodata.cst4)
    *(.srodata.cst2)
    *(.srodata .srodata.*)
  } >ram AT>ram :data

  .sdata :
  {
    *(.sdata .sdata.*)
    *(.gnu.linkonce.s.*)
  } >ram AT>ram :data

  . = ALIGN(4);
  PROVIDE(_edata = .);
  PROVIDE(edata = .);
  PROVIDE(_fbss = .);
  PROVIDE(__bss_start = .);

  .bss (NOLOAD) :
  {
    *(.sbss*)
    *(.gnu.linkonce.sb.*)
    *(.bss .bss.*)
    *(.gnu.linkonce.b.*)
    *(COMMON)
    . = ALIGN(4);
  } >ram :data

  /* These sections consume real address space so the linker detects overlap.
   * _end remains the first heap byte and therefore the end of startup BSS clear. */
  .heap (NOLOAD) :
  {
    . = ALIGN(16);
    PROVIDE(_end = .);
    PROVIDE(end = .);
    PROVIDE(_heap_start = .);
    . += __heap_size;
    . = ALIGN(16);
    PROVIDE(_heap_end = .);
  } >ram :data

  .stack (NOLOAD) :
  {
    . = ALIGN(16);
    PROVIDE(_stack_bottom = .);
    . += __stack_size;
    . = ALIGN(16);
    PROVIDE(_sp = .);
    PROVIDE(_stack_top = .);
  } >ram :data

  PROVIDE(_ram_end = ORIGIN(ram) + LENGTH(ram));

  ASSERT((_sp & 0xF) == 0, "RISC-V stack is not 16-byte aligned")
  ASSERT(_sp <= ORIGIN(ram) + LENGTH(ram), "Firmware, heap, and stack exceed SRAM")
}
