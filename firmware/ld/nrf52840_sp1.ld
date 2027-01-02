/*
 * dub+special SP-1 Bare-Metal Linker Script for Nordic nRF52840
 *
 * Flash Map (1024 KB total):
 *   0x00000000 .. 0x0001FFFF : 128 KB  Native T1+T4 USB Bootloader (PRESERVED)
 *   0x00020000 .. 0x000F6FFF : 860 KB  Application FLASH (this image)
 *   0x000F7000 .. 0x000FEFFF :  32 KB  NVS storage_partition (8 x 4 KB pages)
 *   0x000FF000 .. 0x000FFFFF :   4 KB  Reserved
 *
 * RAM Map (256 KB total):
 *   0x20000000 .. 0x2003FFFF : 256 KB  SRAM (.data, .bss, heap, stack)
 *
 * IMPORTANT: No .uicr loadable section is emitted into the output binary.
 * UICR->NFCPINS is updated safely at runtime via NVMC only if bit 0 is set.
 */

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00020000, LENGTH = 0x000D7000
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 0x00040000
}

ENTRY(Reset_Handler)

__flash_start   = ORIGIN(FLASH);
__flash_end     = ORIGIN(FLASH) + LENGTH(FLASH);
__storage_start = 0x000F7000;
__storage_end   = 0x000FF000;
__ram_start     = ORIGIN(RAM);
__ram_end       = ORIGIN(RAM) + LENGTH(RAM);

_estack         = ORIGIN(RAM) + LENGTH(RAM);
__StackTop      = _estack;
__stack_size    = 0x4000; /* 16 KB main stack budget */
__StackLimit    = __StackTop - __stack_size;

SECTIONS
{
    .isr_vector : ALIGN(256)
    {
        __isr_vector_start = .;
        KEEP(*(.isr_vector))
        __isr_vector_end = .;
    } > FLASH

    .text : ALIGN(4)
    {
        . = ALIGN(32);
        __sp1_dsp_hot_start = .;
        *(.text.sp1_dsp_hot*)
        __sp1_dsp_hot_end = .;
        *(.text*)
        *(.rodata*)

        KEEP(*(.init))
        KEEP(*(.fini))

        . = ALIGN(4);
        __preinit_array_start = .;
        KEEP(*(.preinit_array*))
        __preinit_array_end = .;

        . = ALIGN(4);
        __init_array_start = .;
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        __init_array_end = .;

        . = ALIGN(4);
        __fini_array_start = .;
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array*))
        __fini_array_end = .;

        . = ALIGN(4);
        __etext = .;
    } > FLASH

    .ARM.exidx : ALIGN(4)
    {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > FLASH

    _sidata = LOADADDR(.data);

    .data : ALIGN(4)
    {
        __data_start__ = .;
        _sdata = .;
        *(.data*)
        *(.ramfunc*)
        . = ALIGN(4);
        _edata = .;
        __data_end__ = .;
    } > RAM AT > FLASH

    .bss (NOLOAD) : ALIGN(4)
    {
        __bss_start__ = .;
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = .;
    } > RAM

    /* Retained across warm resets (WDT / HardFault / NVIC_SystemReset) */
    .noinit (NOLOAD) : ALIGN(4)
    {
        __noinit_start__ = .;
        *(.noinit*)
        . = ALIGN(4);
        __noinit_end__ = .;
    } > RAM

    .heap (NOLOAD) : ALIGN(8)
    {
        _end = .;
        end = .;
        __heap_start = .;
        . = ALIGN(8);
        __heap_end = .;
    } > RAM

    /* Ensure static RAM + stack stays within 256 KB SRAM */
    ASSERT(__heap_end <= __StackLimit, "SRAM overflow: static data + bss collides with 16 KB stack")
    ASSERT(LOADADDR(.data) + SIZEOF(.data) <= __flash_end, "FLASH overflow: image exceeds 860 KB app partition (0x000F7000)")

    /DISCARD/ :
    {
        *(.uicr*)
        *(.ARM.attributes*)
        *(.comment*)
        *(.note*)
    }
}
