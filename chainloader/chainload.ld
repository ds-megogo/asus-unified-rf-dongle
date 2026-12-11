MEMORY
{
    FLASH (rx) : ORIGIN = 0x0000C000, LENGTH = 0x10000
}

SECTIONS
{
    .text : {
        KEEP(*(.vectors))
        *(.text*)
    } > FLASH
}
