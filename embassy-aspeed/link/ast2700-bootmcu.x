/*
 * AST2700 BootMCU (A1) memory layout for riscv-rt.
 *
 * Execution model:
 *   ROM copies FMC binary from SPI flash into GSRAM (SRAM) at 0x14B80A00,
 *   then jumps to the entry point.  Everything — code, read-only data,
 *   mutable data, BSS, stack — lives in SRAM.  SDRAM (0x80000000) is
 *   NOT available until the BootMCU performs DRAM training.
 *
 * SRAM layout (GSRAM, 256 KB total at 0x14B80000):
 *   0x14B80000–0x14B809FF  (2560 bytes)  Reserved — ROM places ASTH header here
 *   0x14B80A00–0x14BAF7FF  (~187.5 KB)   FMC binary: .text + .rodata + .data +
 *                                         .bss + heap + stack
 *
 * Other memory available before DRAM training:
 *   0x10000000  ECC SRAM, 128 KB (usable for DMA buffers, heap expansion)
 *   0x20000000  SPI flash XIP window, 512 MB (read-only, prebuilt binaries)
 *
 * Stack: riscv-rt places SP at end of REGION_STACK = 0x14BAF800.
 */

MEMORY {
    /*
     * GSRAM: all code and data lives here.
     *
     * Origin = 0x14B80A00: first 0xA00 bytes are the ASTH header placed by ROM.
     * Length = 0x2EE00: ends at 0x14BAF800. The top of the 256 KB is reserved.
     */
    SRAM (rwx) : ORIGIN = 0x14B80A00, LENGTH = 0x2EE00
}

/*
 * riscv-rt REGION_ALIAS — everything in SRAM.
 *
 * With all regions mapped to SRAM, riscv-rt's .data copy is a no-op
 * (LMA = VMA), .bss zeroing is fast, and all runtime accesses are at
 * full SRAM speed.  No SDRAM dependency.
 */
REGION_ALIAS("REGION_TEXT",   SRAM);
REGION_ALIAS("REGION_RODATA", SRAM);
REGION_ALIAS("REGION_DATA",   SRAM);
REGION_ALIAS("REGION_BSS",    SRAM);
REGION_ALIAS("REGION_HEAP",   SRAM);
REGION_ALIAS("REGION_STACK",  SRAM);
