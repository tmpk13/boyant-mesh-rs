/* STM32WLE5JC: 256 KB of flash in 128 pages of 2 KB, 64 KB of SRAM.
 *
 * The application gets pages 0 to 107. The rest is data the firmware
 * writes itself, and the linker must never place code there:
 *   pages 108, 109  0x08036000  config, two copies written alternately
 *   pages 110, 111  0x08037000  cutdown key and command counter, two copies
 *   pages 112..127  0x08038000  event log ring, 512 records of 64 bytes
 * The addresses are also in boyant_proto::flashmap, which a host test
 * checks against this file.
 */
MEMORY
{
    FLASH   : ORIGIN = 0x08000000, LENGTH = 216K
    RAM     : ORIGIN = 0x20000000, LENGTH = 64K - 256
    /* The ground role's uplink mailbox, written over SWD (ground.rs).
     * Kept out of RAM, so the stack, which starts at the top of RAM and
     * grows down, never reaches it; nothing is linked here. */
    MAILBOX : ORIGIN = 0x2000FF00, LENGTH = 256
}
