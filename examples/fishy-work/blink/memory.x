MEMORY
{
  /* App slot: 0x0800_6000..0x0801_C000 (88 KiB) */
  FLASH : ORIGIN = 0x08006000, LENGTH = 88K
  /* Reserve top 48 bytes for boot-loop guard (0x2000_7FD0) + mailbox (0x2000_7FE0) */
  RAM   : ORIGIN = 0x20000000, LENGTH = 32K - 48
}
