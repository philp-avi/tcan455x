/* As linkall.x of esp-bootloader-esp-idf, but the busiest CAN and SPI functions run from RAM, not from flash. Together
   with the rest they do not fit in the instruction cache, which costs a lot of time at high CAN data rates.

   The names are parts of mangled Rust names. One that no longer matches makes the program slower, but not wrong: see the
   size of .rwtext.can. */
INCLUDE "esp_hal_config.x"
INCLUDE "memory.x"
INCLUDE "alias.x"

SECTIONS {
  .rwtext.can : ALIGN(4) {
    /* tcan455x */
    *(.literal.*8tcan455x*7receive* .text.*8tcan455x*7receive*)
    *(.literal.*8tcan455x*10drain_fifo* .text.*8tcan455x*10drain_fifo*)
    *(.literal.*8tcan455x*10queue_from* .text.*8tcan455x*10queue_from*)
    *(.literal.*8tcan455x*11next_buffer* .text.*8tcan455x*11next_buffer*)
    *(.literal.*8tcan455x*11read_buffer* .text.*8tcan455x*11read_buffer*)
    *(.literal.*8tcan455x*11read_unread* .text.*8tcan455x*11read_unread*)
    *(.literal.*8tcan455x*11send_queued* .text.*8tcan455x*11send_queued*)
    *(.literal.*8tcan455x*12write_buffer* .text.*8tcan455x*12write_buffer*)
    *(.literal.*8tcan455x*13receive_up_to* .text.*8tcan455x*13receive_up_to*)
    *(.literal.*8tcan455x*15take_interrupts* .text.*8tcan455x*15take_interrupts*)
    *(.literal.*8tcan455x*18service_interrupts* .text.*8tcan455x*18service_interrupts*)
    *(.literal.*8tcan455x*21handle_can_interrupts* .text.*8tcan455x*21handle_can_interrupts*)
    *(.literal.*8tcan455x*6decode* .text.*8tcan455x*6decode*)
    *(.literal.*8tcan455x*6encode* .text.*8tcan455x*6encode*)
    /* SPI and DMA */
    *(.literal.*9SpiDevice11transaction* .text.*9SpiDevice11transaction*)
    *(.literal.*7esp_hal3spi6master3dma* .text.*7esp_hal3spi6master3dma*)
    *(.literal.*7esp_hal3dma6engine* .text.*7esp_hal3dma6engine*)
    *(.literal.*7esp_hal3dma7buffers* .text.*7esp_hal3dma7buffers*)
    . = ALIGN(4);
  } > RWTEXT
}
/* Without this, the next INSERT in the included scripts moves the section too */
INSERT BEFORE .rwtext;

INCLUDE "esp32s3.x"
INCLUDE "hal-defaults.x"
INCLUDE "esp_idf_boot.x"

/* The data comes after _rwtext_end, in the same RAM */
ASSERT(SIZEOF(.rwtext.can) > 0, "esp32s3_ram.x: no function matches");
ASSERT(ADDR(.rwtext.can) + SIZEOF(.rwtext.can) <= _rwtext_end, "esp32s3_ram.x: .rwtext.can overlaps the data");
