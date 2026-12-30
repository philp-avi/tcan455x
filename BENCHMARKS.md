# Performance on an ESP32-S3

Measured on an ESP32-S3 (ESP32-S3-MINI-1U-N8 module) with a TCAN4550 in internal loopback, by
[`can_bench`](https://github.com/philp-avi/tcan455x/tree/main/esp32s3) in the repository. Every frame is both sent and
received over SPI, twice the work of only receiving. The frames have 64 data bytes, a 29-bit ID and bit rate switching,
and the content of each one is checked. Every value is the median of three measurements of 2 seconds.

| Data bit rate | Frames per interrupt | `watermark` | DMA from | API | Frames/s | Of the bus limit | Lost or wrong | Transactions per frame | CPU |
|---:|---:|---:|---|---|---:|---:|---:|---:|---:|
| 2 Mbps | 1 | 0 | every transfer | `Tcan455x` | 2973 | 99.7% | 0 | 8.0 | 73% |
| 2 Mbps | 1 | 0 | every transfer | `split` | 2972 | 99.7% | 0 | 4.8 | 63% |
| 2 Mbps | 4 | 4 | 16 bytes | `Tcan455x` | 2973 | 99.7% | 0 | 2.3 | 19% |
| 2 Mbps | 4 | 4 | 16 bytes | `split` | 2972 | 99.7% | 0 | 2.8 | 28% |
| 2 Mbps | 7 | 7 | 16 bytes | `Tcan455x` | 2976 | 99.8% | 0 | 1.6 | 13% |
| 2 Mbps | 7 | 7 | 16 bytes | `split` | 2971 | 99.6% | 0 | 1.8 | 20% |
| 5 Mbps | 1 | 0 | every transfer | `Tcan455x` | 6037 | 99.6% | 0 | 2.8 | 52% |
| 5 Mbps | 1 | 0 | every transfer | `split` | 6035 | 99.6% | 0 | 2.0 | 57% |
| 5 Mbps | 4 | 4 | 16 bytes | `Tcan455x` | 6039 | 99.6% | 0 | 2.6 | 38% |
| 5 Mbps | 4 | 4 | 16 bytes | `split` | 6034 | 99.6% | 0 | 2.9 | 54% |
| 5 Mbps | 7 | 7 | 16 bytes | `Tcan455x` | 5878 | 97.0% | 0 | 1.7 | 26% |
| 5 Mbps | 7 | 7 | 16 bytes | `split` | 6034 | 99.6% | 0 | 2.5 | 49% |
| 8 Mbps | 1 | 0 | every transfer | `Tcan455x` | 8136 | 99.7% | 0 | 1.4 | 39% |
| 8 Mbps | 1 | 0 | every transfer | `split` | 7390 | 90.5% | 0 | 1.4 | 48% |
| 8 Mbps | 4 | 4 | 16 bytes | `Tcan455x` | 7958 | 97.5% | 0 | 2.4 | 42% |
| 8 Mbps | 4 | 4 | 16 bytes | `split` | 8131 | 99.6% | 0 | 1.7 | 47% |
| 8 Mbps | 7 | 7 | 16 bytes | `Tcan455x` | 5919 | 72.5% | 0 | 1.9 | 28% |
| 8 Mbps | 7 | 7 | 16 bytes | `split` | 8133 | 99.6% | 0 | 1.7 | 47% |

The options that differ:

- **Frames per interrupt:** set by the `watermark` of the RX FIFO, where 0 raises an interrupt for every frame.
- **DMA from:** the shortest SPI transfer that uses DMA, esp-hal's `min_async_transfer_size`. The processor does shorter
  ones itself. This is the better value for each watermark.
- **API:** `split` with queues, or one loop that calls `queue_all`, `take_interrupts` and `receive_all` of `Tcan455x`.

The options that are the same for all:

| Option | Value |
|---|---|
| Arbitration phase | 1 Mbps, sample point at 80% |
| Data phase | Sample point at 75%, or the nearest possible |
| RX FIFO 0 | 14 elements of 64 bytes, with a `Timeout` of 8000 bit times |
| TX buffers | 14 shared ones of 64 bytes, `TxOrder::Fifo` |
| Transfer buffer | `with_buffer::<1012>()` |
| Queues of `split` | 14 frames to send and 16 received ones |
| SPI | 16 MHz, asynchronous with DMA |
| Processor | ESP32-S3 at 240 MHz, one core, Embassy executor of esp-rtos |
| Flash | 80 MHz, DIO |
| Code in RAM | The busiest code, using `examples/esp32s3_ram.x`, and esp-hal's SPI driver |
| Compiler | `opt-level = "s"`, `lto = "fat"`, `codegen-units = 1` |

- The bus limits are 2982, 6061 and 8164 frames/s at 2, 5 and 8 Mbps.
- CPU is the share of time in which an idle task did not get to run. It includes making and checking the frames.
- Expect some variation between programs. The driver in a larger one, with the same code in RAM, took up to 11 percentage
  points less processor time and reached 98% in the slower setup with `split` at 8 Mbps.
- The loop without queues only sends after it has received. At 8 Mbps and 7 frames per interrupt, that leaves the bus idle
  for part of the time. No frame is lost.
