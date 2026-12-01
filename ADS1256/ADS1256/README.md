# STM32 ADS1256 datalogger

This note describes behavior implemented in the firmware under this directory. The separate Python GUI is not present here, so its behavior is outside scope.

## Architecture and data flow

`Core/Src/main.c` initializes the LCD, SD/FAT filesystem (SPI2), USB CDC, internal ADC with DMA, ADS1256 (SPI1), and GPS receiver (USART1). Its foreground loop handles USB commands, ADC DMA completions, ADS1256 state changes, completed sample buffers, GPS sentences, and display updates.

The ADS1256 DRDY EXTI callback in `Core/Src/stm32f1xx_it.c` reads each three-byte conversion over SPI, sign-extends the 24-bit sample to `int32_t`, and fills one of two `AdcDataArrayStruct` buffers. A buffer length counts time frames per channel; interleaved data is sample-major. If the foreground consumer is still using a completed buffer when the other buffer fills, that newly completed block is dropped and counted; cumulative losses are reported over SWV/ITM. This makes overload visible but does not guarantee lossless acquisition.

`startSampling()` starts on X and scans differential inputs in this fixed order: X = AIN1-AIN0, Y = AIN3-AIN2, Z = AIN5-AIN4, A = AIN7-AIN6. On each falling-edge DRDY, `HAL_GPIO_EXTI_Callback()` reads the just-completed conversion over SPI and stores it in the current interleaved channel slot, then calls `setChannelForScan()` for the next pair. That function sends SDATAC, writes the MUX register, sends SYNC, waits beyond the ADS1256's required SYNC-to-WAKEUP interval, then sends WAKEUP/RDATAC; the next DRDY signals the next conversion. A single PGA gain is shared across every channel. The rotary UI selects 1, 2, or 4 channels; rate choices are capped at 30 kSPS, 2 kSPS, or 1 kSPS respectively.

`INIT:DLOG` arms SD logging. `writeArrayToFile()` starts recording at second zero of an even-numbered minute, with valid GPS time. It creates date directories containing `HHMM.txt` metadata and `HHMM.bin` sample data. Metadata includes start date/time, epoch, sample rate, channel count, and gain. Binary records consist of the raw `AdcDataArrayStruct` header followed by `length * channel` samples.

GPS input is received bytewise by UART interrupt. `parse_nmea_minmea()` parses complete NMEA sentences; the main loop accepts valid ZDA date/time for logging. `datetime_to_epoch()` converts time for buffer metadata. Internal ADC/DMA measures MCU supply and other ADC inputs for display, separately from ADS1256 acquisition.

## Key source files and calls

| Source | Role |
| --- | --- |
| `Core/Src/main.c` | Startup, foreground state machine, USB commands, and routing completed buffers to USB/SD. |
| `Core/Src/ads1256.c`, `Core/Inc/ads1256.h` | ADS1256 SPI commands/registers, setup, input/rate/gain configuration, and signed sample conversion. |
| `Core/Inc/stm32f1xx_it.h`, `Core/Src/stm32f1xx_it.c` | `AdcDataArrayStruct`, buffer sizes, interrupt callbacks, and USB buffer transmission. |
| `USB_DEVICE/App/usbd_cdc_if.c` | USB CDC receive callback and `CDC_Transmit_FS()`. |
| `Core/Src/file.c` | Config-file access, SD usage, and `writeArrayToFile()`. |
| `Core/Src/gps.c`, `Core/Src/minmea.c` | NMEA parsing and date/time conversion. |
| `Core/Src/displays.c`, `Core/Src/lcd.c` | LCD display and encoder/button UI. |

Important calls: `setupADS1256()` resets/configures/calibrates the ADC; `setChannel()` sets/verifies the initial pair; `setChannelForScan()` writes the next pair's MUX after each DRDY sample; `setGain()` applies data rate and PGA, calibrates, and restarts continuous reads; `stopSampling()` stops continuous reads. `calculate_average()` converts mean ADC code to microvolts for the LCD; `concatenateToInt32()` sign-extends a sample. `HAL_GPIO_EXTI_Callback()` captures ADS1256 samples; `transmitArrayOverUSB()` passes a completed buffer to CDC. `readWriteConfigFile()` loads/saves `config.txt`; `writeArrayToFile()` writes buffers to FATFS.

## USB CDC commands

USB is a CDC virtual COM port. Each CDC OUT packet is queued and interpreted as one NUL-terminated command; the implementation does not assemble commands across packets. Setter commands may include a trailing CR/LF, but queries must end in `?` with no line ending. Setter acknowledgments are sent only over ITM/SWV; textual CDC replies are limited to queries unless noted.

| Command | Implemented behavior |
| --- | --- |
| `*RST` | Requests MCU reset; code matches the first four bytes. |
| `INIT:DLOG` | Sets SD state to enabled; recording still requires a usable filesystem and GPS time, and starts at an even-minute boundary. |
| `ABOR:DLOG` | Sets SD state to its initial state, disabling logging. |
| `INIT:ELOG` / `ABOR:ELOG` | Enable / disable transmission of completed buffers over USB. |
| `CONF:CHAN?` | Replies with `config_channels` as ASCII decimal digits, without line ending. |
| `CONF:CHAN N` | Selects 1, 2, or 4 differential channels and reinitializes acquisition. |
| `CONF:SPS?` | Replies with the current aggregate ADS1256 rate as ASCII text, without line ending (`2.5` at the lowest rate). |
| `CONF:SPS N` | Selects a supported ADS1256 output rate, then reinitializes acquisition. `2.5` is accepted and reported exactly; legacy `2` also selects the 2.5 SPS datasheet rate. Requests above the channel-count cap are limited to that cap. |
| `CONF:RANGE?` | Replies with the selected bipolar full-scale range in millivolts, without line ending. |
| `CONF:RANGE N` | Selects one supported range (`5000`, `2500`, `1250`, `625`, `312`, `156`, or `78` mV) and reinitializes the ADC. |

Command names use prefix comparisons. `CONF:*` queries are distinguished by a final `?`; set forms use `sscanf()`. Do not append CR/LF to a query, as it would no longer end in `?`.

CDC OUT packets up to 20 bytes are copied into a three-packet queue before the 64-byte USB receive buffer is reused. This preserves the CHAN/SPS/RANGE burst while the foreground loop is blocked reinitializing the ADC; queue overflow or oversized packets are counted and reported over ITM/SWV. As before, each USB packet is interpreted as one command.

The `RANGE` value is the bipolar input full-scale magnitude (for example, `5000` means ±5.000 V); it maps to the ADS1256 shared PGA gains 1, 2, 4, 8, 16, 32, and 64 respectively. The board's ADS1256 CS is tied low and is not controlled by the MCU; SPI1 uses software NSS. LCD RS remains on PA4.

PB0 and PB1 are tied to the same ADS1256 DRDY net. PB0 is configured as the EXTI0 interrupt source, and PB1 is explicitly configured as an input for conversion/calibration polling. During each multichannel scan, the firmware reads back the MUX register after writing it and treats a mismatch as an ADC error. Expected MUX values are X `0x10`, Y `0x32`, Z `0x54`, and A `0x76`; readback confirms the register value, not the physical analog wiring.

### Sample-buffer USB data

With `INIT:ELOG` active, each completed buffer is sent as binary, not text. The 12-byte header is defined by `Core/Inc/stm32f1xx_it.h`:

| Offset | Type | Field |
| ---: | --- | --- |
| 0 | `uint16_t` | `length` (time frames per channel) |
| 2 | `uint16_t` | `sps` (ADC aggregate output rate; `0xFFFF` means 2.5 SPS) |
| 4 | `uint32_t` | `epochtime` |
| 8 | `uint8_t` | `gain` |
| 9 | `uint8_t` | `channel` (channel count) |
| 10 | `uint16_t` | `res16` |
| 12 | `int32_t[length * channel]` | signed ADS1256 samples |

The raw structure is little-endian on STM32F103. Payload samples are sample-major interleaved in the fixed channel order above (for example, two-channel records are `X0,Y0,X1,Y1,...`). The ADC output rate in the header/metadata is the aggregate conversion rate across channels; each channel's effective rate is `sps / channel`. `length * channel` is at most 125, so the firmware writes/transmits `12 + 4 * length * channel` bytes (maximum 512 bytes, matching `APP_TX_DATA_SIZE`). Samples are sign-extended ADC codes, not engineering units. `epochtime` is assigned before either USB transmission or SD writing. A valid GPS clock supplies the epoch; without valid GPS time the header field is zero. CDC transmit copies each packet into its dedicated 512-byte buffer before starting the asynchronous transfer. A CDC-busy or failed transmission drops that USB block and increments a cumulative SWV/ITM counter.

New SD-session metadata also includes `channel_order` (`X`, `X,Y`, or `X,Y,Z,A`) and `sps_semantics=ADC conversions per second across all channels`. `ch1_gain` is the shared PGA gain for every channel.

The two query commands are the only textual replies. During USB startup, `main()` periodically attempts to transmit the ADS1256 status byte until a transmit succeeds; this one-byte binary probe is not a command response. CDC line-coding/control-line requests have no application-specific handling.

## Supported rates and buffer sizes

Rates come from `sps[]` in `Core/Src/ads1256.c`; buffer sizes come from `bufferSizes[]` in `Core/Src/stm32f1xx_it.c` and are reduced as needed so the interleaved payload fits the 125-sample array. The lowest option is 2.5 SPS as specified by the ADS1256 datasheet. The binary header uses the reserved `0xFFFF` value to encode 2.5 without rounding; text configuration and metadata spell it `2.5`. Old text configs containing `sps=2` remain accepted as 2.5.

| Channels | Maximum aggregate ADS1256 rate |
| ---: | ---: |
| 1 | 30,000 SPS |
| 2 | 2,000 SPS |
| 4 | 1,000 SPS |

The USB sample stream has no text marker, checksum, per-sample timestamp, or explicit protocol version. A host must read the fixed 12-byte header and then exactly `length * channel` 32-bit samples. These details describe the current code, not a separately specified host protocol.

## Release RAM budget

The Release configuration leaves newlib-nano float `printf` support disabled because this firmware has no floating-point format specifiers. Forcing `-u _printf_float` pulls in `__global_locale` (364 bytes with the current toolchain), leaving the pre-queue Release build with only 24 bytes to spare. The USB command queue adds 124 bytes beyond the old mailbox, which explains the subsequent 96-byte overflow. Keep the existing 512-byte heap and 1,024-byte stack reserves unchanged. If float formatting is added later, re-evaluate the RAM budget before enabling the linker option.
