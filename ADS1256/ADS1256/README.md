# STM32 ADS1256 datalogger

This note describes behavior implemented in the firmware under this directory. The separate Python GUI is not present here, so its behavior is outside scope.

## Architecture and data flow

`Core/Src/main.c` initializes the LCD, SD/FAT filesystem (SPI2), USB CDC, internal ADC with DMA, ADS1256 (SPI1), and GPS receiver (USART1). Its foreground loop handles USB commands, ADC DMA completions, ADS1256 state changes, completed sample buffers, GPS sentences, and display updates.

The ADS1256 DRDY EXTI callback in `Core/Src/stm32f1xx_it.c` reads each three-byte conversion over SPI, sign-extends the 24-bit sample to `int32_t`, and fills one of two `AdcDataArrayStruct` buffers. When a buffer reaches `bufferSizes[sps_index]`, it marks the buffer ready and switches buffers. The main loop keeps that buffer reserved while transmitting it (when `INIT:ELOG` is enabled) and/or writing it to SD (when logging is enabled and GPS time is valid). If the foreground consumer is still using a completed buffer when the other buffer fills, that newly completed block is dropped and counted; cumulative losses are reported over SWV/ITM. This makes overload visible but does not guarantee lossless acquisition.

`startSampling()` in `main.c` selects differential input AIN1-AIN0 and starts continuous conversion via `setGain()`. `config_channels` is used for display, configuration, and file metadata; acquisition currently still selects AIN1-AIN0.

`INIT:DLOG` arms SD logging. `writeArrayToFile()` starts recording at second zero of an even-numbered minute, with valid GPS time. It creates date directories containing `HHMM.txt` metadata and `HHMM.bin` sample data. Metadata includes start date/time, epoch, sample rate, channel count, and gain. Binary records consist of the raw `AdcDataArrayStruct` header followed by `length` samples.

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

Important calls: `setupADS1256()` resets/configures/calibrates the ADC; `setChannel()` writes and verifies the input multiplexer; `setGain()` applies data rate and PGA, calibrates, and restarts continuous reads; `stopSampling()` stops continuous reads. `calculate_average()` converts mean ADC code to microvolts for the LCD; `concatenateToInt32()` sign-extends a sample. `HAL_GPIO_EXTI_Callback()` captures ADS1256 samples; `transmitArrayOverUSB()` passes a completed buffer to CDC. `readWriteConfigFile()` loads/saves `config.txt`; `writeArrayToFile()` writes buffers to FATFS.

## USB CDC commands

USB is a CDC virtual COM port. Each CDC OUT callback sets `usb_received`; the foreground loop interprets the received bytes as one NUL-terminated command string. The implementation does not assemble commands across callbacks or define a line-ending convention. Send short ASCII commands without a trailing newline; query detection checks the final character for `?`. There are no command acknowledgments unless noted.

| Command | Implemented behavior |
| --- | --- |
| `*RST` | Requests MCU reset; code matches the first four bytes. |
| `INIT:DLOG` | Sets SD state to enabled; recording still requires a usable filesystem and GPS time, and starts at an even-minute boundary. |
| `ABOR:DLOG` | Sets SD state to its initial state, disabling logging. |
| `INIT:ELOG` / `ABOR:ELOG` | Enable / disable transmission of completed buffers over USB. |
| `CONF:CHAN?` | Replies with `config_channels` as ASCII decimal digits, without line ending. |
| `CONF:CHAN N` | Parses `N` into `config_channels` and sets ADS state to reinitialize. It does not change the selected AIN1-AIN0 pair. |
| `CONF:SPS?` | Replies with current sample rate as ASCII decimal digits, without line ending. |
| `CONF:SPS N` | Selects a supported rate and buffer length, then sets ADS state to reinitialize. Unsupported values fall back to 100 SPS. |

Command names use prefix comparisons. `CONF:*` queries are distinguished by a final `?`; set forms use `sscanf()`. Do not append CR/LF to a query, as it would no longer end in `?`.

### Sample-buffer USB data

With `INIT:ELOG` active, each completed buffer is sent as binary, not text. The 12-byte header is defined by `Core/Inc/stm32f1xx_it.h`:

| Offset | Type | Field |
| ---: | --- | --- |
| 0 | `uint16_t` | `length` (following sample count) |
| 2 | `uint16_t` | `sps` |
| 4 | `uint32_t` | `epochtime` |
| 8 | `uint8_t` | `gain` |
| 9 | `uint8_t` | `channel` |
| 10 | `uint16_t` | `res16` |
| 12 | `int32_t[length]` | signed ADS1256 samples |

The raw structure is little-endian on STM32F103. The firmware transmits `12 + 4 * length` bytes; `length` is at most 125 (512 bytes total, matching `APP_TX_DATA_SIZE`). Samples are sign-extended ADC codes, not engineering units. `epochtime` is assigned before either USB transmission or SD writing. A valid GPS clock supplies the epoch; without valid GPS time the header field is zero. CDC transmit copies each packet into its dedicated 512-byte buffer before starting the asynchronous transfer. A CDC-busy or failed transmission drops that USB block and increments a cumulative SWV/ITM counter.

The two query commands are the only textual replies. During USB startup, `main()` periodically attempts to transmit the ADS1256 status byte until a transmit succeeds; this one-byte binary probe is not a command response. CDC line-coding/control-line requests have no application-specific handling.

## Supported rates and buffer sizes

Rates come from `sps[]` in `Core/Src/ads1256.c`; buffer sizes come from `bufferSizes[]` in `Core/Src/stm32f1xx_it.c`. There is a source naming inconsistency at the lowest rate: the command/configuration value is `2`, while the ADS1256 register enum and buffer-size comment label it 2.5 SPS; confirm the hardware rate before relying on that label.

| SPS | Samples per buffer |
| ---: | ---: |
| 2 (enum/comment says 2.5), 5 | 5 |
| 10 | 10 |
| 15 | 15 |
| 25 | 25 |
| 30 | 15 |
| 50 | 25 |
| 60 | 30 |
| 100 | 50 |
| 500, 1,000, 2,000, 3,750, 7,500, 15,000, 30,000 | 125 |

The USB sample stream has no text marker, checksum, per-sample timestamp, or explicit protocol version. A host must read the fixed header and then exactly `length` 32-bit samples. These details describe the current code, not a separately specified host protocol.
