#include "main.h"
#include "fatfs.h"
#include "core_cm3.h"  // Adjust based on your system
#include "ads1256.h"
#include "lcd.h"
#include "stdio.h"
#include "file.h"
#include "gps.h"
#include "displays.h"
#include "minmea.h"

ADS_states ADS_state = ADS_INIT;
uint8_t config_channels=1;
USBD_StatusTypeDef USB_state = USBD_BUSY;	//initialize with NOK at beginning
SD_states SD_state = SD_INIT;
GPS_states GPS_state = GPS_INIT;

IWDG_HandleTypeDef hiwdg;
SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef huart1;
TIM_HandleTypeDef htim4;

uint32_t vdda, c0, c1, c2, c3;

static ADS_states startSampling(void){
	// X = AIN1 - AIN0; subsequent scan pairs are AIN3-AIN2, AIN5-AIN4, AIN7-AIN6.
	// test if communication to ADC works (read by register)
	if (setChannel(1,0)){	//if not succeeded
		return ADS_ERROR;
	}
	configureAdcCapture(config_channels, sps_index, pga[pga_index]);

	setGain(getSPSRegValue(sps[sps_index]), pga_const[pga_index]);

	HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 7);
	HAL_NVIC_EnableIRQ(EXTI0_IRQn); //enable DRDY interrupt
	return ADS_READY; //for success
}


int main(void){
	uint32_t percent, total;
	static uint32_t timer_USB, timer_intADC, timer_ADS, timer_update, timer_reboot;
	static uint8_t nmea_valid;
	static dateTimeStruct startdT;
	static uint8_t sat_in_view;
	static uint32_t reported_adc_dropped_buffers;
	static uint32_t usb_dropped_buffers;
	static uint32_t reported_usb_dropped_buffers;
	static uint8_t reported_scan_mux_error;
	static uint32_t reported_usb_rx_dropped_packets;
	char str[64];
	uint16_t intADCraw[5];
	enum display_pages {ADS, INTADC} display_page = ADS;
	char cmd_str[CDC_COMMAND_MAX_SIZE + 1U];
	char query_str[21];
	uint16_t cmd_length;
	static int elog = 0;	//indicates whether data is transmitted to host over USB. Initiated by command INIT:ELOG


	HAL_Init();
	SystemClock_Config();
	ITM_Init();
	MX_GPIO_Init();

	HAL_Delay(500);

	Lcd_PortType ports[] = {GPIOB, GPIOB, GPIOB, GPIOB};
	Lcd_PinType pins[] = {GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_8, GPIO_PIN_9};
	lcd = lcd_create(ports, pins, GPIOA, GPIO_PIN_4, GPIOC, GPIO_PIN_13, LCD_4_BIT_MODE);
	lcd_clear(&lcd);
	snprintf(str,sizeof(str),"24-bit data logger");
	ITM_SendString(str);
	ITM_SendString("\n");
	ITM_SendString(str);
	ITM_SendString("\n");
	lcd_line(&lcd, str);

	snprintf(str,sizeof(str),"Piri Daniel 2025");
	ITM_SendString(str);
	ITM_SendString("\n");
	lcd_cursor(&lcd, 1, 0);
	lcd_line(&lcd, str);

	lcd_cursor(&lcd, 2, 0);
	if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST))
		lcd_line(&lcd, "watchdog");
	if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))
		lcd_line(&lcd, "software");
	if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))
		lcd_line(&lcd, "POR/PDR");
	if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST))
		lcd_line(&lcd, "low power");
	/*if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))
		lcd_line(&lcd, "RESET "); */
	__HAL_RCC_CLEAR_RESET_FLAGS();

	HAL_Delay(5000);

	MX_SPI2_Init(&hspi2);	//interface to SD-card
	HAL_Delay(100);
	MX_FATFS_Init();
	HAL_Delay(5000);
	MX_TIM4_Init(&htim4);

	lcd_cursor(&lcd, 3, 0);
	// mount SD card and display usage at start screen
	FRESULT fres = FR_DISK_ERR;// = f_mount(&FatFs, "", 1);
	for (int i = 0; i < 5 && fres != FR_OK; i++) {
	    HAL_Delay(500);
	    fres = f_mount(&FatFs, "", 1);
	    if (fres != FR_OK){
	    	print_fresult(fres, str);
	    	lcd_line(&lcd, str);
		}
	}
	if (fres != FR_OK) {
		// will return FR_NOT_READY: The physical drive cannot work   if no SD card inserted
		// returns FR_NO_FILESYSTEM: There is no valid PRIMARY formatted FAT32 partition on the SD card
		print_fresult(fres, str);
		lcd_line(&lcd, str);
		SD_state = SD_FSERROR;
	} else {
		// Increase SPI speed after init
		//hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8; // ~9 MHz
		//HAL_SPI_Init(&hspi2);

		fres = checkSDusage(&percent, &total);
		if (fres != FR_OK){
			print_fresult(fres, str);
			lcd_line(&lcd, str);
			SD_state = SD_FSERROR;
		} else {
			snprintf(str, 20, "SD:%2lu%% used of %luGB", percent, total);
			lcd_line(&lcd, str);
		}
	}

	HAL_Delay(2000);

	fres = readWriteConfigFile("config.txt", false);	//not requested to overwrite if present
	if (fres != FR_OK){
		SD_state = SD_FSERROR;
	}

	// Inits: USB, int. ADC
	MX_USB_DEVICE_Init();
	MX_DMA_Init();
	MX_ADC1_Init(&hadc1);
	if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK){
		lcd_clear(&lcd);
		lcd_cursor(&lcd, 1, 0);
		lcd_line(&lcd, "internal ADC calibr. failed!");
		Error_Handler();
	}
	if ( HAL_ADC_Start_DMA(&hadc1, (uint32_t*)(intADCraw), hadc1.Init.NbrOfConversion) ){
		lcd_clear(&lcd);
		lcd_line(&lcd, "ADC DMA setup failed!");
		Error_Handler();
	}
	MX_SPI1_Init(&hspi1);	//interface to ADS1256
	//MX_I2C_Init(&hi2c1);
	MX_USART1_UART_Init(&huart1); //initializes UART RX IT for GPS

	uint8_t status;
	status = setupADS1256();	//should be 0x30 for this particular piece of AD1256 (ID)


	// Enable PVD with the desired voltage threshold
	PWR_PVDTypeDef sConfigPVD;
	sConfigPVD.PVDLevel = PWR_PVDLEVEL_7; // Set PVD detection level (e.g., 2.9V)
	sConfigPVD.Mode = PWR_PVD_MODE_IT_FALLING; // Set rising edge interrupt mode

	HAL_PWR_ConfigPVD(&sConfigPVD);
	HAL_PWR_EnablePVD();

	// Enable PVD EXTI interrupt in NVIC
	HAL_NVIC_SetPriority(PVD_IRQn, 0, 0);  //highest priority interrupt to unmount SD card in case of a power loss
	HAL_NVIC_EnableIRQ(PVD_IRQn);


	//MX_IWDG_Init();
	//__HAL_DBGMCU_FREEZE_IWDG();

	__HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);	// Receive Not Empty interrupt from GPS
	HAL_NVIC_SetPriority(USART1_IRQn, 14, 7);
	HAL_NVIC_EnableIRQ(USART1_IRQn);
	// Start the first receive operation with interrupt

	uint8_t rx_data; // Variable to store the received byte
    if (HAL_UART_Receive_IT(&huart1, &rx_data, 1) != HAL_OK){
    	ITM_SendString("UART config failed");
    }
    //configure GPS to send time and date
    const char *enable_zda = "$PUBX,40,ZDA,0,1,0,0*45\r\n";
    HAL_UART_Transmit(&huart1, (uint8_t*)enable_zda, strlen(enable_zda), HAL_MAX_DELAY);


	timer_USB = HAL_GetTick();	//start timers
	timer_ADS = HAL_GetTick();
	timer_intADC = HAL_GetTick();
	lcd_clear(&lcd);
	updateStatesLCD(0,0);

	//----------------------------------------------------------------------------------------
	while (1){
	//---------------------------------------------------------------------------------------
		// -------------- interprete commands received over USB --------------------
		if (CDC_RxPop((uint8_t *)cmd_str, &cmd_length)){
			cmd_str[cmd_length] = '\0';
#ifdef DEBUG
			ITM_SendString("USB_receive: ");
			lcd_cursor(&lcd, 3,0);
			snprintf(str, sizeof(str), "%.20s", cmd_str);
			ITM_SendString(str);
			ITM_SendString("\n");
			lcd_line(&lcd, str);
#endif

			char last_char = cmd_str[cmd_length - 1U];

			if (strncmp((const char *)("*RST"), cmd_str, 4) == 0){
				NVIC_SystemReset();
			}

			if (strncmp((const char *)("INIT:DLOG"), cmd_str, 9) == 0){
				SD_state = SD_OK;
			}
			if (strncmp((const char *)("ABOR:DLOG"), cmd_str, 9) == 0){
				SD_state = SD_INIT;
			}

			if (strncmp((const char *)("INIT:ELOG"), cmd_str, 9) == 0){
				elog = 1;
			}
			if (strncmp((const char *)("ABOR:ELOG"), cmd_str, 9) == 0){
				elog = false;
			}

			if (strncmp((const char *)("CONF:CHAN"), cmd_str, 9) == 0){
				ITM_SendString(cmd_str);
				if (last_char == '?'){
					size_t len = snprintf(query_str, sizeof(query_str), "%u", config_channels);
					CDC_Transmit_FS((uint8_t *)query_str, len);
					ITM_SendString(query_str);
				}
				else{
					unsigned int requested_channels;
					if (sscanf(cmd_str, "CONF:CHAN %u", &requested_channels) == 1){
						if (requested_channels != 1 && requested_channels != 2 && requested_channels != 4){
							ITM_SendString("invalid channel count\n");
							update_display_config();
							continue;
						}
						HAL_NVIC_DisableIRQ(EXTI0_IRQn);
						__HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);
						HAL_NVIC_ClearPendingIRQ(EXTI0_IRQn);
						config_channels = validateChannelCount((int)requested_channels);
						if (sps_index > getMaxSPSindex(config_channels)){
							sps_index = getMaxSPSindex(config_channels);
						}
						ADS_state = ADS_INIT;
						snprintf(str, sizeof(str), "Channel set to %u\n", (unsigned int)config_channels);
						ITM_SendString(str);
					}
				}

			}
			if (strncmp((const char *)("CONF:SPS"), cmd_str, 8) == 0){
				ITM_SendString(cmd_str);
				if (last_char == '?'){
					formatSPSIndex(sps_index, query_str, sizeof(query_str));
					size_t len = strlen(query_str);
					CDC_Transmit_FS((uint8_t *)query_str, len);
					ITM_SendString(query_str);
				}
				else{
					uint8_t index;
					if (sscanf(cmd_str, "CONF:SPS %20s", query_str) == 1 &&
							parseSPSIndex(query_str, &index)){
						if (index > getMaxSPSindex(config_channels)){
							index = getMaxSPSindex(config_channels);
						}
						HAL_NVIC_DisableIRQ(EXTI0_IRQn);
						__HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);
						HAL_NVIC_ClearPendingIRQ(EXTI0_IRQn);
						sps_index = index;
						idx = 0;
						flagBufferFull = 0;
						arrW_idx = 0;
						arrR_idx = 1;
						ADS_state = ADS_INIT;
						formatSPSIndex(sps_index, query_str, sizeof(query_str));
						snprintf(str, sizeof(str), "SPS set to %s\n", query_str);
						ITM_SendString(str);
					}
					else {
						ITM_SendString("invalid SPS setting\n");
					}
				}

			}
			if (strncmp((const char *)("CONF:RANGE"), cmd_str, 10) == 0){
				if (last_char == '?'){
					size_t len = snprintf(query_str, sizeof(query_str), "%u", (unsigned int)range[pga_index]);
					CDC_Transmit_FS((uint8_t *)query_str, len);
				}
				else{
					uint8_t index;
					if (sscanf(cmd_str, "CONF:RANGE %20s", query_str) == 1 &&
							parseRangeIndex(query_str, &index)){
						HAL_NVIC_DisableIRQ(EXTI0_IRQn);
						__HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);
						HAL_NVIC_ClearPendingIRQ(EXTI0_IRQn);
						pga_index = index;
						idx = 0;
						flagBufferFull = 0;
						arrW_idx = 0;
						arrR_idx = 1;
						ADS_state = ADS_INIT;
					}
					else {
						ITM_SendString("invalid voltage range; use 5000,2500,1250,625,312,156,78 mV\n");
					}
				}
			}
			update_display_config();
		} // end of interpreting commands received over USB --------------------
		uint32_t usb_rx_dropped_packets = CDC_RxDroppedPackets();
		if (usb_rx_dropped_packets != reported_usb_rx_dropped_packets) {
			snprintf(str, sizeof(str), "USB RX dropped packets: %lu\n",
					(unsigned long)usb_rx_dropped_packets);
			ITM_SendString(str);
			reported_usb_rx_dropped_packets = usb_rx_dropped_packets;
		} // end of interpreting commands received over USB --------------------

		if (dma_complete){
			dma_complete=0;
			HAL_ADC_Start_DMA(&hadc1, (uint32_t*)(intADCraw), hadc1.Init.NbrOfConversion);
			// Calculate VDDA in mV using integer math: VDDA = VREFINT_CAL * 4095 / ADC_VREFINT
			vdda = (VREFINT_CAL_mV * 4095) / intADCraw[4];	//calculate actual VDD based on VREFINT measurement
			if (display_page == INTADC && HAL_GetTick() - timer_intADC > 300){ //check if 300ms ellapsed
				timer_intADC = HAL_GetTick();	//update timer with present value of time
				if (vdda > 3350 || vdda < 2500){
					lcd_cursor(&lcd, 2,0);
					lcd_line(&lcd, "ADC seems defective");
				}
				else {
					c0 = (intADCraw[0] * vdda) / 4095;
					c1 = (intADCraw[1] * vdda) / 4095;
					c2 = (intADCraw[2] * vdda) / 4095;
					c3 = (intADCraw[3] * vdda) / 4095;
					lcd_cursor(&lcd, 1,0);
					snprintf(str, 21, "V:%04i 0:%04i 1:%04i", vdda, c0, c1);
					lcd_line(&lcd, str);
					lcd_cursor(&lcd, 2,0);
					snprintf(str, 21, "A2:%04imV A3:%04imV", c2, c3);
					lcd_line(&lcd, str);
				}
			}

		}

		if(ADS_state == ADS_INIT) {
			ads_scan_mux_failed = 0;
			ads_scan_mux_expected = UINT8_MAX;
			ads_scan_mux_observed = UINT8_MAX;
			HAL_Delay(300);
			status = setupADS1256();
			lcd_cursor(&lcd, 2,0);
			snprintf(str, 21, "ADS1256 status: 0x%02X", status);
			lcd_line(&lcd, str);
			ADS_state = startSampling();
		}
		if (ADS_state == ADS_ERROR) {
			if (ads_scan_mux_failed && !reported_scan_mux_error) {
				snprintf(str, sizeof(str), "Scan switch failed: MUX expected 0x%02X read 0x%02X\n",
						(unsigned int)ads_scan_mux_expected,
						(unsigned int)ads_scan_mux_observed);
				ITM_SendString(str);
				reported_scan_mux_error = 1;
			}
			if (HAL_GetTick() - timer_ADS > 5000){ //check if 5s ellapsed
				timer_ADS = HAL_GetTick();	//update timer with present value of time
				lcd_cursor(&lcd, 2,0);
				lcd_line(&lcd, "please power cycle!");
				HAL_NVIC_DisableIRQ(EXTI0_IRQn); //disable DRDY interrupt
				stopSampling();
				ADS_state = ADS_INIT;
			}
		} else {
			reported_scan_mux_error = 0;
		}

		if (display_page == ADS && (ADS_state == ADS_READY || ADS_state == ADS_RECORDING )) {
			if (flagBufferFull){ //ADC receive ring buffer full
				AdcDataArrayStruct *completed_buffer = &adcDataArray[arrR_idx];
				if (GPS_state == GPS_TIME){
					completed_buffer->epochtime = datetime_to_epoch(dateTimeNow);
				}
				else {
					completed_buffer->epochtime = 0;
				}
				if (USB_state == USBD_OK && elog){
					if (transmitArrayOverUSB(completed_buffer) != USBD_OK){
						usb_dropped_buffers++;
					}
				}
				if (SD_state == SD_OK && GPS_state == GPS_TIME){
					fres = writeArrayToFile(completed_buffer, &startdT);
					if (fres != FR_OK) {
						lcd_cursor(&lcd, 1,0);
						print_fresult(fres, str);
						ADS_state = ADS_READY;
						SD_state = SD_FSERROR;
						timer_reboot = HAL_GetTick();
					}
					if ((dateTimeNow.seconds == 10 || dateTimeNow.seconds == 40) && startdT.year > 2024 && (HAL_GetTick()-timer_update > 10000)){	//update twice every minute
						timer_update = HAL_GetTick();
						if (display_page == ADS && ADS_state == ADS_RECORDING){
							//"05-12/1400 133457kB "
							FILINFO fno;
							snprintf(str,sizeof(str),"%4u-%02u-%02u/%02u%02u.bin", startdT.year, startdT.month, startdT.day, startdT.hours, startdT.minutes );
							fres = stat_with_lfn(str, &fno);
							if (fres == FR_OK) {
								uint32_t size_kb = (fno.fsize + 1023) / 1024; // Round up to nearest KB
								snprintf(str,21,"%02u-%02u/%02u%02u %6ukB",startdT.month, startdT.day, startdT.hours, startdT.minutes, size_kb);
								lcd_cursor(&lcd, 1,0);
								lcd_line(&lcd,str);
							}
						}
					}
				}
				flagBufferFull = 0;
			} //end flagBufferFull
			else if (HAL_GetTick() - timer_ADS > 500){ //check if 500ms ellapsed
				timer_ADS = HAL_GetTick();	//update timer with present value of time
				if (SD_state == SD_OK)
					update_display_config(); 			//let the user select sample rates if ADS_READY || stop the recording when ADS_RECORDING

				int32_t ch0 = calculate_average_channel(adcDataArray[arrR_idx].data,
						adcDataArray[arrR_idx].length, adcDataArray[arrR_idx].channel, 0);
				lcd_cursor(&lcd, 2,0);
				uint8_t decimals=2;
				int32_t abs_ch0 = (ch0 < 0) ? -ch0 : ch0; // Calculate absolute value
				if (abs_ch0 < 1e6) //<1000mV
					decimals = 3;
				if (abs_ch0 < 1e5) //<100mV
					decimals = 4;
				if (abs_ch0 < 1e4)  //<10mV
					decimals = 5;
				// Format the output string in integer math.
				snprintf(str, 20, "A:%d.%0*dmV", ch0/1000, decimals, abs_ch0 % 1000);
				lcd_line(&lcd, str);
			}

		}

		if (adc_dropped_buffers != reported_adc_dropped_buffers){
			reported_adc_dropped_buffers = adc_dropped_buffers;
			snprintf(str, sizeof(str), "ADC buffers dropped: %lu\n", (unsigned long)reported_adc_dropped_buffers);
			ITM_SendString(str);
		}
		if (usb_dropped_buffers != reported_usb_dropped_buffers){
			reported_usb_dropped_buffers = usb_dropped_buffers;
			snprintf(str, sizeof(str), "USB buffers dropped: %lu\n", (unsigned long)reported_usb_dropped_buffers);
			ITM_SendString(str);
		}

		//ITM_SendString(GPS_rx_buf);

		if (GPS_rx_index == 0){
			volatile int typeN = parse_nmea_minmea(GPS_rx_buf, &dateTimeNow, &sat_in_view);
			if (typeN == MINMEA_SENTENCE_ZDA) { //ZDA only. others may deliver year 25 instead of 2025. if it could be parsed
				//ITM_SendString(GPS_rx_buf);
				if (dateTimeNow.hours<24 && dateTimeNow.minutes<60 && dateTimeNow.seconds<60 &&
						dateTimeNow.day<32 && dateTimeNow.month<13 && dateTimeNow.year>2024 && dateTimeNow.year<3000){ //if valid time
					snprintf(str, 20, "%4u.%02u.%02u %2u:%02u:%02u",
							dateTimeNow.year, dateTimeNow.month, dateTimeNow.day, dateTimeNow.hours, dateTimeNow.minutes, dateTimeNow.seconds);
					GPS_state = GPS_TIME;
					nmea_valid = 4;
				}
				else { //if not valid time
					if (nmea_valid){
						nmea_valid--;
					}
					else {
						snprintf(str, 20, "waiting for GPS");
						GPS_state = GPS_INIT;
					}
				}
				lcd_cursor(&lcd, 3,0);
				lcd_line(&lcd, str);
			}
		}

		if (SD_state == SD_FSERROR && (HAL_GetTick()-timer_reboot > 30000)){
			//reboot after 30 if FS is corrupt
			stopSampling();
			NVIC_SystemReset();
		}


		if (USB_state !=  USBD_OK && (HAL_GetTick()-timer_USB) > 1000){ //check if 1s ellapsed
			timer_USB = HAL_GetTick();	//update timer with present value of time
			USB_state = CDC_Transmit_FS(&status, 1);	//transmit some msg
		}


		if (SD_state == SD_OK && dateTimeNow.seconds == 50 && (HAL_GetTick()-timer_update > 10000)){ //at least 10s passed
			timer_update = HAL_GetTick();
			fres = checkSDusage(&percent, &total);
			if (fres != FR_OK){
				SD_state = SD_FSERROR;
				lcd_cursor(&lcd, 1,0);
				print_fresult(fres, str);
				lcd_line(&lcd, str);
			}

		}
		updateStatesLCD(percent, sat_in_view);
		//HAL_IWDG_Refresh(&hiwdg);
	}

}







