#include <ads1256.h>
#include <string.h>

volatile uint8_t ads_scan_mux_failed;
volatile uint8_t ads_scan_mux_expected;
volatile uint8_t ads_scan_mux_observed;

// The corresponding sps values as an array
const uint16_t sps[NUM_SPS_OPTIONS] = {
    2,      // SPS_2_5
    5,      // SPS_5
    10,     // SPS_10
    15,     // SPS_15
    25,     // SPS_25
    30,     // SPS_30
    50,     // SPS_50
    60,     // SPS_60
    100,    // SPS_100
    500,    // SPS_500
    1000,   // SPS_1000
    2000,   // SPS_2000
    3750,   // SPS_3750
    7500,   // SPS_7500
    15000,  // SPS_15000
    30000   // SPS_30000
};


const uint8_t pga[NUM_PGA_OPTIONS] = {1,2,4,8,16,32,64};
const uint16_t range[NUM_PGA_OPTIONS] = {5000, 2500, 1250, 625, 312, 156, 78};
const uint8_t pga_const[NUM_PGA_OPTIONS] = {PGA1, PGA2, PGA4, PGA8, PGA16, PGA32, PGA64};

uint8_t validatePGA(int input) {
    switch (input) {
        case 1:
        case 2:
        case 4:
        case 8:
        case 16:
        case 32:
        case 64:
            return (uint8_t)(input);
        default:
            return 1; // Default PGA gain
    }
}

uint8_t getPGAindex(int input) {
    switch (input) {
        case 1:
            return 0;
        case 2:
            return 1;
        case 4:
            return 2;
        case 8:
            return 3;
        case 16:
            return 4;
        case 32:
            return 5;
        case 64:
            return 6;
        default:
            return 0; // Default to index of PGA 1
    }
}

// Function to check if the input is a valid SPS value
uint16_t validateSPS(int input) {
    switch (input) {
        case 2:
        case 5:
        case 10:
        case 15:
        case 25:
        case 30:
        case 50:
        case 60:
        case 100:
        case 500:
        case 1000:
        case 2000:
        case 3750:
        case 7500:
        case 15000:
        case 30000:
            return (uint16_t)(input);
        default:
            return 100;
    }
}

// Function to return index
uint16_t getSPSindex(int input) {
    switch (input) {
        case 2:
        	return 0;
        case 5:
        	return 1;
        case 10:
        	return 2;
        case 15:
        	return 3;
        case 25:
        	return 4;
        case 30:
        	return 5;
        case 50:
        	return 6;
        case 60:
        	return 7;
        case 100:
        	return 8;
        case 500:
        	return 9;
        case 1000:
        	return 10;
        case 2000:
        	return 11;
        case 3750:
        	return 12;
        case 7500:
        	return 13;
        case 15000:
        	return 14;
        case 30000:
        	return 15;
        default:
            return 8;
    }
}

static bool parseDecimalUint16(const char *input, uint16_t *value) {
    uint32_t parsed = 0;

    if (input == NULL || value == NULL || *input == '\0') {
        return false;
    }

    while (*input != '\0') {
        uint8_t digit;

        if (*input < '0' || *input > '9') {
            return false;
        }
        digit = (uint8_t)(*input - '0');
        if (parsed > (UINT16_MAX - digit) / 10U) {
            return false;
        }
        parsed = parsed * 10U + digit;
        input++;
    }

    *value = (uint16_t)parsed;
    return true;
}

bool parseSPSIndex(const char *input, uint8_t *index) {
    uint16_t value;

    if (input == NULL || index == NULL) {
        return false;
    }

    if (strcmp(input, "2.5") == 0 || strcmp(input, "2") == 0) {
        *index = 0;
        return true;
    }

    if (!parseDecimalUint16(input, &value)) {
        return false;
    }
    if (validateSPS((int)value) != value || value == 2) {
        return false;
    }

    *index = (uint8_t)getSPSindex((int)value);
    return true;
}

bool parseRangeIndex(const char *input, uint8_t *index) {
    uint16_t value;

    if (input == NULL || index == NULL) {
        return false;
    }

    if (!parseDecimalUint16(input, &value)) {
        return false;
    }

    for (uint8_t i = 0; i < NUM_PGA_OPTIONS; i++) {
        if (range[i] == (uint16_t)value) {
            *index = i;
            return true;
        }
    }
    return false;
}

void formatSPSIndex(uint8_t index, char *buffer, size_t buffer_size) {
    if (buffer == NULL || buffer_size == 0) {
        return;
    }

    if (index == 0) {
        snprintf(buffer, buffer_size, "2.5");
    } else if (index < NUM_SPS_OPTIONS) {
        snprintf(buffer, buffer_size, "%u", sps[index]);
    } else {
        snprintf(buffer, buffer_size, "100");
    }
}

uint16_t getSPSHeaderValue(uint8_t index) {
    return (index == 0) ? SPS_HEADER_2_5 :
           (index < NUM_SPS_OPTIONS) ? sps[index] : sps[8];
}

uint8_t validateChannelCount(int input) {
    switch (input) {
        case 1:
        case 2:
        case 4:
            return (uint8_t)input;
        default:
            return 1;
    }
}

uint8_t getMaxSPSindex(uint8_t channels) {
    switch (validateChannelCount(channels)) {
        case 2:
            return 11;  // 2 kSPS maximum
        case 4:
            return 10;  // 1 kSPS maximum
        default:
            return NUM_SPS_OPTIONS - 1;
    }
}

static void waitAds1256ClockDelay(void) {
    /* At 72 MHz, this exceeds 50 ADS1256 CLKIN periods (6.51 us at 7.68 MHz). */
    for (volatile uint16_t delay_cycles = 0; delay_cycles < 600; delay_cycles++) {
        __NOP();
    }
}

// A lookup function to get the value corresponding to the input
uint8_t getSPSRegValue(int input) {
    switch (input) {
        case 2:   return SPS_2_5;
        case 5:   return SPS_5;
        case 10:  return SPS_10;
        case 15:  return SPS_15;
        case 25:  return SPS_25;
        case 30:  return SPS_30;
        case 50:  return SPS_50;
        case 60:  return SPS_60;
        case 100: return SPS_100;
        case 500: return SPS_500;
        case 1000: return SPS_1000;
        case 2000: return SPS_2000;
        case 3750: return SPS_3750;
        case 7500: return SPS_7500;
        case 15000: return SPS_15000;
        case 30000: return SPS_30000;
        default:   return SPS_100; // or handle error as appropriate
    }
}



// Calculate average (avoiding float)
int32_t calculate_average(const int32_t *Array, size_t length) {
    return calculate_average_channel(Array, length, 1, 0);
}

int32_t calculate_average_channel(const int32_t *Array, size_t length, uint8_t channels, uint8_t channel) {
	int64_t sum = 0;
	if (Array == NULL || length == 0 || channels == 0 || channel >= channels) {
		return 0; // Or handle the error in a more robust way
	}

	for (size_t i = 0; i < length; i++) {
		sum += Array[i * channels + channel];
	}

	// Crucial: Handle potential overflow.  If sum is too large, this will wrap around.
	// Using int64_t is essential here.
	int64_t average = (sum * 5000LL *1000LL) / length;

	// Now, handle the right shift.  Crucially, do this *before* the cast to int32_t.
	average >>= 23;

	return (int32_t)average; //result in uV (microVolts)
}

uint8_t check_range(int value, uint8_t LLIM, uint8_t ULIM) {
    if (value < LLIM) {
        return LLIM;
    } else if (value > ULIM) {
        return ULIM;
    } else {
        return value;
    }
}

uint8_t readRegister(uint8_t reg){
    uint8_t dat = UINT8_MAX;

    uint8_t command[2];
    command[0] = CMD_RREG_BASE | reg;
    command[1] = 0; // read (this + 1) registers

    if (HAL_SPI_Transmit(&hspi1, command, 2, HAL_MAX_DELAY) != HAL_OK) {
        return UINT8_MAX;
    }
    waitAds1256ClockDelay();
    if (HAL_SPI_Receive(&hspi1, &dat, 1, HAL_MAX_DELAY) != HAL_OK) {
        return UINT8_MAX;
    }
    return dat;
}


void sendCommand(uint8_t cmd){
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    ;
}


void writeRegister(uint8_t reg, uint8_t data){
    uint8_t txData[3];

    txData[0] = CMD_WREG_BASE | reg;
    txData[1] = 0;          // (this + 1) registers will be written (0+1=1)
    txData[2] = data;

    HAL_SPI_Transmit(&hspi1, txData, 3, HAL_MAX_DELAY); // Send register address and data
    ;
}


// Set up ADS1256 configuration registers
// Initialize SPI communication with ADS1256
// Configure the ADC settings
uint8_t setupADS1256() {

	HAL_Delay(100);
	while(NOT_DRDY) ;	//wait to complete if any
	sendCommand(CMD_RESET);
	HAL_Delay(500);

    // read the STATUS register
	uint8_t status = readRegister(REG_STATUS);
    writeRegister(REG_STATUS, (status & 0xF0) | 0x02); //enable buffer amplifier
    HAL_Delay(10);	//ths delay is needed, as DRDY line is not immediately pulled high
    while(NOT_DRDY) ;	//wait for calibration to complete

    // Configure the DRATE register for desired data rate
    writeRegister(REG_DRATE, SPS_50); // Set data rate to 50Hz
    HAL_Delay(1);	//ths delay is needed, as DRDY line is not immediately pulled high
    while(NOT_DRDY) ;	//wait to complete

    // Configure the ADCON register
    writeRegister(REG_ADCON, PGA1 ); // Set PGA gain to 1
    HAL_Delay(1);	//ths delay is needed, as DRDY line is not immediately pulled high
    while(NOT_DRDY) ;	//wait to complete
    
    sendCommand(CMD_SELFCAL); //start Offset and Gain Self-Calibration
    HAL_Delay(1);	//this delay is needed, as DRDY line is not immediately pulled high
    //can last up to 2 seconds for low data rates
    while(NOT_DRDY) ;	//wait for calibration to complete


    return status;
}

void stopSampling(void){
    while(NOT_DRDY) ;	//wait to complete
    sendCommand(CMD_SDATAC);
    while(NOT_DRDY) ;	//wait to complete

    sendCommand(CMD_SDATAC);
    while(NOT_DRDY) ;	//wait to complete
    HAL_Delay(10);
    //sendCommand(CMD_RESET);
}

/* f_clckin = 7.68MHz, T_clkin = 130ns
 * SCLK reset signal
 * low (high for 52us) (low for 651ns) (high for 84.63us) (low for 651ns) (high for 150us)
 */

// Channel Switching for differential mode. Use -1 to set input channel to
// AINCOM
uint8_t setChannel(int8_t AIN_P, int8_t AIN_N) {
	uint8_t MUX_CHANNEL;
	uint8_t MUXP;
	uint8_t MUXN;

	switch (AIN_P) {
		case 0:
		  MUXP = MUXP_AIN0;
		  break;
		case 1:
		  MUXP = MUXP_AIN1;
		  break;
		case 2:
		  MUXP = MUXP_AIN2;
		  break;
		case 3:
		  MUXP = MUXP_AIN3;
		  break;
		case 4:
		  MUXP = MUXP_AIN4;
		  break;
		case 5:
		  MUXP = MUXP_AIN5;
		  break;
		case 6:
		  MUXP = MUXP_AIN6;
		  break;
		case 7:
		  MUXP = MUXP_AIN7;
		  break;
		default:
		  MUXP = MUXP_AINCOM;
	}

	switch (AIN_N) {
		case 0:
		  MUXN = MUXN_AIN0;
		  break;
		case 1:
		  MUXN = MUXN_AIN1;
		  break;
		case 2:
		  MUXN = MUXN_AIN2;
		  break;
		case 3:
		  MUXN = MUXN_AIN3;
		  break;
		case 4:
		  MUXN = MUXN_AIN4;
		  break;
		case 5:
		  MUXN = MUXN_AIN5;
		  break;
		case 6:
		  MUXN = MUXN_AIN6;
		  break;
		case 7:
		  MUXN = MUXN_AIN7;
		  break;
		default:
		  MUXN = MUXN_AINCOM;
	}

	MUX_CHANNEL = MUXP | MUXN;

    while(NOT_DRDY) ; 	//wait to be ready
    writeRegister(REG_MUX, MUX_CHANNEL);
    if (readRegister(REG_MUX) == MUX_CHANNEL){
    	return 0;
    }
    return 1;

}

uint8_t setChannelForScan(uint8_t AIN_P, uint8_t AIN_N) {
    uint8_t mux_channel;
    uint8_t command;
    uint8_t mux_readback;
    uint8_t tx_data[3];

    ads_scan_mux_failed = 0;
    ads_scan_mux_expected = UINT8_MAX;
    ads_scan_mux_observed = UINT8_MAX;

    if (AIN_P > 7 || AIN_N > 7) {
        ads_scan_mux_failed = 1;
        return 1;
    }

    mux_channel = (uint8_t)((AIN_P << 4) | AIN_N);
    ads_scan_mux_expected = mux_channel;
    command = CMD_SDATAC;
    if (HAL_SPI_Transmit(&hspi1, &command, 1, HAL_MAX_DELAY) != HAL_OK) {
        ads_scan_mux_failed = 1;
        return 1;
    }

    tx_data[0] = CMD_WREG_BASE | REG_MUX;
    tx_data[1] = 0;
    tx_data[2] = mux_channel;
    if (HAL_SPI_Transmit(&hspi1, tx_data, sizeof(tx_data), HAL_MAX_DELAY) != HAL_OK) {
        ads_scan_mux_failed = 1;
        return 1;
    }
    waitAds1256ClockDelay();
    mux_readback = readRegister(REG_MUX);
    ads_scan_mux_observed = mux_readback;
    if (mux_readback != mux_channel) {
        ads_scan_mux_failed = 1;
        return 1;
    }

    command = CMD_SYNC;
    if (HAL_SPI_Transmit(&hspi1, &command, 1, HAL_MAX_DELAY) != HAL_OK) {
        ads_scan_mux_failed = 1;
        return 1;
    }
    for (volatile uint16_t delay_cycles = 0; delay_cycles < 400; delay_cycles++) {
        __NOP();
    }
    command = CMD_WAKEUP;
    if (HAL_SPI_Transmit(&hspi1, &command, 1, HAL_MAX_DELAY) != HAL_OK) {
        ads_scan_mux_failed = 1;
        return 1;
    }
    command = CMD_RDATAC;
    if (HAL_SPI_Transmit(&hspi1, &command, 1, HAL_MAX_DELAY) != HAL_OK) {
        ads_scan_mux_failed = 1;
        return 1;
    }

    return 0;
}

void setGain(uint8_t drate, uint8_t gain) {
	sendCommand(CMD_SDATAC);  // send out SDATAC command to stop continuous reading mode.

	writeRegister(REG_DRATE, drate);  // write data rate register
	HAL_Delay(1);	//this delay is needed, as DRDY line is not immediately pulled high
	while(NOT_DRDY) ;	//wait to complete


	writeRegister(REG_ADCON, 0x07 & gain);
	HAL_Delay(1);	//this delay is needed, as DRDY line is not immediately pulled high
	while(NOT_DRDY) ;	//wait to complete

    sendCommand(CMD_SELFCAL); //start Offset and Gain Self-Calibration
    HAL_Delay(1);	//this delay is needed, as DRDY line is not immediately pulled high
    //can last up to 2 seconds for low data rates
    while(NOT_DRDY) ;	//wait to complete

    sendCommand(CMD_RDATAC);
    HAL_Delay(10);
}

int32_t concatenateToInt32(uint8_t *adcData){
	uint8_t highbyte = *adcData;
	uint8_t midbyte = *(adcData + 1);
	uint8_t lowbyte = *(adcData + 2);

    // Concatenate the bytes in the correct order to form a single integer value
    int32_t adcValue = ((int32_t)highbyte << 16) + ((int32_t)midbyte << 8) + (int32_t)lowbyte;
    if (adcValue > 0x7fffff) { //if MSB == 1 -> negativ
    	adcValue = 0-(0x1000000 - adcValue); //do 2's complement, correct sign
    }
    return adcValue;
}
