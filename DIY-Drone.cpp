#include <stdio.h>
#include "pico/stdlib.h"
#include "cmath"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/pwm.h"
#include <stdio.h>
#include "pico/stdlib.h"
#include "cmath"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/pwm.h"

// Motors 
#define MOTOR_PIN1 20
#define MOTOR_PIN2 21

#define MOTOR_PIN3 6
#define MOTOR_PIN4 7

const float PWM_DIVISOR = 125.0f;
const uint16_t PWM_WRAP = 20000;

const uint16_t MIN_THROTTLE = 1000;
const uint16_t MAX_THROTTLE = 2000;

// IMU (HW-290)
#define i2c_PORT i2c1
#define PIN_SDA 14
#define PIN_SCL 15

//MPU6050 accel / gyro
#define MPU6050_ADDR 0x68

#define MPU_REG_PWR_MGMT_1 0x6B
#define MPU_REG_DATA_START 0x3B

#define MPU_REG_GYRO_CONFIG 0x1B
#define MPU_REG_ACCEL_CONFIG 0x1C

int16_t raw_ax, raw_ay, raw_az, mpu_raw_temp, raw_gx, raw_gy, raw_gz;

struct MPUOffsets {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} offsets;

//HMC5883L magnet
#define HMC5883L_ADDR 0x1E

//Registers
#define HMC_REG_CONFIG_A   0x00 // xAABBBCC | A - number of samples 00 = 1 01 = 2 10 = 4 11 = 8 | B - Data output rate (100 - 15 Hz Default) | C - Measurement config bits (00 - Default no bias)
#define HMC_REG_CONFIG_B   0x01 // AAAxxxxx | A - Gain Configuration Bits 000 = 0.88, 001 = 1.3, 010 = 1.9, 011 = 2.5, 100 = 4.0, 101 = 4.7, 110 = 5.6, 111 = 8.1 Guass 
#define HMC_REG_MODE       0x02 // xxxxxxAA | A - Operating Mode 00 = Continous, 01 = Single, anything else = idle
#define HMC_REG_DATA_START 0x03 // Starting register of data

//Reg Values
#define HMC_DATA_CONFIG_A 0x70
#define HMC_DATA_CONFIG_B 0x00
#define HMC_DATA_MODE     0x00

int16_t raw_mx, raw_my, raw_mz;
float HMC_CONVERSION_VALUE;

//pressure and actual temp
#define BMP180_ADDR 0x77

#define BMP_REG_CALIB 0xAA
#define BMP_REG_CONTROL 0xF4
#define BMP_REG_DATA 0xF6
#define BMP_CMD_READ_TEMP 0x2E
//Over sampling size 1 is standard, just means more accurate measurements but much longer, other values (0,1,2,3)
#define OSS 3

int16_t baro_raw_temp;
int32_t raw_pressure;

//calibrated values to be brought from sensor
int16_t AC1, AC2, AC3, B1, B2, MB, MC, MD;
uint16_t AC4, AC5, AC6;

//ALL THE DATA ! yay
float accel_x_g, accel_y_g, accel_z_g;
float gyro_x_d, gyro_y_d, gyro_z_d;
float magn_x_gs, magn_y_gs, magn_z_gs;
float pressure;
float altitude, pitch, roll, yaw;
float baro_temp;
float mpu_temp_c;


// Motors 
#define motor1A 6
#define motor1B 7 

#define motor2A 8 
#define motor2B 9 

#define motor3A 18
#define motor3B 19

#define motor4A 20
#define motor4B 21

#define S1 0
#define S2 2
#define S3 4
#define S4 6

#define wrap 1000


// SPI Defines
#define NRF_SPI_PORT spi1
#define PIN_CE   16
#define PIN_MISO 12
#define PIN_CSn  13
#define PIN_SCK  10
#define PIN_MOSI 11

// Core nRF24L01 Commands
#define R_REGISTER    0x00 // useless but makes it more readable
#define W_REGISTER    0x20
#define R_RX_PAYLOAD  0x61
#define FLUSH_RX      0xE2
#define W_TX_PAYLOAD  0xA0
#define FLUSH_TX      0xE1
#define R_RX_PL_WID   0x60

// Core nRF24L01 Registers
#define CONFIG        0x00 // xxxxxxAB | A -  1 = PWR_UP 0 = PWR_DOWN | B -  1 = PRX 0 = PTX
#define EN_AA         0x01 // xxABCDEF | A - F Enable AutoAck on Pipe 5 - 0 | ENAA_P# Required when using DYNPD
#define EN_RXADDR     0x02 // xxABCDEF | A - F Enable data pipe 5 - 0
#define SETUP_AW      0x03 // xxxxxxAA | A - Address width 01 = 3 bytes, 10 = 4 bytes, 11 = 5 bytes
#define SETUP_RETR    0x04 // AAAABBBB | Auto Retransmit Delay (A) - 0000 = 250uS delay, each increment increases by 250 uS delay | Auto Retransmit Count (B) - 0000 for 1, 1111 for 15 
#define RF_CH         0x05 // xAAAAAAA | A - Sets the frequency to operate at
#define RF_SETUP      0x06 // xxxABCCD | A - Force PLL lock (testing) | B - Data rate 0 = 1 Mbps 1 = 2 Mbps | C - RF output power 11 = strongest | D - Enable LNA
#define NRF_STATUS    0x07 // xABCDDDE | A - Asserts when data ready in RX FIFO (W1C) | B - Asserts when data sent on TX FIFO, If ACK is EN, only asserts when ACK received (W1C) | C - Asserts when MAX_RT is reached (W1C) | D - Data Pipe number for the payload at RX FIFO | E - TX FIFO Full
#define RX_ADDR_P0    0x0A // 39A | A - RX Address for Pipe 0 | Reset value = 0xE7E7E7E7E7
#define TX_ADDR       0x10 // 39A | A - TX Address for Auto Ack set RX_ADDR_P0 equal to this value | Reset value = 0xE7E7E7E7E7
#define RX_PW_P0      0x11 // xxAAAAAA | A - # of Bytes to expect in RX payload in data pipe 0 | Useless when using dynamic payload width
#define DYNPD         0x1C // xxABCDEF | A - F Enable dynamic payload width on Pipe 5 - 0 | REQUIRES EN_DPL and ENAA_P#
#define NRF_FEATURES  0x1D // xxxxxABC | A - Enables Dynamic Payload width (EN_DPL) | B - Enables Payload with ACK | C - Enables the W_TX_PAYLOAD_NOACK Command

#define REG_RPD       0x09

//other values
#define CHANNEL 120
#define DATA_RATE 0x26
#define DATA_SIZE 0x03
#define CONFIG_TX 0x02
#define CONFIG_RX 0x03

//helper functions to read and write registers for 12c
void i2c_read_registers(uint8_t device, uint8_t reg, uint8_t *buffer, size_t len) {
    i2c_write_blocking(i2c_PORT, device, &reg, 1, true);
    i2c_read_blocking(i2c_PORT, device, buffer, len, false);
}

short i2c_read_s16(uint8_t device, uint8_t reg) {
    uint8_t buf[2];
    i2c_read_registers(device, reg, buf, 2);
    return (short)((buf[0] << 8) | buf[1]);
}

unsigned short i2c_read_u16(uint8_t device, uint8_t reg) {
    uint8_t buf[2];
    i2c_read_registers(device, reg, buf, 2);
    return (unsigned short)((buf[0] << 8) | buf[1]);
}

void i2c_write_register(uint8_t device, uint8_t reg, uint8_t val){
    uint8_t buf[2] = {reg, val};
    i2c_write_blocking(i2c_PORT, device, buf, 2, false);
}

void nrf_send_cmd(uint8_t cmd){
    gpio_put(PIN_CSn, 0);
    sleep_us(1);
    spi_write_blocking(NRF_SPI_PORT, &cmd, 1);
    gpio_put(PIN_CSn, 1);
    sleep_us(1);
}

void nrf_send_cmd_data(uint8_t cmd, uint8_t data){
    gpio_put(PIN_CSn, 0);
    sleep_us(1);
    spi_write_blocking(NRF_SPI_PORT, &cmd, 1);
    spi_write_blocking(NRF_SPI_PORT, &data, 1);
    gpio_put(PIN_CSn, 1);
    sleep_us(1);
}

void nrf_write_reg(uint8_t reg, uint8_t value){
    uint8_t buffer[2] = { (W_REGISTER | reg), value};

    gpio_put(PIN_CSn, 0);
    sleep_us(1);
    spi_write_blocking(NRF_SPI_PORT, buffer, 2);
    gpio_put(PIN_CSn, 1);
    sleep_us(1);
}

void nrf_writeAlot_reg(uint8_t reg, uint8_t *buf, uint8_t len){
    
    uint8_t cmd = W_REGISTER | reg;
    
    gpio_put(PIN_CSn, 0);
    sleep_us(1);
    spi_write_blocking(NRF_SPI_PORT, &cmd, 1); 
    spi_write_blocking(NRF_SPI_PORT, buf, len);
    gpio_put(PIN_CSn, 1);
    sleep_us(1);
}

uint8_t nrf_read_reg(uint8_t reg) {
    //send the register and a blank byte
    uint8_t buffer[2] = { (R_REGISTER | reg), 0x00};
    uint8_t data[2] = {0};

    // This transmits buffer and fills rx_buf at the exact same time.
    gpio_put(PIN_CSn, 0);
    sleep_us(1);
    spi_write_read_blocking(NRF_SPI_PORT, buffer, data, 2);
    gpio_put(PIN_CSn, 1);
    sleep_us(1);

    // rx_buf[0] contains the nRF Status byte
    // rx_buf[1] contains the actual register value we asked for
    // printf("STATUS REGISTER TEST: %02X\n", data[0]);

    return data[1];
}

uint8_t nrf_get_status(){
    uint8_t NO_OP = 0xFF;
    uint8_t status;

    gpio_put(PIN_CSn, 0);
    sleep_us(1);
    spi_write_read_blocking(NRF_SPI_PORT, &NO_OP, &status, 1);
    gpio_put(PIN_CSn, 1);
    sleep_us(1);

    return status;
}

void nrf_read_payload(uint8_t *buffer)
{   
    uint8_t size_of_data = nrf_read_reg(R_RX_PL_WID);
    uint8_t recieved_data[size_of_data + 1] = {0};
    uint8_t data_buf[size_of_data + 1] = {0};
    
    data_buf[0] = R_RX_PAYLOAD;
    for (int i = 1; i <= size_of_data; i++) {
        data_buf[i] = 0x00;
    }

    gpio_put(PIN_CSn, 0);
    sleep_us(1);
    spi_write_read_blocking(NRF_SPI_PORT, data_buf, recieved_data, size_of_data + 1);
    gpio_put(PIN_CSn, 1);
    sleep_us(1);



    for (int i = 0; i < size_of_data; i++) {
        buffer[i] = recieved_data[i + 1];
    }

    nrf_write_reg(NRF_STATUS, 0x40);
    nrf_send_cmd(FLUSH_RX);
}

void nrf_reset(){
    
    spi_init(NRF_SPI_PORT, 1000*1000);
    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);
    gpio_init(PIN_CE);
    gpio_init(PIN_CSn);
    gpio_set_dir(PIN_CE, GPIO_OUT);
    gpio_set_dir(PIN_CSn, GPIO_OUT);

    //CSn active low when sending message
    gpio_put(PIN_CSn, 1);
    sleep_us(1);

    //nrf init
    nrf_write_reg(CONFIG, CONFIG_RX);
    sleep_ms(2);

    // #define SETUP_RETR    0x04 // AAAABBBB | Auto Retransmit Delay (A) - 0000 = 250uS delay, each increment increases by 250 uS delay | Auto Retransmit Count (B) - 0000 for 1, 1111 for 15 
    nrf_write_reg(EN_AA, 0x01); 
    nrf_write_reg(RF_CH, CHANNEL);
    nrf_write_reg(RF_SETUP, DATA_RATE);
    // nrf_write_reg(RX_PW_P0, DATA_SIZE);
    nrf_write_reg(EN_RXADDR, 0x01);
    nrf_write_reg(SETUP_AW, 0x03);
    nrf_write_reg(SETUP_RETR, 0x0F);

    uint8_t nrf_address_1[5] = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7};
    uint8_t nrf_address_2[5] = {0xC2, 0xC2, 0xC2, 0xC2, 0xC2};
    nrf_writeAlot_reg(RX_ADDR_P0, nrf_address_1, 5);
    nrf_writeAlot_reg(TX_ADDR, nrf_address_1, 5);

    nrf_write_reg(NRF_FEATURES, 0x04);
    nrf_write_reg(DYNPD, 0x01);

    gpio_put(PIN_CE, 1);   
}

void bmp180_read_calibration(){
    AC1 = i2c_read_s16(BMP180_ADDR, 0xAA);
    AC2 = i2c_read_s16(BMP180_ADDR, 0xAC);
    AC3 = i2c_read_s16(BMP180_ADDR, 0xAE);
    AC4 = i2c_read_u16(BMP180_ADDR, 0xB0);
    AC5 = i2c_read_u16(BMP180_ADDR, 0xB2);
    AC6 = i2c_read_u16(BMP180_ADDR, 0xB4);
    B1  = i2c_read_s16(BMP180_ADDR, 0xB6);
    B2  = i2c_read_s16(BMP180_ADDR, 0xB8);
    MB  = i2c_read_s16(BMP180_ADDR, 0xBA);
    MC  = i2c_read_s16(BMP180_ADDR, 0xBC);
    MD  = i2c_read_s16(BMP180_ADDR, 0xBE);
}

void bmp180_read(int16_t &temp, int32_t &pres){
    //Temp must be first, so activate must be done evreytime
    i2c_write_register(BMP180_ADDR, BMP_REG_CONTROL, BMP_CMD_READ_TEMP);
    sleep_ms(5);

    //read 16bit temp
    temp = i2c_read_u16(BMP180_ADDR, BMP_REG_DATA);

    // Pressure different accuracies but takes more time
    uint8_t resolution = 0x34;
    if (OSS == 0) resolution = 0x34;
    else if(OSS == 1) resolution = 0x74;
    else if (OSS == 2) resolution = 0xB4;
    else if (OSS == 3) resolution = 0xF4;
    // tell BMP to get the pressure at resolution
    i2c_write_register(BMP180_ADDR, BMP_REG_CONTROL, resolution);
    if (OSS == 0) sleep_ms(5);
    else if (OSS == 1) sleep_ms(8);
    else if (OSS == 2) sleep_ms(14);
    else if (OSS == 3) sleep_ms(26);

    //turn 3 8 bits into a 24 bit also a little bitshift with the OSS as dictated by BMP datasheet
    uint8_t pressure_data[3];
    i2c_read_registers(BMP180_ADDR, BMP_REG_DATA, pressure_data, 3);
    pres = ((pressure_data[0] << 16) | (pressure_data[1] << 8) | pressure_data[2]) >> (8 - OSS);
}

void bmp180_read_n_convert(float &final_temp, float &final_pressure){
    
    //Just a bunch of calculations idk why but they are very long, all on bmp datasheet
    bmp180_read(baro_raw_temp, raw_pressure);

    //temp calculations
    int32_t x1 = (baro_raw_temp - AC6) * AC5 / 32768;
    int32_t x2 = (MC * 2048) / (x1 + MD);
    int32_t b5 = x1 + x2;
    final_temp = (b5 + 8) / 160.0f;

    //pressure calculations idk why its so long
    int32_t b6 = b5 - 4000;
    x1 = ((int32_t)B2 * ((b6 * b6) / 4096)) / 2048;
    x2 = ((int32_t)AC2 * b6) / 2048;
    int32_t x3 = x1 + x2;
    int32_t b3 = ((((int32_t)AC1 * 4 + x3) << OSS) + 2) / 4;

    x1 = ((int32_t)AC3 * b6) / 8192;
    x2 = ((int32_t)B1 * ((b6 * b6) / 4096)) / 65536;
    x3 = ((x1 + x2) + 2) / 4;
    uint32_t b4 = ((uint32_t)AC4 * (uint32_t)(x3 + 32768)) / 32768;
    uint32_t b7 = ((uint32_t)raw_pressure - (uint32_t)b3) * (50000 >> OSS);

    int32_t p;
    if (b7 < 0x80000000) {
        p = (b7 * 2) / b4;
    } else {
        p = (b7 / b4) * 2;
    }

    x1 = (p / 256) * (p / 256);
    x1 = (x1 * 3038) / 65536;
    x2 = (-7357 * p) / 65536;
    p = p + (x1 + x2 + 3791) / 16;

    final_pressure = p; // Pressure in Pascals
}


void hmc5883L_reset(){
    // global HMC_CONVERSION_VALUE;
    i2c_write_register(HMC5883L_ADDR, HMC_REG_CONFIG_A, HMC_DATA_CONFIG_A);
    i2c_write_register(HMC5883L_ADDR, HMC_REG_CONFIG_B, HMC_DATA_CONFIG_B);
    i2c_write_register(HMC5883L_ADDR, HMC_REG_MODE, HMC_DATA_MODE);

    if (HMC_DATA_CONFIG_B == 0x00) HMC_CONVERSION_VALUE = 1370;
    else if (HMC_DATA_CONFIG_B == 0x20) HMC_CONVERSION_VALUE = 1090.0;
    else if (HMC_DATA_CONFIG_B == 0x40) HMC_CONVERSION_VALUE = 820.0;
    else if (HMC_DATA_CONFIG_B == 0x60) HMC_CONVERSION_VALUE = 660.0;
    else if (HMC_DATA_CONFIG_B == 0x80) HMC_CONVERSION_VALUE = 440.0;
    else if (HMC_DATA_CONFIG_B == 0xA0) HMC_CONVERSION_VALUE = 390.0;
    else if (HMC_DATA_CONFIG_B == 0xC0) HMC_CONVERSION_VALUE = 330.0;
    else if (HMC_DATA_CONFIG_B == 0xE0) HMC_CONVERSION_VALUE = 230.0;
}

void hmc5883L_read(int16_t &mx, int16_t &my, int16_t &mz){
    uint8_t data[6];

    i2c_read_registers(HMC5883L_ADDR, HMC_REG_DATA_START, data, 6);

    mx = (data[0] << 8) | data[1];
    mz = (data[2] << 8) | data[3];
    my = (data[4] << 8) | data[5];
}

void mpu6050_reset(){
    // Enable with clock speed of gyro x
    i2c_write_register(MPU6050_ADDR, MPU_REG_PWR_MGMT_1, 0x01);

    //8g 
    i2c_write_register(MPU6050_ADDR, MPU_REG_ACCEL_CONFIG, 0x10);

    //500d/s
    i2c_write_register(MPU6050_ADDR, MPU_REG_GYRO_CONFIG, 0x08);
}

void mpu6050_read(int16_t &ax, int16_t &ay, int16_t &az, int16_t &temp, int16_t &gx, int16_t &gy, int16_t &gz){
    uint8_t buffer[14];
    i2c_read_registers(MPU6050_ADDR, MPU_REG_DATA_START, buffer, 14);

    ax = (buffer[0] << 8) | buffer[1];
    ay = (buffer[2] << 8) | buffer[3];
    az = (buffer[4] << 8) | buffer[5];

    temp = (buffer[6] << 8) | buffer[7];

    gx = (buffer[8] << 8) | buffer[9];
    gy = (buffer[10] << 8) | buffer[11];
    gz = (buffer[12] << 8) | buffer[13];
}

void mpu6050_calibrate(){
    printf("Calibrating... Leave the MPU6050 perfectly still and level!\n");

    const int num_samples = 1000;
    int64_t sum_ax = 0, sum_ay = 0, sum_az = 0;
    int64_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
    for(int i = 0; i < num_samples; i++){
        mpu6050_read(raw_ax, raw_ay, raw_az, mpu_raw_temp, raw_gx, raw_gy, raw_gz);
        sum_ax += raw_ax;
        sum_ay += raw_ay;
        sum_az += raw_az;
        sum_gx += raw_gx;
        sum_gy += raw_gy;
        sum_gz += raw_gz;
        
        sleep_ms(5);
    }
    offsets.ax = sum_ax / num_samples;
    offsets.ay = sum_ay / num_samples;
    offsets.gx = sum_gx / num_samples;
    offsets.gy = sum_gy / num_samples;
    offsets.gz = sum_gz / num_samples;

    offsets.az = (sum_az / num_samples) - 4096; 

    printf("Calibration complete!\n");

    printf("Offsets -> AX: %d, AY: %d, AZ: %d | GX: %d, GY: %d, GZ: %d\n", 
        offsets.ax, offsets.ay, offsets.az, offsets.gx, offsets.gy, offsets.gz);
}

void calculate_pitch_roll(uint8_t ax, uint8_t ay, uint8_t az, uint8_t gx, uint8_t gy, uint8_t gz, uint8_t loop_time, float &pitch, float &roll){
    float accelPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / M_PI;
    float accelRoll  = atan2(ay, az) * 180.0f / M_PI;

    float dt = loop_time / 1000.0f;

    pitch = pitch + gx * dt;
    roll  = roll  + gy * dt;

    // 5. Apply Complementary Filter (98% gyro, 2% accel)
    pitch = 0.98 * pitch + 0.02 * accelPitch;
    roll  = 0.98 * roll  + 0.02 * accelRoll;
}

void motors_setup(){
    //Motor Init
    int motors[] = {motor1A, motor1B, motor2A, motor2B, motor3A, motor3B, motor4A, motor4B};
    uint slices[8];

    for (int i = 0; i < 8; i ++){
        gpio_set_dir(motors[i], GPIO_OUT);
        gpio_set_function(motors[i], GPIO_FUNC_PWM);

        slices[i] = pwm_gpio_to_slice_num(motors[i]);
        pwm_set_wrap(slices[i], wrap);
        pwm_set_enabled(slices[i], true);
    }
}

#define LOOP_TIME_MS 50 //ms
uint32_t last_run = 0;
uint32_t current_time = to_ms_since_boot(get_absolute_time());
int main(){   
    stdio_init_all();

    // I2C init
    i2c_init(i2c_PORT, 100 * 1000);
    gpio_set_function(PIN_SCL, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SCL);
    gpio_pull_up(PIN_SDA);

    // Calibrations and resets
    nrf_reset();
    mpu6050_reset();
    hmc5883L_reset();
    sleep_ms(100);

    //Motor Setup
    gpio_set_function(MOTOR_PIN1, GPIO_FUNC_PWM);
    gpio_set_function(MOTOR_PIN2, GPIO_FUNC_PWM);
    gpio_set_function(MOTOR_PIN3, GPIO_FUNC_PWM);
    gpio_set_function(MOTOR_PIN4, GPIO_FUNC_PWM);

    uint8_t slice1 = pwm_gpio_to_slice_num(MOTOR_PIN1);
    uint8_t channel1 = pwm_gpio_to_channel(MOTOR_PIN1);
    
    uint8_t slice2 = pwm_gpio_to_slice_num(MOTOR_PIN2);
    uint8_t channel2 = pwm_gpio_to_channel(MOTOR_PIN2);

    uint8_t slice3 = pwm_gpio_to_slice_num(MOTOR_PIN3);
    uint8_t channel3 = pwm_gpio_to_channel(MOTOR_PIN3);
    
    uint8_t slice4 = pwm_gpio_to_slice_num(MOTOR_PIN4);
    uint8_t channel4 = pwm_gpio_to_channel(MOTOR_PIN4);

    pwm_set_clkdiv(slice1, PWM_DIVISOR);
    pwm_set_wrap(slice1, PWM_WRAP);

    pwm_set_clkdiv(slice3, PWM_DIVISOR);
    pwm_set_wrap(slice3, PWM_WRAP);


    // printf("Connect the battery.\n");
    // pwm_set_chan_level(slice1, channel1, 2000);
    // pwm_set_chan_level(slice2, channel2, 2040);

    // pwm_set_enabled(slice1, true);

    // sleep_ms(6000);
    printf("low\n");

    pwm_set_chan_level(slice1, channel1, MIN_THROTTLE);
    pwm_set_chan_level(slice2, channel2, MIN_THROTTLE + 40);
    pwm_set_chan_level(slice3, channel3, MIN_THROTTLE);
    pwm_set_chan_level(slice4, channel4, MIN_THROTTLE);

    pwm_set_enabled(slice1, true);
    pwm_set_enabled(slice3, true);

    mpu6050_calibrate();
    bmp180_read_calibration();
    
    sleep_ms(3000);

    uint8_t message[32] = {0};
    printf("CONFIG: %02X\n", nrf_read_reg(CONFIG));
    printf("RF_CH: %02X\n", nrf_read_reg(RF_CH));
    printf("RF_SETUP: %02X\n", nrf_read_reg(RF_SETUP));
    printf("STATUS: %02X\n", nrf_get_status());

    while (true) {
        current_time = to_ms_since_boot(get_absolute_time());
        if((current_time - last_run) > LOOP_TIME_MS){
            last_run = current_time;
            
            sleep_ms(4);
            uint8_t status = nrf_get_status();
            printf("STATUS: %02X\n", status);

            
            // gpio_put(PIN_CE, 0);
            // uint8_t rpd = nrf_read_reg(REG_RPD);
            // printf("RF signal received: %02X\n", rpd);

            // gpio_put(PIN_CE, 1); 

            if ((status & 0x40) == 0x40){
                nrf_read_payload(message);

                printf("Packet contents: ");
                for (int i = 0; i < 32; i++) {
                    printf("%02X ", message[i]);
                }
                printf("\n");
            }
            else{
                printf("Nothing to read yet!\n");
            }

            // printf("Accel\n");

            // for (uint16_t t = MIN_THROTTLE; t <= (MIN_THROTTLE + 1000); t += 10) {
            //     pwm_set_chan_level(slice1, channel1, t);
            //     pwm_set_chan_level(slice2, channel2, t);
            //     pwm_set_chan_level(slice3, channel3, t);
            //     pwm_set_chan_level(slice4, channel4, t);
            //     printf("Current speed: %d\n", t);
            //     sleep_ms(1000); 
            // }

            // // Hold at 40% throttle for 3 seconds
            // printf("hold\n");
            // sleep_ms(3000); 

            // // printf("Overdrive\n");
            // // for (uint16_t t = 2000; t <= 3000; t += 10) {
            // //     pwm_set_chan_level(slice1, channel1, t);
            // //     pwm_set_chan_level(slice2, channel2, t);
            // //     printf("current value: %d\n", t);
            // //     sleep_ms(500); 
            // // }

            // // // Hold at 40% throttle for 3 seconds
            // // printf("hold\n");
            // // sleep_ms(3000); 

            // printf("Stopping motor\n");
            // pwm_set_chan_level(slice1, channel1, MIN_THROTTLE);
            // pwm_set_chan_level(slice2, channel2, MIN_THROTTLE + 40);
            // pwm_set_chan_level(slice3, channel3, MIN_THROTTLE);
            // pwm_set_chan_level(slice4, channel4, MIN_THROTTLE);
            // sleep_ms(4000); // Keep stopped for 4 seconds

            // mpu6050_read(raw_ax, raw_ay, raw_az, mpu_raw_temp, raw_gx, raw_gy, raw_gz);
            
            // accel_x_g = (raw_ax - offsets.ax) / 4096.0;
            // accel_y_g = (raw_ay - offsets.ay) / 4096.0;
            // accel_z_g = (raw_az - offsets.az) / 4096.0;
            // mpu_temp_c = (mpu_raw_temp / 340.0) + 36.53;
            // gyro_x_d = (raw_gx - offsets.gx) / 65.5;
            // gyro_y_d = (raw_gy - offsets.gy) / 65.5;
            // gyro_z_d = (raw_gz - offsets.gz) / 65.5;

            // calculate_pitch_roll(accel_x_g, accel_y_g, accel_z_g, gyro_x_d, gyro_y_d, gyro_z_d, LOOP_TIME_MS, pitch, roll);

            // hmc5883L_read(raw_mx, raw_my, raw_mz);
            // magn_x_gs = raw_mx / HMC_CONVERSION_VALUE;
            // magn_y_gs = raw_my / HMC_CONVERSION_VALUE;
            // magn_z_gs = raw_mz / HMC_CONVERSION_VALUE;

            // bmp180_read_n_convert(baro_temp, pressure);


            // printf("Accel (g): X=%.2f Y=%.2f Z=%.2f | Temp of MPU: %.1f C | Gyro (deg/s): X=%.2f Y=%.2f Z=%.2f\n", 
            //     accel_x_g, accel_y_g, accel_z_g, mpu_temp_c, gyro_x_d, gyro_y_d, gyro_z_d);

            // printf("Magnet (gs): X=%.2f Y=%.2f Z=%.2f\n", 
            //     magn_x_gs, magn_y_gs, magn_z_gs);

            // printf("Temp(C): Temp=%.2f\n", baro_temp);

            // printf("Pressure(Pa): Pressure=%0.2f\n", pressure);

            // altitude = 44330 * (1 - pow((pressure / 101325.0f), 1/5.255));

            // printf("Altitude(m): %0.2f\n", altitude);
            // printf("Pitch: %0.2f\n", pitch);
            // printf("Roll: %0.2f\n", roll);
        }
    }
}