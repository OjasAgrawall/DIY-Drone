#include <stdio.h>
#include "pico/stdlib.h"
#include "cmath"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/pwm.h"

// IMU (HW-290)
#define i2c_PORT i2c1
#define PIN_SDA 14
#define PIN_SCL 15

//MPU6050 accel / gyro
const uint8_t MPU6050_ADDR = 0x68;

const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_MPUDATA_START = 0x3B; 

const uint8_t REG_GYRO_CONFIG = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;

int16_t raw_ax, raw_ay, raw_az, mpu_raw_temp, raw_gx, raw_gy, raw_gz;

struct MPUOffsets {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} offsets;

//HMC5883L magnet
const uint8_t HMC5883L_ADDR = 0x1E;

const uint8_t REG_CONFIG_A = 0x00;
const uint8_t REG_MODE = 0x02;
const uint8_t REG_HMCDATA_START = 0x03;

int16_t raw_mx, raw_my, raw_mz;

//pressure and actual temp
const uint8_t BMP180_ADDR = 0x77;

const uint8_t REG_CALIB = 0xAA;
const uint8_t REG_CONTROL = 0xF4;
const uint8_t REG_DATA = 0xF6;
const uint8_t CMD_READ_TEMP = 0x2E;
//Over sampling size 1 is standard, just means more accurate measurements but much longer, other values (0,1,2,3)
#define OSS 1

int16_t baro_raw_temp;
int32_t raw_pressure;

//calibrated values to be brought from sensor
int16_t AC1, AC2, AC3, B1, B2, MB, MC, MD;
uint16_t AC4, AC5, AC6;

//ALL THE DATA ! yay
float accel_x_g;
float accel_y_g;
float accel_z_g;
float mpu_temp_c;
float gyro_x_d;
float gyro_y_d;
float gyro_z_d;
float magn_x_gs;
float magn_y_gs;
float magn_z_gs;
float pressure;
float baro_temp;

//Transceiver(NRF24L01)
uint8_t message[8] = {'I', 'L', 'I', 'C', 'K', 'D', 'I', 'H'};

#define spi_PORT spi1
#define SCK_PIN 10
#define TX_PIN 11
#define RX_PIN 12
#define CSN_PIN 13
#define CE_PIN 16
#define IRQ_PIN 17


// Motors 
#define motor1A 6
#define motor1B 7 

#define motor2A 8 
#define motor2B 9 

#define motor3A 18
#define motor3B 19

#define motor4A 20
#define motor4B 21

#define wrap 1000


//helper functions to read and write in spi
// void spi_read_registers(uint8_t device, uint8_t reg, uint8_t *buffer, size_t len){}

// void spi_write_register(uint8_t device, uint8_t reg, uint8_t val){}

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
    i2c_write_register(BMP180_ADDR, REG_CONTROL, CMD_READ_TEMP);
    sleep_ms(5);

    //read 16bit temp
    temp = i2c_read_u16(BMP180_ADDR, REG_DATA);

    // Pressure different accuracies but takes more time
    uint8_t resolution = 0x34;
    if (OSS == 0) resolution = 0x34;
    else if(OSS == 1) resolution = 0x74;
    else if (OSS == 2) resolution = 0x84;
    else if (OSS == 3) resolution = 0xF4;
    // tell BMP to get the pressure at resolution
    i2c_write_register(BMP180_ADDR, REG_CONTROL, resolution);
    if (OSS == 0) sleep_ms(5);
    else if (OSS == 1) sleep_ms(8);
    else if (OSS == 2) sleep_ms(14);
    else if (OSS == 3) sleep_ms(26);

    //turn 3 8 bits into a 24 bit also a little bitshift with the OSS as dictated by BMP datasheet
    uint8_t pressure_data[3];
    i2c_read_registers(BMP180_ADDR, REG_DATA, pressure_data, 3);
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
    int32_t b3 = ((((int32_t)AC1 * 4 + x3) << OSS) + 2) >> 2;

    x1 = ((int32_t)AC3 * b6) / 8192;
    x2 = ((int32_t)B1 * ((b6 * b6) / 4096)) / 65536;
    x3 = ((x1 + x2) + 2) / 4;
    uint32_t b4 = ((uint32_t)AC4 * (uint32_t)(x3 + 32768)) / 32768;
    uint32_t b7 = ((uint32_t)raw_pressure - (uint32_t)b3) * (50000 >> OSS);

    int32_t p;
    if (b7 < 0x80000000) {
        p = (b7 << 1) / b4;
    } else {
        p = (b7 / b4) << 1;
    }

    x1 = (p / 256) * (p / 256);
    x1 = (x1 * 3038) / 65536;
    x2 = (-7357 * p) / 65536;
    p = p + (x1 + x2 + 3791) / 16;

    final_pressure = p / 100.0f;
}


void hmc5883L_reset(){
    //Enable with 8 samples average 011 + 15Hz(deaulft) 10000 
    i2c_write_register(HMC5883L_ADDR, REG_CONFIG_A, 0x70);

    //Either 0x00 for continuous 0x01 for single or 0x02 for idle
    i2c_write_register(HMC5883L_ADDR, REG_MODE, 0x00);
}

void hmc5883L_read(int16_t &mx, int16_t &my, int16_t &mz){
    uint8_t data[6];

    i2c_read_registers(HMC5883L_ADDR, REG_HMCDATA_START, data, 6);

    mx = (data[0] << 8) | data[1];
    my = (data[2] << 8) | data[3];
    mz = (data[4] << 8) | data[5];

}


void mpu6050_reset(){
    // Enable with clock speed of gyro x
    i2c_write_register(MPU6050_ADDR, REG_PWR_MGMT_1, 0x01);

    //8g 
    i2c_write_register(MPU6050_ADDR, REG_ACCEL_CONFIG, 0x10);

    //500d/s
    i2c_write_register(MPU6050_ADDR, REG_GYRO_CONFIG, 0x08);
}

void mpu6050_read(int16_t &ax, int16_t &ay, int16_t &az, int16_t &temp, int16_t &gx, int16_t &gy, int16_t &gz){
    uint8_t buffer[14];
    i2c_read_registers(MPU6050_ADDR, REG_MPUDATA_START, buffer, 14);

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


float calculate_yaw(float mx, float my){
    float yaw_radians = atan2(mx, my);
    if (yaw_radians < 0) {
        yaw_radians += 2.0f * M_PI; //
    }

    return yaw_radians * 180/M_PI;
}

float calculate_pitch(float ax, float ay, float az){
    return atan2(ay, sqrt(az * az + ax * ax)) * 180/M_PI;
}

float calculate_roll(float ax, float ay, float az){
    return atan2(ax, sqrt(az * az + ay * ay)) * 180/M_PI;
}

float calculate_height(){
    return 1.0;
}

int main(){   
    stdio_init_all();

    // I2C init
    i2c_init(i2c_PORT, 100 * 1000);
    gpio_set_function(PIN_SCL, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SCL);
    gpio_pull_up(PIN_SDA);

    //SPI Init
    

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

    // Calibrations and resets
    mpu6050_reset();
    sleep_ms(3000);

    // mpu6050_calibrate();
    bmp180_read_calibration();
    
    while (true) {
        
        // CW
        pwm_set_chan_level(slices[2], pwm_gpio_to_channel(motor2A), 0); 
        pwm_set_chan_level(slices[6], pwm_gpio_to_channel(motor4A), 0);

         pwm_set_chan_level(slices[3], pwm_gpio_to_channel(motor2B), 200);
        pwm_set_chan_level(slices[7], pwm_gpio_to_channel(motor4B), 200);

        //CCW
        pwm_set_chan_level(slices[0], pwm_gpio_to_channel(motor1A), 200);
        pwm_set_chan_level(slices[4], pwm_gpio_to_channel(motor3A), 200);

        pwm_set_chan_level(slices[1], pwm_gpio_to_channel(motor1B), 0);
        pwm_set_chan_level(slices[5], pwm_gpio_to_channel(motor3B), 0);

        
       




        // for(int i = 0; i < 1000; i ++){
        //     pwm_set_chan_level(slices[0], pwm_gpio_to_channel(motor1A), i);
        //     pwm_set_chan_level(slices[2], pwm_gpio_to_channel(motor2A), i);
        //     pwm_set_chan_level(slices[4], pwm_gpio_to_channel(motor3A), i);
        //     pwm_set_chan_level(slices[6], pwm_gpio_to_channel(motor4A), i);
        //     sleep_ms(10);
        // }

        // for(int i = 1000; i > 0 ; i --){
        //     pwm_set_chan_level(slices[0], pwm_gpio_to_channel(motor1A), i);
        //     pwm_set_chan_level(slices[2], pwm_gpio_to_channel(motor2A), i);
        //     pwm_set_chan_level(slices[4], pwm_gpio_to_channel(motor3A), i);
        //     pwm_set_chan_level(slices[6], pwm_gpio_to_channel(motor4A), i);
        //     sleep_ms(10);
        // }


        // mpu6050_read(raw_ax, raw_ay, raw_az, mpu_raw_temp, raw_gx, raw_gy, raw_gz);
        
        // accel_x_g = (raw_ax - offsets.ax) / 4096.0;
        // accel_y_g = (raw_ay - offsets.ay) / 4096.0;
        // accel_z_g = (raw_az - offsets.az) / 4096.0;
        // mpu_temp_c = (mpu_raw_temp / 340.0) + 36.53;
        // gyro_x_d = (raw_gx - offsets.gx) / 65.5;
        // gyro_y_d = (raw_gy - offsets.gy) / 65.5;
        // gyro_z_d = (raw_gz - offsets.gz) / 65.5;

        // hmc5883L_read(raw_mx, raw_my, raw_mz);
        // magn_x_gs = raw_mx * 0.00092f;
        // magn_y_gs = raw_my * 0.00092f;
        // magn_z_gs = raw_mz * 0.00092f;

        // bmp180_read_n_convert(baro_temp, pressure);


        // printf("\n");
        // printf("Accel (g): X=%.2f Y=%.2f Z=%.2f | Temp of MPU: %.1f C | Gyro (deg/s): X=%.2f Y=%.2f Z=%.2f\n", 
        //        accel_x_g, accel_y_g, accel_z_g, mpu_temp_c, gyro_x_d, gyro_y_d, gyro_z_d);

        // printf("Magnet (gs): X=%.2f Y=%.2f Z=%.2f\n", 
        //        magn_x_gs, magn_y_gs, magn_z_gs);

        // printf("Temp(C): Temp=%.2f\n", baro_temp);

        // printf("Pressure(kPa): Pressure=%.2f\n", pressure);
        


        // calculate_yaw();
        // calculate_pitch();
        // calculate_roll();
        // calculate_height();

        sleep_ms(50);
    }
}