#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define I2C_PORT i2c0
#define PIN_SDA 0
#define PIN_SCL 1

const uint8_t MPU6050_ADDR = 0x68;
const uint8_t HMC5883L_ADDR = 0x1E;
const uint8_t BMP180_ADDR = 0x77;

const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_ACCEL_XOUT_H = 0x3B; 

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

void mpu6050_reset(){
    uint8_t buf[] = {REG_PWR_MGMT_1, 0x01};
    i2c_write_blocking(I2C_PORT, MPU6050_ADDR, buf, 2, false);
}

void mpu6050_read(int16_t &ax, int16_t &ay, int16_t &az, int16_t &temp, int16_t &gx, int16_t &gy, int16_t &gz){
    uint8_t buffer[14];

    i2c_write_blocking(I2C_PORT, MPU6050_ADDR, &REG_ACCEL_XOUT_H, 1, true);

    i2c_read_blocking(I2C_PORT, MPU6050_ADDR, buffer, 14, false);

    ax = (buffer[0] << 8) | buffer[1];
    ay = (buffer[2] << 8) | buffer[3];
    az = (buffer[4] << 8) | buffer[5];

    temp = (buffer[6] << 8) | buffer[7];

    gx = (buffer[8] << 8) | buffer[9];
    gy = (buffer[10] << 8) | buffer[11];
    gz = (buffer[12] << 8) | buffer[13];
}

int main(){   
    stdio_init_all();

    i2c_init(I2C_PORT, 400 * 1000);
    gpio_set_function(PIN_SCL, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SCL);
    gpio_pull_up(PIN_SDA);

    mpu6050_reset();

    int16_t raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz;

    while (true) {

        mpu6050_read(raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz);
        
        accel_x_g = raw_ax / 16384.0;
        accel_y_g = raw_ay / 16384.0;
        accel_z_g = raw_az / 16384.0;
        mpu_temp_c = (raw_temp / 340.0) + 36.53;
        gyro_x_d = raw_gx / 131.0;
        gyro_y_d = raw_gy / 131.0;
        gyro_z_d = raw_gz / 131.0;
        // magn_x_gs;
        // magn_y_gs;
        // magn_z_gs;
        // pressure;
        // baro_temp;
        
        printf("Accel (g): X=%.2f Y=%.2f Z=%.2f | Temp: %.1f C | Gyro (deg/s): X=%.2f Y=%.2f Z=%.2f\n", 
               accel_x_g, accel_y_g, accel_z_g, mpu_temp_c, gyro_x_d, gyro_y_d, gyro_z_d);

        sleep_ms(100);

    }
}

