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

const uint8_t REG_GYRO_CONFIG = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;

int16_t raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz;

struct MPUOffsets {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} offsets;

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

void write_register(uint8_t device, uint8_t reg, uint8_t val){
    uint8_t buf[2] = {reg, val};
    i2c_write_blocking(I2C_PORT, device, buf, 2, false);
}

void mpu6050_reset(){
    // Enable with clock speed of gyro x
    write_register(MPU6050_ADDR, REG_PWR_MGMT_1, 0x01);

    //8g
    write_register(MPU6050_ADDR, REG_ACCEL_CONFIG, 0x10);

    //500d/s
    write_register(MPU6050_ADDR, REG_GYRO_CONFIG, 0x08);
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


void mpu6050_calibrate(){
    printf("Calibrating... Leave the MPU6050 perfectly still and level!\n");

    const int num_samples = 1000;
    int64_t sum_ax = 0, sum_ay = 0, sum_az = 0;
    int64_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
    for(int i = 0; i < num_samples; i++){
        mpu6050_read(raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz);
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

int main(){   
    stdio_init_all();

    i2c_init(I2C_PORT, 400 * 1000);
    gpio_set_function(PIN_SCL, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SCL);
    gpio_pull_up(PIN_SDA);
    mpu6050_reset();
    sleep_ms(3000);

    mpu6050_calibrate();


    while (true) {

        mpu6050_read(raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz);
        
        accel_x_g = (raw_ax - offsets.ax) / 4096.0;
        accel_y_g = (raw_ay - offsets.ay) / 4096.0;
        accel_z_g = (raw_az - offsets.az) / 4096.0;
        mpu_temp_c = (raw_temp / 340.0) + 36.53;
        gyro_x_d = (raw_gx - offsets.gx) / 65.5;
        gyro_y_d = (raw_gy - offsets.gy) / 65.5;
        gyro_z_d = (raw_gz - offsets.gz) / 65.5;
        // magn_x_gs;
        // magn_y_gs;
        // magn_z_gs;
        // pressure;
        // baro_temp;
        
        printf("Accel (g): X=%.2f Y=%.2f Z=%.2f | Temp: %.1f C | Gyro (deg/s): X=%.2f Y=%.2f Z=%.2f\n", 
               accel_x_g, accel_y_g, accel_z_g, mpu_temp_c, gyro_x_d, gyro_y_d, gyro_z_d);

        sleep_ms(50);

    }
}

