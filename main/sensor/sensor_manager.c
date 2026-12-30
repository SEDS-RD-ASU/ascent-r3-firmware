/**
 * @file sensor_manager.c
 * @brief Code responssible for processing sensor data during flight.
 */

#include "sensor_manager.h"
#include <math.h>

static const char *TAG = "SENSOR MANAGER";

#define IMU_ALIGNMENT_TIMEOUT_MS 5000
#define IMU_GRAVITY_CACHE_TIMEOUT_MS 1000
#define IMU_ALIGNMENT_POLL_INTERVAL_MS 10
#define IMU_ALIGNMENT_SAMPLE_COUNT 32
#define IMU_GRAVITY_MIN_NORM 0.8f
#define IMU_GRAVITY_MAX_NORM 1.2f
#define IMU_GRAVITY_STABLE_DOT 0.9961947f
#define IMU_GRAVITY_MATCH_DOT 0.98f

static bool simulator = false; // simulating flight?
static bool imu_body_frame_calibrated = false;
static float imu_to_body_quaternion[4];

static bmp_context_t bmp_ctx = {0};

bool barometer_data_ready = false;
bool imu_data_ready = true; // todo: implement ISR for IMU
bool gps_data_ready = true; // todo: implement ISR for GPS

// FAKE SENSOR DATA VARIABLES (FOR SOFTWARE-IN-THE-LOOP)
_Atomic barometer_sample_t sim_baro;
_Atomic barometer_velocity_t sim_baro_vel;
_Atomic acc_sample_t sim_low_g_acc;
_Atomic acc_sample_t sim_high_g_acc;
_Atomic grav_sample_t sim_grav;
_Atomic gyr_sample_t sim_gyr;
_Atomic gps_sample_t sim_gps;

static esp_err_t calibrate_imu_to_body(void);
static void transform_imu_vector_to_body(float *x, float *y, float *z);

// MARK: SENSOR INITIALIZATION
esp_err_t initialize_sensors(bool is_simulator)
{
    imu_body_frame_calibrated = false;

    if(is_simulator) {
        simulator = true;
        barometer_data_ready = true;
        imu_data_ready = true;
        gps_data_ready = true;
    } else {
        esp_err_t ret;
        i2c_port_t BMP390_I2C_PORT = R3_I2C1_PORT;
        i2c_port_t SAM_M10Q_I2C_PORT = R3_I2C0_PORT;
        spi_host_device_t LSM_SPI_HOST = SPI3_HOST;

        // Install ISR service
        ret = gpio_install_isr_service(0);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to install ISR service");
            return ret;
        }

        ret = bmp390_flight_init(BMP390_I2C_PORT, barometer_int_callback, &bmp_ctx);
        if(ret != ESP_OK) {ESP_LOGE(TAG, "FAILED TO INITIALIZE BMP390"); return ret;}

        vTaskDelay(pdMS_TO_TICKS(1000));

        ret = GPS_init(SAM_M10Q_I2C_PORT);
        if(ret != ESP_OK) {ESP_LOGE(TAG, "FAILED TO INITIALIZE SAM-M10Q"); return ret;}

        ret = lsm_flight_init(LSM_SPI_HOST);
        if(ret != ESP_OK) {ESP_LOGE(TAG, "FAILED TO INITIALIZE LSM6DSV320X"); return ret;}

        ret = calibrate_imu_to_body();
        if(ret != ESP_OK) {ESP_LOGE(TAG, "FAILED TO ALIGN IMU TO ROCKET BODY FRAME"); return ret;}

        ESP_LOGI(TAG, "SUCCESSFULLY INITIALIZED ALL SENSORS");
    }
    return ESP_OK;
}

void poll_baro(barometer_sample_t *pBaro)
{
    if(simulator) {
        barometer_sample_t temp_baro = atomic_load(&sim_baro);
        pBaro->timestamp = esp_timer_get_time();
        pBaro->pressure = temp_baro.pressure;
        pBaro->temperature = temp_baro.temperature;
        pBaro->altitude_agl = temp_baro.altitude_agl;
        pBaro->ground_altitude = temp_baro.ground_altitude;
    }
    else { 
        baro_double_t bmp390_out;
        bmp390_get_local(&bmp390_out);
        pBaro->timestamp = esp_timer_get_time();
        pBaro->pressure = bmp390_out.pressure;
        pBaro->temperature = bmp390_out.temperature;
        pBaro->altitude_agl = bmp390_out.alt;
        pBaro->ground_altitude = bmp390_ground_altitude();
    }
}

void barometer_int_callback(void *args)
{
    barometer_data_ready = true;
    portYIELD_FROM_ISR();
}

esp_err_t poll_gps(gps_sample_t *gps)
{
    if(simulator) {
        gps_sample_t temp_sam_m10q_data = atomic_load(&sim_gps);
        gps->timestamp = esp_timer_get_time();
        gps->UTCtstamp = temp_sam_m10q_data.UTCtstamp;
        gps->lat = temp_sam_m10q_data.lat;
        gps->lon = temp_sam_m10q_data.lon;
        gps->altitude_ellipsoid = temp_sam_m10q_data.altitude_ellipsoid;
        gps->altitude_msl = temp_sam_m10q_data.altitude_msl;
        gps->fixType = temp_sam_m10q_data.fixType;
        gps->num_sats = temp_sam_m10q_data.num_sats;
    }
    else {
        GPS_data_t sam_m10q_data;
        GPS_read(&sam_m10q_data);
        gps->timestamp = esp_timer_get_time();
        gps->UTCtstamp = sam_m10q_data.UTCtstamp;
        gps->lat = sam_m10q_data.lat;
        gps->lon = sam_m10q_data.lon;
        gps->altitude_ellipsoid = sam_m10q_data.height;
        gps->altitude_msl = sam_m10q_data.hMSL;
        gps->fixType = sam_m10q_data.fixType;
        gps->num_sats = sam_m10q_data.numSV;
    }

    return ESP_OK;
}

static esp_err_t poll_imu(acc_sample_t *high_g, acc_sample_t *low_g, grav_sample_t *grav, gyr_sample_t *gyr)
{
    if(simulator) {
        acc_sample_t temp_low_acc_data = atomic_load(&sim_low_g_acc);
        acc_sample_t temp_high_acc_data = atomic_load(&sim_high_g_acc);
        gyr_sample_t temp_gyr_sample = atomic_load(&sim_gyr);
        grav_sample_t temp_grav_sample = atomic_load(&sim_grav);
        int64_t timestamp = esp_timer_get_time();
        
        low_g->timestamp = timestamp;
        low_g->acc_x = temp_low_acc_data.acc_x;
        low_g->acc_y = temp_low_acc_data.acc_y;
        low_g->acc_z = temp_low_acc_data.acc_z;

        high_g->timestamp = timestamp;
        high_g->acc_x = temp_high_acc_data.acc_x;
        high_g->acc_y = temp_high_acc_data.acc_y;
        high_g->acc_z = temp_high_acc_data.acc_z;

        gyr->timestamp = timestamp;
        gyr->gyr_x = temp_gyr_sample.gyr_x;
        gyr->gyr_y = temp_gyr_sample.gyr_y;
        gyr->gyr_z = temp_gyr_sample.gyr_z;

        grav->timestamp = timestamp;
        grav->grav_x = temp_grav_sample.grav_x;
        grav->grav_y = temp_grav_sample.grav_y;
        grav->grav_z = temp_grav_sample.grav_z;
    }
    else {
        if (!imu_body_frame_calibrated) {
            return ESP_ERR_INVALID_STATE;
        }

        lsm_raw_data_t raw_imu_data;
        esp_err_t ret = lsm_get_local(&raw_imu_data);
        if(ret) return ret;
        int64_t timestamp = esp_timer_get_time();

        high_g->timestamp = timestamp;
        high_g->acc_x = raw_imu_data.highacc_x;
        high_g->acc_y = raw_imu_data.highacc_y;
        high_g->acc_z = raw_imu_data.highacc_z;

        low_g->timestamp = timestamp;
        low_g->acc_x = raw_imu_data.lowacc_x;
        low_g->acc_y = raw_imu_data.lowacc_y;
        low_g->acc_z = raw_imu_data.lowacc_z;

        gyr->timestamp = timestamp;
        gyr->gyr_x = raw_imu_data.gyr_x;
        gyr->gyr_y = raw_imu_data.gyr_y;
        gyr->gyr_z = raw_imu_data.gyr_z;

        grav->timestamp = timestamp;
        grav->grav_x = -raw_imu_data.gravity_x;
        grav->grav_y = raw_imu_data.gravity_y;
        grav->grav_z = -raw_imu_data.gravity_z;

        // Match gravity and gyro to the accelerometer Y-axis convention before alignment.
        gyr->gyr_y = -gyr->gyr_y;
        transform_imu_vector_to_body(&high_g->acc_x, &high_g->acc_y, &high_g->acc_z);
        transform_imu_vector_to_body(&low_g->acc_x, &low_g->acc_y, &low_g->acc_z);
        transform_imu_vector_to_body(&grav->grav_x, &grav->grav_y, &grav->grav_z);
        transform_imu_vector_to_body(&gyr->gyr_x, &gyr->gyr_y, &gyr->gyr_z);
    }

    return ESP_OK;
}

// MARK: BAROMETRIC VELOCITY CALCULATION
#define HISTORY_SIZE 3
#define VELOCITY_HISTORY_SIZE 10
#define DT 0.01f // 100hz or 10ms intervals

static float barometric_agl;
static float barometric_velocity;
static float average_barometric_velocity;

void baro_update(barometer_sample_t baro, barometer_velocity_t *baro_vel)
{
    static float agl_history[HISTORY_SIZE] = {0};  // Store the last 5 AGL readings

    static float velocity_samples[VELOCITY_HISTORY_SIZE] = {0};
    static int sample_index = 0;

    // Shift history
    for (int i = HISTORY_SIZE - 1; i > 0; i--) {
        agl_history[i] = agl_history[i - 1];
    }

    // Update with latest AGL
    agl_history[0] = baro.altitude_agl;
    barometric_agl = agl_history[0];

    // Compute first-order backward finite difference
    if (agl_history[1] != 0) {
        barometric_velocity = barometric_velocity*0.2 + ((agl_history[0] - agl_history[1]) / DT)*0.8;
    }

    // Update velocity samples
    velocity_samples[sample_index] = barometric_velocity;
    sample_index = (sample_index + 1) % VELOCITY_HISTORY_SIZE;

    float sum = 0;
    // Calculate the sum of all samples
    for (int i = 0; i < 10; i++) {
        sum += velocity_samples[i];
    }

    // Calculate the average velocity
    average_barometric_velocity = sum / 10.0;

    // printf("AGL: %f, Pressure: %f, Velocity: %f\n", agl_history[0], baro.pressure, barometric_velocity);

    baro_vel->altitude_agl = barometric_agl;
    baro_vel->velocity = barometric_velocity;
    baro_vel->average_velocity = average_barometric_velocity;
}

void poll_sensors(barometer_sample_t *pBaro, acc_sample_t *high_g, acc_sample_t *low_g, grav_sample_t *grav, gyr_sample_t *gyr, gps_sample_t *gps)
{
    if (barometer_data_ready) {
        poll_baro(pBaro);
        barometer_data_ready = true; // Temporarily disabled interrupt reset for preformance testing
        if(simulator)
        {
            barometer_data_ready = true;
        }
    }
    if (imu_data_ready){
        poll_imu(high_g, low_g, grav, gyr);
    }
    if (gps_data_ready){
        // poll_gps(gps);
    }
}

void feed_fake_flight_data(barometer_sample_t baro, barometer_velocity_t baro_vel, acc_sample_t high_g, acc_sample_t low_g, grav_sample_t grav, gyr_sample_t gyr, gps_sample_t gps)
{
    // Atomic store all these variables
    atomic_store(&sim_baro, baro);
    atomic_store(&sim_baro_vel, baro_vel);
    atomic_store(&sim_high_g_acc, high_g);
    atomic_store(&sim_low_g_acc, low_g);
    atomic_store(&sim_grav, grav);  
    atomic_store(&sim_gyr, gyr);
    atomic_store(&sim_gps, gps);
}


// MARK: IMU BODY-FRAME ALIGNMENT
static float vector_norm(const float vector[3])
{
    return sqrtf(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
}

static void correct_imu_gravity_axes(float *x, float *y)
{
    float sensor_x = *x;
    float sensor_y = *y;

    *x = -0.707106f * (sensor_x + sensor_y);
    *y = 0.707106f * (sensor_x - sensor_y);
}

static bool set_imu_to_body_quaternion(const float gravity[3])
{
    float norm = vector_norm(gravity);
    if (!isfinite(norm) || norm < IMU_GRAVITY_MIN_NORM
        || norm > IMU_GRAVITY_MAX_NORM) {
        return false;
    }

    float quaternion[4] = {
        1.0f - gravity[0] / norm,
        0.0f,
        -gravity[2] / norm,
        gravity[1] / norm,
    };
    norm = sqrtf(quaternion[0] * quaternion[0] + quaternion[1] * quaternion[1]
               + quaternion[2] * quaternion[2] + quaternion[3] * quaternion[3]);
    if (!isfinite(norm)) {
        return false;
    }

    if (norm < 1e-6f) {
        quaternion[0] = 0.0f;
        quaternion[1] = 0.0f;
        quaternion[2] = 1.0f;
        quaternion[3] = 0.0f;
        norm = 1.0f;
    }

    for (int i = 0; i < 4; i++) {
        imu_to_body_quaternion[i] = quaternion[i] / norm;
    }
    return true;
}

static esp_err_t calibrate_imu_to_body(void)
{
    float gravity_sum[3] = {0.0f, 0.0f, 0.0f};
    float gravity_reference[3] = {0.0f, 0.0f, 0.0f};
    int stable_samples = 0;
    int elapsed_ms = 0;

    while (elapsed_ms < IMU_ALIGNMENT_TIMEOUT_MS
           && stable_samples < IMU_ALIGNMENT_SAMPLE_COUNT) {
        lsm_raw_data_t sample = {0};
        esp_err_t ret = lsm_get_gravity_from_fifo(&sample);

        if (ret == ESP_OK) {
            correct_imu_gravity_axes(&sample.gravity_x, &sample.gravity_y);
            sample.gravity_x = -sample.gravity_x;
            sample.gravity_y = -sample.gravity_y;
            sample.gravity_z = -sample.gravity_z;
            float norm = sqrtf(sample.gravity_x * sample.gravity_x
                             + sample.gravity_y * sample.gravity_y
                             + sample.gravity_z * sample.gravity_z);

            if (isfinite(norm) && norm >= IMU_GRAVITY_MIN_NORM
                && norm <= IMU_GRAVITY_MAX_NORM) {
                float current[3] = {
                    sample.gravity_x / norm,
                    sample.gravity_y / norm,
                    sample.gravity_z / norm,
                };
                float alignment = current[0] * gravity_reference[0]
                                + current[1] * gravity_reference[1]
                                + current[2] * gravity_reference[2];

                if (stable_samples > 0 && alignment < IMU_GRAVITY_STABLE_DOT) {
                    stable_samples = 0;
                    gravity_sum[0] = gravity_sum[1] = gravity_sum[2] = 0.0f;
                }
                if (stable_samples == 0) {
                    gravity_reference[0] = current[0];
                    gravity_reference[1] = current[1];
                    gravity_reference[2] = current[2];
                }

                gravity_sum[0] += current[0];
                gravity_sum[1] += current[1];
                gravity_sum[2] += current[2];
                stable_samples++;
            } else {
                stable_samples = 0;
                gravity_sum[0] = gravity_sum[1] = gravity_sum[2] = 0.0f;
            }
        } else if (ret != ESP_ERR_NOT_FOUND) {
            return ret;
        }

        if (stable_samples < IMU_ALIGNMENT_SAMPLE_COUNT) {
            vTaskDelay(pdMS_TO_TICKS(IMU_ALIGNMENT_POLL_INTERVAL_MS));
            elapsed_ms += IMU_ALIGNMENT_POLL_INTERVAL_MS;
        }
    }

    if (stable_samples < IMU_ALIGNMENT_SAMPLE_COUNT) {
        ESP_LOGE(TAG, "No stable IMU gravity vector; keep the rocket still and vertical");
        return ESP_ERR_INVALID_STATE;
    }

    float average_gravity[3] = {
        gravity_sum[0] / stable_samples,
        gravity_sum[1] / stable_samples,
        gravity_sum[2] / stable_samples,
    };
    float average_norm = vector_norm(average_gravity);
    if (!isfinite(average_norm) || average_norm < IMU_GRAVITY_MIN_NORM) {
        ESP_LOGE(TAG, "Invalid IMU gravity average");
        return ESP_ERR_INVALID_STATE;
    }
    for (int i = 0; i < 3; i++) {
        average_gravity[i] /= average_norm;
    }

    if (!set_imu_to_body_quaternion(average_gravity)) {
        ESP_LOGE(TAG, "Invalid IMU gravity vector");
        return ESP_ERR_INVALID_STATE;
    }

    // Wait until the driver's cached gravity is based on a real FIFO sample.
    for (elapsed_ms = 0; elapsed_ms < IMU_GRAVITY_CACHE_TIMEOUT_MS;
         elapsed_ms += IMU_ALIGNMENT_POLL_INTERVAL_MS) {
        lsm_raw_data_t sample = {0};
        esp_err_t ret = lsm_get_local(&sample);
        if (ret != ESP_OK) {
            return ret;
        }

        float current[3] = {-sample.gravity_x, sample.gravity_y, -sample.gravity_z};
        float norm = vector_norm(current);
        if (isfinite(norm) && norm >= IMU_GRAVITY_MIN_NORM
            && norm <= IMU_GRAVITY_MAX_NORM) {
            float alignment = (current[0] * average_gravity[0]
                             + current[1] * average_gravity[1]
                             + current[2] * average_gravity[2]) / norm;
            if (alignment >= IMU_GRAVITY_MATCH_DOT) {
                imu_body_frame_calibrated = true;
                return ESP_OK;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(IMU_ALIGNMENT_POLL_INTERVAL_MS));
    }

    ESP_LOGE(TAG, "IMU gravity cache did not match the alignment sample");
    return ESP_ERR_INVALID_STATE;
}

static void transform_imu_vector_to_body(float *x, float *y, float *z)
{
    float sensor_x = *x;
    float sensor_y = *y;
    float sensor_z = *z;
    float qx = imu_to_body_quaternion[1];
    float qy = imu_to_body_quaternion[2];
    float qz = imu_to_body_quaternion[3];
    float qw = imu_to_body_quaternion[0];
    float tx = 2.0f * (qy * sensor_z - qz * sensor_y);
    float ty = 2.0f * (qz * sensor_x - qx * sensor_z);
    float tz = 2.0f * (qx * sensor_y - qy * sensor_x);

    *x = sensor_x + qw * tx + qy * tz - qz * ty;
    *y = sensor_y + qw * ty + qz * tx - qx * tz;
    *z = sensor_z + qw * tz + qx * ty - qy * tx;
}
