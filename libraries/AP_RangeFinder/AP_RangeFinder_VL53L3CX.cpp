/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  driver for ST VL53L3CX lidar
 */
#include "AP_RangeFinder_VL53L3CX.h"

#if AP_RANGEFINDER_VL53L3CX_ENABLED

#include <utility>
#include <stdio.h>

#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

static const uint8_t MEASUREMENT_TIME_MS = 50;

/**
 * Construct a VL53L3CX rangefinder backend.
 *
 * @param _state frontend state owned by AP_RangeFinder.
 * @param _params parameter set for this rangefinder instance.
 * @param _dev I2C device used to communicate with the sensor.
 */
AP_RangeFinder_VL53L3CX::AP_RangeFinder_VL53L3CX(RangeFinder::RangeFinder_State &_state,
                                                 AP_RangeFinder_Params &_params,
                                                 AP_HAL::OwnPtr<AP_HAL::I2CDevice> _dev)
    : AP_RangeFinder_Backend(_state, _params)
    , dev(std::move(_dev))
    , sensor(dev.get())
    , i2c_address(0)
    , sum_mm(0)
    , counter(0)
{
}

/**
 * Probe and initialise a VL53L3CX backend on an I2C device.
 *
 * @param _state frontend state owned by AP_RangeFinder.
 * @param _params parameter set for this rangefinder instance.
 * @param dev I2C device to probe.
 * @param address 7-bit I2C address configured for this sensor
 * @return new backend on success, nullptr on failure.
 */
AP_RangeFinder_Backend *AP_RangeFinder_VL53L3CX::detect(RangeFinder::RangeFinder_State &_state,
                                                        AP_RangeFinder_Params &_params,
                                                        AP_HAL::OwnPtr<AP_HAL::I2CDevice> dev,
                                                        uint8_t address)
{
    if (!dev) {
        return nullptr;
    }

    AP_RangeFinder_VL53L3CX *sensor =
        NEW_NOTHROW AP_RangeFinder_VL53L3CX(_state, _params, std::move(dev));

    if (sensor == nullptr) {
        return nullptr;
    }
    sensor->i2c_address = address;
    sensor->dev->get_semaphore()->take_blocking();

    const bool success = sensor->check_id() && sensor->init(address);

    sensor->dev->get_semaphore()->give();

    if (!success) {
        delete sensor;
        return nullptr;
    }

    return sensor;
}

/**
 * Read one byte from a 16-bit VL53L3CX register.
 *
 * @param reg register address.
 * @param value output byte read from the register.
 * @return true if the I2C transfer completed successfully.
 */
bool AP_RangeFinder_VL53L3CX::read_register(uint16_t reg, uint8_t &value)
{
    const uint8_t reg_buf[2] {
        uint8_t(reg >> 8),
        uint8_t(reg & 0xFF)
    };
    return dev->transfer(reg_buf, sizeof(reg_buf), &value, 1);
}

/**
 * Write one byte to a 16-bit VL53L3CX register.
 *
 * @param reg register address.
 * @param value byte to write.
 * @return true if the I2C transfer completed successfully.
 */
bool AP_RangeFinder_VL53L3CX::write_register(uint16_t reg, uint8_t value)
{
    const uint8_t buf[3] {
        uint8_t(reg >> 8),
        uint8_t(reg & 0xFF),
        value
    };
    return dev->transfer(buf, sizeof(buf), nullptr, 0);
}

/**
 * Perform a soft reset of the sensor.
 *
 * @return true when the reset register writes completed successfully.
 */
bool AP_RangeFinder_VL53L3CX::reset(void)
{
    if (!write_register(VL53LX_SOFT_RESET, 0x00)) {
        return false;
    }
    hal.scheduler->delay(2);
    if (!write_register(VL53LX_SOFT_RESET, 0x01)) {
        return false;
    }
    hal.scheduler->delay(100);
    return true;
}

/**
 * Verify that the connected device reports the expected VL53L3CX ID.
 *
 * @return true when model and module ID registers match VL53L3CX.
 */
bool AP_RangeFinder_VL53L3CX::check_id(void)
{
    uint8_t model_id = 0;
    uint8_t module_type = 0;

    if (!read_register(0x010F, model_id) ||
        !read_register(0x0110, module_type)) {
        return false;
    }

    if (model_id != 0xEA || module_type != 0xAA) {
        return false;
    }

    printf("Detected VL53L3CX[0x%02x] on bus 0x%x\n", unsigned(i2c_address), unsigned(dev->get_bus_id()));
    return true;
}

/**
 * Configure the ST API wrapper and start periodic ranging.
 *
 * @param address [in] 7-bit I2C address used by the selected sensor.
 * @retval true when sensor initialisation and measurement start succeeded.
 * @retval false when startup is unsafe after a watchdog reset, sensor reset
 *         fails, ST API setup fails, or periodic measurement cannot be started.
 */
bool AP_RangeFinder_VL53L3CX::init(uint8_t address)
{
    if (hal.util->was_watchdog_armed()) {
        return false;
    }

    dev->set_retries(3);

    sensor.begin();

    const uint8_t st_api_addr = address << 1;
    VL53LX_Error status = sensor.InitSensorAtAddress(st_api_addr);
    if (status != VL53LX_ERROR_NONE) {
        printf("VL53L3CX[0x%02x]: InitSensorAtAddress failed status=%d\n", unsigned(address), int(status));
        return false;
    }

    i2c_address = address;

    status = sensor.VL53LX_SetDistanceMode(VL53LX_DISTANCEMODE_LONG);
    if (status != VL53LX_ERROR_NONE) {
        printf("VL53L3CX[0x%02x]: SetDistanceMode failed status=%d\n", unsigned(i2c_address), int(status));
        return false;
    }

    status = sensor.VL53LX_SetMeasurementTimingBudgetMicroSeconds(40000);
    if (status != VL53LX_ERROR_NONE) {
        printf("VL53L3CX[0x%02x]: SetTimingBudget failed status=%d\n", unsigned(i2c_address), int(status));
        return false;
    }

    /*status = sensor.VL53LX_ClearInterruptAndStartMeasurement();
    if (status != VL53LX_ERROR_NONE) {
        printf("VL53L3CX[0x%02x]: InitialStart failed status=%d\n", unsigned(i2c_address), int(status));
        return false;
    }
    hal.scheduler->delay(100);*/

    status = sensor.VL53LX_StartMeasurement();
    if (status != VL53LX_ERROR_NONE) {
        printf("VL53L3CX[0x%02x]: StartMeasurement failed status=%d\n", unsigned(i2c_address), int(status));
        return false;
    }
    hal.console->printf("VL53 0x%02x StartMeasurement status=%d\n",
       address, status);
    hal.scheduler->delay(MEASUREMENT_TIME_MS);

    dev->register_periodic_callback(MEASUREMENT_TIME_MS * 1000,
                                    FUNCTOR_BIND_MEMBER(&AP_RangeFinder_VL53L3CX::timer, void));

    return true;
}

/**
 * Check whether a VL53LX target status represents a usable range.
 * Accept all valid, warning, and clipped measurements unless it is a clear failure.
 *
 * @param status [in] ST API range status for one target.
 * @retval true when the target range should be accepted.
 * @retval false when the target status represents a hardware or fatal failure.
 */
bool AP_RangeFinder_VL53L3CX::range_status_ok(uint8_t status)
{
    switch (status) {
    case VL53LX_RANGESTATUS_RANGE_VALID:                    // 0
    case VL53LX_RANGESTATUS_SIGMA_FAIL:                     // 1: Sigma warning (usable)
    case VL53LX_RANGESTATUS_SIGNAL_FAIL:                    // 2: Low signal warning (usable)
    case VL53LX_RANGESTATUS_RANGE_VALID_MIN_RANGE_CLIPPED:  // 3: Target close to min range (usable)
    case VL53LX_RANGESTATUS_OUTOFBOUNDS_FAIL:               // 4: Beyond max range (>3m, usable)
    case VL53LX_RANGESTATUS_RANGE_VALID_NO_WRAP_CHECK_FAIL: // 6: No wrap check fail (usable)
    case VL53LX_RANGESTATUS_RANGE_VALID_MERGED_PULSE:       // 11: Merged pulse (usable)
    case VL53LX_RANGESTATUS_TARGET_PRESENT_LACK_OF_SIGNAL:  // 12: Target present (usable)
    case VL53LX_RANGESTATUS_MIN_RANGE_FAIL:                 // 13: Close distance (usable)
        return true;
    }

    return false;
}

static uint32_t last_print_ms[2] {};

/**
 * Read the latest multi-target measurement and choose the highest confidence range.
 *
 * @param reading_mm [in/out] valid target range in millimetres.
 * @retval true when a valid range was read.
 * @retval false when data is not ready or no usable target range is present.
 */
bool AP_RangeFinder_VL53L3CX::get_reading(uint16_t &reading_mm)
{
    uint8_t ready = 0;
    const uint8_t idx = (i2c_address == 0x30) ? 0 : 1;
    VL53LX_Error status = sensor.VL53LX_GetMeasurementDataReady(&ready);
    /*hal.console->printf("0x%02x ready=%u INT=%u\n",
       i2c_address, ready,
       hal.gpio->read(i2c_address == 0x30
           ? 6
           : 8));*/
    if (AP_HAL::millis() - last_print_ms[idx] > 1000) {
        hal.console->printf("VL53L3CX 0x%02x: ready=%u status=%d\n",
            i2c_address, ready, int(status));
        last_print_ms[idx] = AP_HAL::millis();
    }
    if (status != VL53LX_ERROR_NONE) {
        sensor.VL53LX_ClearInterruptAndStartMeasurement();
        return false;
    }
    if (ready == 0) {
        return false;
    }

    VL53LX_MultiRangingData_t ranging_data;
    status = sensor.VL53LX_GetMultiRangingData(&ranging_data);
    hal.console->printf("VL53 0x%02x stream_count=%u objects=%u\n",
       i2c_address,
       ranging_data.StreamCount,
       ranging_data.NumberOfObjectsFound);

    // Always clear interrupt and trigger next continuous measurement to prevent stall
    status = sensor.VL53LX_ClearInterruptAndStartMeasurement();
    hal.console->printf("VL53 0x%02x restart status=%d\n", i2c_address, status);

    if (status != VL53LX_ERROR_NONE) {
        return false;
    }

    bool got_reading = false;
    uint16_t best_mm = 0;
    FixPoint1616_t best_signal = 0;
    uint8_t object_count = ranging_data.NumberOfObjectsFound;
    if (object_count > VL53LX_MAX_RANGE_RESULTS) {
        object_count = VL53LX_MAX_RANGE_RESULTS;
    }

    for (uint8_t i = 0; i < object_count; i++) {
        const VL53LX_TargetRangeData_t &range = ranging_data.RangeData[i];
        if (!range_status_ok(range.RangeStatus) || range.RangeMilliMeter <= 0) {
            continue;
        }
        // Pick the target with the strongest return signal (highest confidence)
        if (!got_reading || range.SignalRateRtnMegaCps > best_signal) {
            best_mm = uint16_t(range.RangeMilliMeter);
            best_signal = range.SignalRateRtnMegaCps;
            got_reading = true;
        }
    }

    if (!got_reading) {
        return false;
    }

    reading_mm = best_mm;
    return true;
}

/**
 * Periodic callback used to accumulate valid sensor readings.
 */
void AP_RangeFinder_VL53L3CX::timer(void)
{
    uint16_t range_mm = 0;
    if (get_reading(range_mm)) {
        WITH_SEMAPHORE(_sem);
        sum_mm += range_mm;
        counter++;
    }
}

/**
 * Publish accumulated readings to the AP_RangeFinder frontend state.
 */
void AP_RangeFinder_VL53L3CX::update(void)
{
    WITH_SEMAPHORE(_sem);
    if (counter > 0) {
        state.distance_m = (sum_mm * 0.001f) / counter;
        state.last_reading_ms = AP_HAL::millis();
        update_status();
        sum_mm = 0;
        counter = 0;
    } else if (AP_HAL::millis() - state.last_reading_ms > 200) {
        set_status(RangeFinder::Status::NoData);
    }
}

// Build the vendor VL53L3CX API in this translation unit so the
// STMicroelectronics source files can stay under AP_RangeFinder_VL53L3CX/.
#include "AP_RangeFinder_VL53L3CX/vl53lx_class.cpp"

#endif  // AP_RANGEFINDER_VL53L3CX_ENABLED
