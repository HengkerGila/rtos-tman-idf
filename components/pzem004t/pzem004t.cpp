#include "pzem004t.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const std::uint32_t PZEM_BAUD_RATE = 9600U;
static const std::uint16_t PZEM_REQUEST_FRAME_LENGTH = 8U;
static const std::uint8_t PZEM_FUNC_READ_INPUT_REG = 0x04U;
static const std::uint16_t PZEM_START_REGISTER = 0x0000U;
static const std::uint16_t PZEM_REGISTER_COUNT = 10U;
static const std::uint8_t PZEM_EXPECTED_BYTE_COUNT = 20U;
static const std::uint16_t PZEM_RESPONSE_FRAME_LENGTH = 5U + PZEM_EXPECTED_BYTE_COUNT;
static const std::uint32_t PZEM_RESPONSE_TIMEOUT_MS = 200U;

PZEM004T::PZEM004T(uart_port_t uart_port,
                     gpio_num_t tx_pin,
                     gpio_num_t rx_pin,
                     std::uint8_t slave_address)
    : uart_port_(uart_port),
      tx_pin_(tx_pin),
      rx_pin_(rx_pin),
      slave_address_(slave_address),
      initialized_(false),
      last_measurements_() 
{
}

PZEM004T::Status PZEM004T::initialize() {
    uart_config_t uart_config = {};
    uart_config.baud_rate = static_cast<int>(PZEM_BAUD_RATE);
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity    = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;

#ifdef UART_SCLK_APB
    uart_config.source_clk = UART_SCLK_APB;
#endif

    if (uart_param_config(uart_port_, &uart_config) != ESP_OK) {
        return Status::UartError;
    }

    if (uart_set_pin(uart_port_, static_cast<int>(tx_pin_), static_cast<int>(rx_pin_), UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        return Status::UartError;
    }

    if (uart_driver_install(uart_port_, 256, 0, 0, nullptr, 0) != ESP_OK) {
        return Status::UartError;
    }

    initialized_ = true;
    return Status::OK;
}

PZEM004T::Status PZEM004T::read_all(Measurements &measurements) {
    if (!initialized_) {
        return Status::NotInitialized;
    }

    std::uint8_t response[PZEM_RESPONSE_FRAME_LENGTH] = {};
    std::uint16_t response_length = 0U;

    const Status status = send_read_input_registers(PZEM_START_REGISTER,
                                             PZEM_REGISTER_COUNT,
                                             response,
                                             sizeof(response),
                                             response_length);
    if (status != Status::OK) {
        return status;
    }

    if (response_length != PZEM_RESPONSE_FRAME_LENGTH) {
        return Status::ProtocolError;
    }

    if (response[0] != slave_address_ || response[1] != PZEM_FUNC_READ_INPUT_REG || response[2] != PZEM_EXPECTED_BYTE_COUNT) {
        return Status::ProtocolError;
    }

    const std::uint16_t voltage_raw = make_u16(response[3], response[4]);
    const std::uint32_t current_raw = make_u32_from_register_pair(response[5], response[6], response[7], response[8]); 
    const std::uint32_t power_raw = make_u32_from_register_pair(response[9], response[10], response[11], response[12]);
    const std::uint32_t energy_raw = make_u32_from_register_pair(response[13], response[14], response[15], response[16]);
    const std::uint16_t frequency_raw = make_u16(response[17], response[18]);
    const std::uint16_t power_factor_raw = make_u16(response[19], response[20]);
    const std::uint16_t alarm_raw = make_u16(response[21], response[22]);

    // Parse response
    measurements.voltage      = static_cast<float>(voltage_raw) / 10.0f;
    measurements.current      = static_cast<float>(current_raw) / 100.0f;
    measurements.power        = static_cast<float>(power_raw) / 10.0f;
    measurements.energy       = static_cast<float>(energy_raw) / 1000.0f;
    measurements.frequency    = static_cast<float>(frequency_raw) / 10.0f;
    measurements.powerFactor  = static_cast<float>(power_factor_raw) / 100.0f;
    measurements.alarm        = static_cast<float>(alarm_raw != 0U);

    last_measurements_ = measurements;

    return Status::OK;
}

PZEM004T::Status PZEM004T::send_read_input_registers(std::uint16_t start_register,
                                                      std::uint16_t register_count,
                                                      std::uint8_t *response,
                                                      std::uint16_t response_buffer_size,
                                                      std::uint16_t &out_length) {
    
    if (response_buffer_size < PZEM_RESPONSE_FRAME_LENGTH) {
        return Status::ProtocolError;
    }                                                        

    // Build request frame
    std::uint8_t request[PZEM_REQUEST_FRAME_LENGTH] = {};

    request[0] = slave_address_;
    request[1] = PZEM_FUNC_READ_INPUT_REG;
    request[2] = static_cast<std::uint8_t>((start_register >> 8) & 0xFFU);
    request[3] = static_cast<std::uint8_t>(start_register & 0xFFU);
    request[4] = static_cast<std::uint8_t>((register_count >> 8) & 0xFFU);
    request[5] = static_cast<std::uint8_t>(register_count & 0xFFU);

    const std::uint16_t crc = crc16_modbus(request, 6U);
    request[6] = static_cast<std::uint8_t>(crc & 0xFFU);
    request[7] = static_cast<std::uint8_t>((crc >> 8) & 0xFFU);

    (void)uart_flush(uart_port_);

    (void)uart_write_bytes(uart_port_, reinterpret_cast<const char *>(request), static_cast<std::uint32_t>(PZEM_REQUEST_FRAME_LENGTH)); // Workaround to clear RX buffer on some UART drivers

    (void)uart_wait_tx_done(uart_port_, pdMS_TO_TICKS(100U));

    // Send request
    const int bytes_written = uart_write_bytes(uart_port_, reinterpret_cast<const char *>(request), PZEM_REQUEST_FRAME_LENGTH);
    if (bytes_written != static_cast<int>(PZEM_REQUEST_FRAME_LENGTH)) {
        return Status::UartError;
    }

    // Wait for response
    vTaskDelay(pdMS_TO_TICKS(10U));

    // Read response
    const int bytes_read = uart_read_bytes(uart_port_, response, response_buffer_size, pdMS_TO_TICKS(PZEM_RESPONSE_TIMEOUT_MS));
    if (bytes_read < 0) {
        return Status::UartError;
    } else if (bytes_read == 0) {
        return Status::Timeout;
    }

    out_length = static_cast<std::uint16_t>(bytes_read);

    // Verify CRC
    const std::uint16_t received_crc = make_u16(response[out_length - 1], response[out_length - 2]);
    const std::uint16_t calculated_crc = crc16_modbus(response, out_length - 2U);
    if (received_crc != calculated_crc) {
        return Status::CrcError;
    }
    return Status::OK;
}

std::uint16_t PZEM004T::crc16_modbus(const std::uint8_t *data,
                                     std::uint16_t       length)
{
    std::uint16_t crc = 0xFFFFU;
    std::uint16_t i;

    for (i = 0U; i < length; ++i)
    {
        crc ^= static_cast<std::uint16_t>(data[i]);

        std::uint8_t bit;
        for (bit = 0U; bit < 8U; ++bit)
        {
            const bool lsb_set = ((crc & 0x0001U) != 0U);
            crc >>= 1;
            if (lsb_set)
            {
                crc ^= 0xA001U;
            }
        }
    }

    return crc;
}

/**
 * @brief Gabung dua byte big-endian ke 16-bit.
 */
std::uint16_t PZEM004T::make_u16(std::uint8_t hi, std::uint8_t lo)
{
    return static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(hi) << 8U) |
        static_cast<std::uint16_t>(lo));
}

/**
 * @brief Gabung dua register 16-bit menjadi 32-bit.
 *
 * high_hi/high_lo = register high (MSW),
 * low_hi/low_lo   = register low  (LSW).
 */
std::uint32_t PZEM004T::make_u32_from_register_pair(std::uint8_t high_hi,
                                                    std::uint8_t high_lo,
                                                    std::uint8_t low_hi,
                                                    std::uint8_t low_lo)
{
    const std::uint16_t high = make_u16(high_hi, high_lo);
    const std::uint16_t low  = make_u16(low_hi,  low_lo);

    return (static_cast<std::uint32_t>(high) << 16U) |
           static_cast<std::uint32_t>(low);
}
