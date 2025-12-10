#ifndef PZEM004T_HPP_

#define PZEM004T_HPP_

#include <cstdint>
#include "driver/uart.h"
#include "driver/gpio.h"

class PZEM004T {
    public:
        struct Measurements {
            float voltage;      // in Volts
            float current;      // in Amperes
            float power;        // in Watts
            float energy;       // in Watt-hours
            float frequency;    // in Hertz
            float powerFactor;  // unitless
            float alarm;       // alarm status
        };
        
        enum class Status : std::uint8_t {
            OK = 0U,
            NotInitialized,
            UartError,
            Timeout,
            CrcError,
            ProtocolError
        };

        PZEM004T(uart_port_t uart_port,
                  gpio_num_t tx_pin,
                  gpio_num_t rx_pin,
                  std::uint8_t slave_address);
        
        Status initialize();

        Status read_all(Measurements &measurements);

    private:
        static std::uint16_t crc16_modbus(const std::uint8_t *data, 
                                            std::uint16_t   length);

        static std::uint16_t make_u16(const std::uint8_t msb, 
                                      const std::uint8_t lsb); 
        
        static std::uint32_t make_u32_from_register_pair(const std::uint8_t byte3,
                                                            const std::uint8_t byte2,
                                                            const std::uint8_t byte1,
                                                            const std::uint8_t byte0);   
                                                            
        Status send_read_input_registers(std::uint16_t start_register,
                                        std::uint16_t register_count,
                                        std::uint8_t *response,
                                        std::uint16_t response_buffer_size,
                                        std::uint16_t &out_length);     
                                        
        uart_port_t     uart_port_;
        gpio_num_t      tx_pin_;
        gpio_num_t      rx_pin_;
        std::uint8_t    slave_address_;
        bool           initialized_;
        Measurements    last_measurements_;                                
};

#endif // PZEM004T_HPP_