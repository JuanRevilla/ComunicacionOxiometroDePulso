#include <stdio.h>
#include "string.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c_master.h"


static const char *TAG = "I2C Prueba";

#define I2C_MASTER_SCL_IO           GPIO_NUM_22       /*!< GPIO number used for I2C master clock */
#define I2C_MASTER_SDA_IO           GPIO_NUM_21       /*!< GPIO number used for I2C master data  */
#define I2C_MASTER_NUM              I2C_NUM_0                   /*!< I2C port number for master dev */
#define I2C_MASTER_FREQ_HZ          100000                      /*!< I2C master clock frequency */
#define I2C_MASTER_TX_BUF_DISABLE   0                           /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE   0                           /*!< I2C master doesn't need buffer */
#define I2C_MASTER_TIMEOUT_MS       1000

#define MAX30102_SENSOR_ADDR                            0x57        /*!< Address of the MAX30102 sensor */
#define MAX30102_INTERRUPT_STATUS1_ADDR                 0x00        /*!< Interupt Status 1 MAX30102 sensor B7 = ALMOST FULL B6 = New fifo data ready B5 = Ambient light cancelation overflow B0 = Power ready */
#define MAX30102_INTERRUPT_STATUS2_ADDR                 0x01        /*!< Interupt Status 2 MAX30102 sensor B1 = Internal temperature ready */
#define MAX30102_INTERRUPT_ENABLE1_ADDR                 0x02        /*!< Interupt Enable 1 MAX30102 sensor B7 = ALMOST FULL enable B6 = New fifo data ready enable B5 = Ambient light cancelation overflow enable*/
#define MAX30102_INTERRUPT_ENABLE2_ADDR                 0x03        /*!< Interupt Enable 2 MAX30102 sensor B1 = Internal temperature ready enable*/
#define MAX30102_FIFO_WRITE_POINTER_ADDR                0x04        /*!< FIFO write pointer MAX30102 sensor B[4:0] */
#define MAX30102_OVERFLOW_COUNTER_ADDR                  0x05        /*!< FIFO overflow counter MAX30102 sensor B[4:0] */
#define MAX30102_FIFO_READ_POINTER_ADDR                 0x06        /*!< FIFO read pointer MAX30102 sensor B[4:0] */
#define MAX30102_FIFO_DATA_REGISTER_ADDR                0x07        /*!< FIFO data register MAX30102 sensor B[7:0] */
#define MAX30102_FIFO_CONFIGURATION_ADDR                0x08        /*!< FIFO Configuration MAX30102 sensor B[7:5] = Sample Averaging B4 =  FIFO ROLLS ON FULL B[3:0] = FIFO Almost Full Value*/
#define MAX30102_MODE_CONFIGURATION_ADDR                0x09        /*!< FIFO Mode Configuration MAX30102 sensor B7 = shutdown Control B6 = Reset Control B[2:0] Mode Control*/
#define MAX30102_SP02_CONFIGURATION_ADDR                0x0A        /*!< SP02 Configuration MAX30102 sensor B[6:5] = ADC Range control B[4:2] = Sample rate control B[1:0] = LED Pulse wide control*/
#define MAX30102_LED_PULSE_AMPLITUDE_LSB_ADDR           0x0C        /*!< LED_PULSE CONTROL MAX30102 sensor B[7:0] LED1_PA*/
#define MAX30102_LED_PULSE_AMPLITUDE_MSB_ADDR           0x0D        /*!< LED_PULSE CONTROL MAX30102 sensor B[7:0] LED2_PA*/
#define MAX30102_MODE_CONTROL_REGISTERS_LSB_ADDR        0x11        /*!< Multi-LED Mode Control Registers MAX30102 sensor B[6:4] = SLOT2 B[2:0] = SLOT1*/
#define MAX30102_MODE_CONTROL_REGISTERS_MSB_ADDR        0x12        /*!< Multi-LED Mode Control Registers MAX30102 sensor B[6:4] = SLOT4 B[2:0] = SLOT3*/
#define MAX30102_DIE_TEMP_INTEGER_ADDR                  0x1F        /*!< TEMPERATURE INTEGER MAX30102 sensor B[7:0] Temperature Iteger T = Tinteger + Tfraction*/
#define MAX30102_DIE_TEMP_FRACTION_ADDR                 0x20        /*!< TEMPERATURE FRACTION MAX30102 sensor B[3:0] Temperature fraction 0.0625 ºC/inc*/
#define MAX30102_DIE_TEMP_CONFIG_ADDR                   0x21        /*!< TEMPERATURE CONFIGURATION MAX30102 sensor B0 = Temperature Enable */
#define MAX30102_REVISION_ID_ADDR                       0xFE        /*!< Register addresses of the "who am I" register */
#define MAX30102_PART_ID_ADDR                           0xFF        /*!< Register addresses of the "who am I" register */
#define MAX30102_RESET_BIT           7
/**
 * @brief Read a sequence of bytes from a MAX30102 sensor registers
 */
static esp_err_t MAX30102_register_read(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev_handle, &reg_addr, 1, data, len, I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
}

//Terminar funciones de lectura y escritura.

/**
 * @brief Write a byte to a MAX30102 sensor register
 */
static esp_err_t MAX30102_register_write_byte(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t data)
{
    uint8_t write_buf[2] = {reg_addr, data};
    return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
}

/**
 * @brief i2c master initialization
 */
static void i2c_master_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle_1)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = 1
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, bus_handle));

    i2c_device_config_t dev_config_1 = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MAX30102_SENSOR_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(*bus_handle, &dev_config_1, dev_handle_1));
}

void app_main(void)
{
    uint8_t data[1];
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle_1;
    i2c_master_init(&bus_handle, &dev_handle_1);
    ESP_LOGI(TAG, "I2C initialized successfully");
    uint8_t integer_part[1];
    uint8_t fraction_part[1];
    float temperature;
    /* Read the MAX30102 WHO_AM_I register, on power up the register should have the value 0x71 */
    ESP_ERROR_CHECK(MAX30102_register_read(dev_handle_1, MAX30102_PART_ID_ADDR, data, 1));

    ESP_LOGI(TAG, "WHO_AM_I = %X", data[0]);

    ESP_ERROR_CHECK(MAX30102_register_read(dev_handle_1, MAX30102_REVISION_ID_ADDR, data, 1));

    ESP_LOGI(TAG, "Version = %X", data[0]);
    /* Demonstrate writing by resetting the MAX30102 */
    ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_DIE_TEMP_CONFIG_ADDR, 0x1));
    
    vTaskDelay(100 / portTICK_PERIOD_MS);

    ESP_ERROR_CHECK(MAX30102_register_read(dev_handle_1, MAX30102_DIE_TEMP_INTEGER_ADDR, integer_part, 1));
    int8_t numero = (int8_t)integer_part[0];

    ESP_ERROR_CHECK(MAX30102_register_read(dev_handle_1, MAX30102_DIE_TEMP_FRACTION_ADDR, fraction_part, 1));

    temperature = numero + (fraction_part[0] * 0.0625);
    ESP_LOGI(TAG, "temperatura = %f ºC", temperature);

    ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_FIFO_CONFIGURATION_ADDR, 0x7B));
    ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_MODE_CONFIGURATION_ADDR, 0x02));
    ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_SP02_CONFIGURATION_ADDR, 0x29));
   // ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_MODE_CONFIGURATION_ADDR, 0x40));
    vTaskDelay(100 / portTICK_PERIOD_MS);
    ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_LED_PULSE_AMPLITUDE_LSB_ADDR, 0x0F));
    ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_LED_PULSE_AMPLITUDE_MSB_ADDR, 0x0F));
    ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_MODE_CONTROL_REGISTERS_LSB_ADDR, 0x01));
    //ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_MODE_CONFIGURATION_ADDR, 0x40));
    vTaskDelay(100 / portTICK_PERIOD_MS);
    uint8_t wr_dir[1];
    uint8_t buffer[32];
    int Num_Samples = 0;
    while (1)
    {
        /*FIFO_WR 0x0*/
        ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_FIFO_WRITE_POINTER_ADDR, 0xF));
        ESP_ERROR_CHECK(MAX30102_register_read(dev_handle_1, MAX30102_FIFO_READ_POINTER_ADDR, wr_dir, 1));
        Num_Samples = 0xF-wr_dir[0];
        ESP_LOGI(TAG, "Numero de muestras = %d", Num_Samples);
        ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_FIFO_DATA_REGISTER_ADDR, 0x0));
        
        
        ESP_ERROR_CHECK(MAX30102_register_read(dev_handle_1, MAX30102_FIFO_READ_POINTER_ADDR, buffer, Num_Samples));

        ESP_ERROR_CHECK(MAX30102_register_write_byte(dev_handle_1, MAX30102_FIFO_READ_POINTER_ADDR, 0x0));

        /* code */
        for(int i=0; i<Num_Samples; i++)
        {
            ESP_LOGI(TAG, "Muestra %d = %d", i, buffer[i]);
        }

        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    

    ESP_ERROR_CHECK(i2c_master_bus_rm_device(dev_handle_1));

    ESP_ERROR_CHECK(i2c_del_master_bus(bus_handle));
    ESP_LOGI(TAG, "I2C de-initialized successfully");
}