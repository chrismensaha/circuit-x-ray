#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2c_types.h"
#include "esp_err.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "hal/gpio_types.h"
#include "hal/i2c_types.h"
#include "portmacro.h"
#include "soc/clk_tree_defs.h"
#include "soc/gpio_num.h"
#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>
#include <sys/unistd.h>
#include <unistd.h>

#include <esp_log.h>

#ifndef HALL_XFER_TIMEOUT_MS
#define HALL_XFER_TIMEOUT_MS 100 
#endif

#ifndef HALL_DEVICE_REG_1
#define HALL_DEVICE_REG_1 0x00
#define HALL_DEVICE_REG_1_OUT 0x14
#endif

#ifndef HALL_DEVICE_REG_2
#define HALL_DEVICE_REG_2 0x01
#define HALL_DEVICE_REG_2_OUT 0x00
#endif

#ifndef HALL_SENSOR_REG_1
#define HALL_SENSOR_REG_1 0x02
#define HALL_SENSOR_REG_1_OUT 0x70
#endif

#ifndef HALL_SENSOR_REG_2
#define HALL_SENSOR_REG_2 0x03
#define HALL_SENSOR_REG_2_OUT 0x00
#endif

#ifndef HALL_INT_REG
#define HALL_INT_REG 0x08
#define HALL_INT_REG_OUT 0xA4
#endif

#ifndef MAX_CFG_COUNT 
#define MAX_CFG_COUNT (sizeof(config_arr) / sizeof(config_arr[0]))
#endif

#define HALL_RANGE_LOW 133.0f
#define HALL_RANGE_HIGH 266.0f
#define MEASURE_START 0x12	
#define MAGNETOMETER_RANGE_FLOAT 32768.0f
#define WRITE_BUF_START 0x80

typedef struct hall_data_s{
	uint8_t reg;
	uint8_t val;
	const char* name;
}hall_data_t;

static const char* Tag = "boot";

static const hall_data_t config_arr[] = {
	{HALL_DEVICE_REG_1, HALL_DEVICE_REG_1_OUT, "Dev1 Config"},
	{HALL_SENSOR_REG_1, HALL_SENSOR_REG_1_OUT,"Sens1 Config"},
	{HALL_SENSOR_REG_2, HALL_SENSOR_REG_2_OUT,"Sens2 Config"},
	{HALL_INT_REG, HALL_INT_REG_OUT,"INT Config"},
	{HALL_DEVICE_REG_2, HALL_DEVICE_REG_2_OUT,"Dev2 Config"}
 };

static esp_err_t hall_rx_tx_handler(const hall_data_t* cfg, const size_t cfg_count,
	i2c_master_dev_handle_t i2c_dev, int xfer_timeout_ms){	
		if (cfg==NULL || cfg_count==0 || i2c_dev == NULL || xfer_timeout_ms<0) return ESP_ERR_INVALID_ARG;
		esp_err_t error_msg = ESP_OK;
		for (size_t i=0;i<cfg_count;i++){
			uint8_t tx_buf[] = {cfg[i].reg, cfg[i].val};
			error_msg = i2c_master_transmit(i2c_dev,
				 tx_buf,
				  sizeof(tx_buf),
				  xfer_timeout_ms
			 );	
			 ESP_LOGI(
				Tag,
				"%s TX Status: Error - %s (0x%x) | Write REG - (0x%02X) | Write VAL - (0x%02X)",
				cfg[i].name,
				 esp_err_to_name(error_msg),
				  error_msg,
				  cfg[i].reg,
				  cfg[i].val
			   );
			 if (error_msg != ESP_OK) return error_msg;
			 
			 uint8_t rx_buf = (uint8_t)~cfg[i].val;
			 error_msg = i2c_master_transmit_receive(
			 			i2c_dev,
			 			&cfg[i].reg,
			 			sizeof(cfg[i].reg),
			 			 &rx_buf,
			 			 sizeof(rx_buf),
			 		  	   xfer_timeout_ms
			 		   );
			
					   ESP_LOGI(
						   Tag,
						   "%s RX and TX Status: Error - %s (0x%x) | Write REG - (0x%02X) | Write VAL - (0x%02X) | Read VAL - (0x%02X)"
						   ,cfg[i].name,
						    esp_err_to_name(error_msg),
						     error_msg,
						     cfg[i].reg,
						     cfg[i].val,
							 rx_buf
					     );
					   if (error_msg != ESP_OK) return error_msg;
					   		   					
						if (cfg[i].val != rx_buf){	
							ESP_ERROR_CHECK_WITHOUT_ABORT(ESP_FAIL);
							return ESP_FAIL;
						}	
					}		
		return ESP_OK;
}

static TaskHandle_t hall_task_t = NULL;
static i2c_master_bus_handle_t master_bus_handle = NULL;
static i2c_master_dev_handle_t master_dev_handle = NULL;

typedef enum {
	hall_intr = GPIO_NUM_5,
	hall_serial_data = GPIO_NUM_21,
	hall_serial_clk = GPIO_NUM_22,
	external_led_pin = GPIO_NUM_4,	
} gpio_enum_t;


static const uint64_t HALL_INTR_MASK = (1ULL<<hall_intr);
// static const uint64_t HALL_SERIAL_DATA_MASK = (1ULL<<hall_serial_data);
// static const uint64_t HALL_SERIAL_CLOCK_MASK = (1ULL<<hall_serial_clk);
static const uint64_t EXTERNAL_LED = (1ULL<<external_led_pin);
// static const uint64_t HALL_I2C_BUS_MASK = HALL_SERIAL_DATA_MASK | HALL_SERIAL_CLOCK_MASK;

static void xBlink(void* pvParameters){
	gpio_num_t led = (gpio_num_t)(uintptr_t)pvParameters;
	bool led_state=false;
	for (;;){
		led_state=!led_state;
		gpio_set_level(led, led_state);
		vTaskDelay(pdMS_TO_TICKS(500));
	}
}

typedef struct milli_convert_s{
	float bx;
	float by;
	float bz;
	int16_t rx;
	int16_t ry;
	int16_t rz;
}milli_convert_t;

static esp_err_t bit_to_millit(const uint8_t* buf, milli_convert_t* convert_data, float xy_range, float z_range){
	if (buf == NULL || convert_data == NULL) return ESP_ERR_INVALID_ARG;
	convert_data->rx = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
	convert_data->ry = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
	convert_data->rz = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
	convert_data->bx = (convert_data->rx / MAGNETOMETER_RANGE_FLOAT) * xy_range;
	convert_data->by = (convert_data->ry / MAGNETOMETER_RANGE_FLOAT) * xy_range;
	convert_data->bz = (convert_data->rz / MAGNETOMETER_RANGE_FLOAT) * z_range;	
	return ESP_OK;
}

static void hall_task(void* pvParameters){
	if (pvParameters==NULL) {
		ESP_LOGE(
		Tag, 
		"Hall Task pvParameters Status: %s (0x%x)",
		esp_err_to_name(ESP_ERR_INVALID_ARG),
		ESP_ERR_INVALID_ARG
		);
		hall_task_t = NULL;
		abort();
	}
	i2c_master_dev_handle_t i2c_dev = (i2c_master_dev_handle_t)pvParameters;
	uint32_t notif_val = 0;
	esp_err_t error_msg = ESP_OK;
	milli_convert_t convert_data = {0};
	for(;;){
		vTaskDelay(pdMS_TO_TICKS(100));
		ulTaskNotifyTake(pdTRUE, 0);
		uint8_t write_buf[] = {WRITE_BUF_START,HALL_DEVICE_REG_1_OUT} ;
		 error_msg = i2c_master_transmit(
			i2c_dev,
			write_buf,
			sizeof(write_buf),
		  	 HALL_XFER_TIMEOUT_MS
		 	);

		if (error_msg != ESP_OK){
			ESP_LOGE(
				Tag,
				"Hall Task TX Status: %s (0x%x)",
			 	esp_err_to_name(error_msg),
			  	error_msg
			);
			continue;	
		}
		
		notif_val = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));	
		if (notif_val>0){ 		
			write_buf[0] = MEASURE_START;
			uint8_t rx_buf[6] = {0};
			 error_msg = i2c_master_transmit_receive(
	 			i2c_dev,
	 			&write_buf[0],
	 			1,
	 			 rx_buf,
	 			 sizeof(rx_buf),
	 		  	 HALL_XFER_TIMEOUT_MS
			 	);							
					   
				if (error_msg == ESP_OK){
					error_msg = bit_to_millit(rx_buf,
						 &convert_data,
						   HALL_RANGE_LOW,
						    HALL_RANGE_LOW
					);
					if (error_msg == ESP_OK){
						ESP_LOGI(
						Tag,
							"Bit To Millitesla Output: [ rx = %d, ry = %d, rz = %d ], [bx = %.2f, by = %.2f, bz = %.2f]",
							convert_data.rx,
							convert_data.ry,
							convert_data.rz,
							convert_data.bx,
							convert_data.by,
							convert_data.bz
							);	
						}				
					}
				else{
					ESP_LOGE(
						Tag,
						"Hall Task RX TX Status: %s (0x%x)",
					 	esp_err_to_name(error_msg),
					  	error_msg
					);
				}								
			}
		else{
			error_msg = ESP_ERR_TIMEOUT;		
			ESP_LOGE(
			Tag,
				"Hall Task Notify Status: %s (0x%x)",
				esp_err_to_name(error_msg),
				error_msg
	  		);
		}
	}
}

static void IRAM_ATTR hall_isr_handler(void* pvParameters){
	BaseType_t pxhigher_priority_task_woken = pdFALSE;
	if (hall_task_t != NULL){		
		vTaskNotifyGiveFromISR(hall_task_t, &pxhigher_priority_task_woken);
		portYIELD_FROM_ISR(pxhigher_priority_task_woken);
	}
}

void app_main(void){
	esp_err_t error_msg = ESP_OK;
	
	gpio_config_t EXTERNAL_LED_CONFIG = {
		.pin_bit_mask = EXTERNAL_LED,
		.mode = GPIO_MODE_OUTPUT,
		.pull_up_en = GPIO_PULLUP_DISABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_DISABLE
	};
		
	gpio_config_t HALL_INTR_CONFIG = {
		.pin_bit_mask = HALL_INTR_MASK,
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_ENABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_NEGEDGE
	};
	
	error_msg = gpio_config(&EXTERNAL_LED_CONFIG);
	ESP_LOGI(
		Tag,
		"Led GPIO Status: %s (0x%x)",
		 esp_err_to_name(error_msg),
		  error_msg
	  );
	if (error_msg != ESP_OK) {return;}
	
	error_msg = gpio_config(&HALL_INTR_CONFIG);
		ESP_LOGI(
		Tag,
		"Hall INT GPIO Status: %s (0x%x)",
		 esp_err_to_name(error_msg),
		  error_msg
	  );
	if (error_msg != ESP_OK) {return;}
	
	error_msg = gpio_install_isr_service(0);
	ESP_LOGI(
		Tag,
		"Hall ISR Install Status: %s (0x%x)",
		 esp_err_to_name(error_msg),
		  error_msg
	  );
	if (error_msg != ESP_OK) {return;}

	 if (xTaskCreatePinnedToCore(
		xBlink,
		 "Blink Led",
		  3072,
		   (void*)(uintptr_t)external_led_pin,
		    1,
			 NULL,
			 0			 
		) != pdPASS ) {return;}

	i2c_master_bus_config_t master_bus_config = {	
		.i2c_port = I2C_NUM_0,
		.sda_io_num = hall_serial_data,
		.scl_io_num = hall_serial_clk,		
		.clk_source = I2C_CLK_SRC_DEFAULT,
	    .glitch_ignore_cnt = 7,         
	    .intr_priority  = 0                 	    
	};
		
	if (master_bus_handle==NULL){
		error_msg = i2c_new_master_bus(
			&master_bus_config,
			 &master_bus_handle
		 );
		ESP_LOGI(
			Tag,
			"Master Bus Status: %s (0x%x)",
			 esp_err_to_name(error_msg),
			  error_msg
		  );
		if (error_msg != ESP_OK) {return;}
	}
	else{return;}
	
	i2c_device_config_t device_config = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,       
		.device_address = 0x35,      
		.scl_speed_hz = 100000,                
		.scl_wait_us = 0    
	};
			
	if (master_dev_handle==NULL){
		error_msg = i2c_master_bus_add_device(
			master_bus_handle,
			 &device_config,
			  &master_dev_handle
		  );
		ESP_LOGI(
			Tag,
			"Hall Master Dev Bus Status: %s (0x%x)",
		 esp_err_to_name(error_msg),
		  error_msg
	  	);
  		if (error_msg != ESP_OK) {return;}
  	}
	else{return;}
	
	error_msg = hall_rx_tx_handler(
		config_arr,
		 MAX_CFG_COUNT,
		  master_dev_handle,
		   HALL_XFER_TIMEOUT_MS
	   );
	ESP_LOGI(
		Tag,
		"Hall RX TX Handler Status: %s (0x%x)",
	 	esp_err_to_name(error_msg),
	  	error_msg
  	);
	if (error_msg != ESP_OK) {return;}	
		
	if (hall_task_t == NULL){
		if (xTaskCreatePinnedToCore(hall_task,
			 "Hall Task",
			  4096,
			   (void*)master_dev_handle,
			    3,
				 &hall_task_t,
				 1
			 ) != pdPASS ) {return;}
	}
	else{return;}
	
	error_msg = gpio_isr_handler_add(hall_intr, hall_isr_handler, NULL);
	ESP_LOGI(
		Tag,
		"GPIO ISR Handler Status: %s (0x%x)",
		 esp_err_to_name(error_msg),
		  error_msg
	  );
	if (error_msg != ESP_OK) {return;}
}