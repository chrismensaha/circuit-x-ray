#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2c_types.h"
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
#include <unistd.h>

#include <freertos/FreeRTOS.h>

#ifndef HALL_XFER_TIMEOUT_MS
#define HALL_XFER_TIMEOUT_MS 100 
#endif

#ifndef HALL_DEVICE_REG_1
#define HALL_DEVICE_REG_1 0x00
#define HALL_DEVICE_REG_1_OUT 0x00
#endif

#ifndef HALL_DEVICE_REG_2
#define HALL_DEVICE_REG_2 0x01
#define HALL_DEVICE_REG_2_OUT 0x02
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

TaskHandle_t hall_task_t = NULL;
i2c_master_bus_handle_t master_bus_handle = NULL;
i2c_master_dev_handle_t master_dev_handle = NULL;

enum gpio_num_t {
	hall_intr = GPIO_NUM_5,
	hall_serial_data = GPIO_NUM_21,
	hall_serial_clk = GPIO_NUM_22,
	external_led_pin = GPIO_NUM_25,	
} gpio_enum_t;

typedef enum uint8_t {
	HALL_INTR_MASK = (1ULL<<hall_intr),
	HALL_SERIAL_DATA_MASK = (1ULL<<hall_serial_data),
	HALL_SERIAL_CLOCK_MASK = (1ULL<<hall_serial_clk),
	EXTERNAL_LED = (1ULL<<external_led_pin),
	HALL_I2C_BUS_MASK = HALL_SERIAL_DATA_MASK | HALL_SERIAL_CLOCK_MASK
} config_mask_t;


typedef struct {
	int16_t x,y,z;
}vec3_t;
typedef struct hall_data_s{
	
	vec3_t packet;
	uint8_t count;
	
}hall_data_t;

static void xBlink(void* pvParameters){
	gpio_num_t led = (gpio_num_t)(uintptr_t)pvParameters;
	bool led_state=false;
	for (;;){
		led_state=!led_state;
		gpio_set_level(led, led_state);
		vTaskDelay(pdMS_TO_TICKS(500));
	}
}

static void hall_task(void* pvParameters){
	
	
	for(;;){
	
		
		vTaskDelay(pdMS_TO_TICKS(500));
	
	
	}
}

static void IRAM_ATTR hall_isr_handler(void* pvParameters){
	BaseType_t pxhigher_priority_task_woken = pdFALSE;
	if (hall_task_t != NULL){		
		vTaskNotifyGiveFromISR(hall_task_t, &pxhigher_priority_task_woken);
		portYIELD_FROM_ISR(pxhigher_priority_task_woken);
	}
};


void app_main(void){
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
	
	gpio_config(&EXTERNAL_LED_CONFIG);
	gpio_config(&HALL_INTR_CONFIG);
		
	gpio_install_isr_service(0);
	gpio_isr_handler_add(hall_intr, hall_isr_handler, NULL);
	
	if (hall_task_t == NULL){
		xTaskCreate(xBlink,
			 "Hall Task",
			  2048,
			   (void*)(uintptr_t)external_led_pin,
			    1,
				 NULL
			 );
	}
	
	i2c_master_bus_config_t master_bus_config = {	
		.i2c_port = I2C_NUM_0,
		.sda_io_num = hall_serial_data,
		.scl_io_num = hall_serial_clk,		
		.clk_source = I2C_CLK_SRC_DEFAULT,
	    .glitch_ignore_cnt = 7,         
	    .intr_priority  = 0                 	    
	};
		
	if (master_bus_handle==NULL){
		i2c_new_master_bus(&master_bus_config, &master_bus_handle);
	}	
	
	i2c_device_config_t device_config = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,       
		.device_address = 0x35,      
		.scl_speed_hz = 100000,                
		.scl_wait_us = 0    
	};
	
	if (master_dev_handle==NULL){
		i2c_master_bus_add_device(master_bus_handle, &device_config, &master_dev_handle);
	}
	
	uint8_t hall_device_transmit_1[]={HALL_DEVICE_REG_1,HALL_DEVICE_REG_1_OUT};
	i2c_master_transmit(master_dev_handle,
		 hall_device_transmit_1,
		  sizeof(hall_device_transmit_1),
		  HALL_XFER_TIMEOUT_MS 
	  );
	  
	uint8_t hall_device_transmit_2[]={HALL_DEVICE_REG_2,HALL_DEVICE_REG_2_OUT};
	i2c_master_transmit(master_dev_handle,
	 hall_device_transmit_2,
	  sizeof(hall_device_transmit_2),
	  HALL_XFER_TIMEOUT_MS 
	);
		
	uint8_t hall_sensor_transmit_2[]={HALL_SENSOR_REG_2,HALL_SENSOR_REG_2_OUT};
	i2c_master_transmit(master_dev_handle,
		 hall_sensor_transmit_2,
		  sizeof(hall_sensor_transmit_2),
		  HALL_XFER_TIMEOUT_MS 
	);
	
	uint8_t hall_int_transmit[]={HALL_INT_REG,HALL_INT_REG_OUT};
	  i2c_master_transmit(master_dev_handle,
	  	 hall_int_transmit,
	  	  sizeof(hall_int_transmit),
	  	  HALL_XFER_TIMEOUT_MS 
	    );
		
	  xTaskCreate(xBlink, "Blink Led", 2048, (void*)(uintptr_t)external_led_pin, 1, NULL);
}

  

