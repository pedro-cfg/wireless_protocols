set(srcs "redes.c" "my_esp_now.c" "my_ble_mesh.c" "my_ble_beacon.c" "my_wifi6.c" "my_zigbee.c")

idf_component_register(SRCS "${srcs}"
                    INCLUDE_DIRS  "."
					REQUIRES 
						led_strip
						esp_timer
						nvs_flash
						esp_wifi
						esp_driver_gpio
						esp_driver_usb_serial_jtag
						esp_event
						driver
						bt
						example_init
						esp_coex
						app_update
					)
