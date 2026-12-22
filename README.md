# Evaluating Wireless Communication Protocols in High-Density Transmission Environments

This repository provides the firmware, OTA deployment utilities, Poisson traffic seed generator, and USB-JTAG telemetry collector used in the experimental evaluation of four 2.4 GHz short-range wireless protocols on homogeneous **ESP32-S3** hardware:

- **Wi-Fi 4 (IEEE 802.11n)** — connection-oriented star (embedded SoftAP, up to 15 stations)
- **ESP-NOW** — connectionless star (unencrypted 1 Mbps IEEE 802.11b DSSS broadcast, no MAC ACKs)
- **BLE Beacon** — connectionless star (NimBLE non-connectable single-shot advertising)
- **BLE Mesh** — managed-flooding mesh (ESP-BLE-MESH over advertising bearer, 4 relays)

> **Associated Paper:** P. C. da F. Guimarães, E. N. dos Santos, F. C. de A. REGO, A. E. Lazzaretti, and M. E. P. Monteiro, *"Evaluating Wireless Communication Protocols in High-Density Transmission Environments,"* submitted to *IEEE Access*.
 
> **Experimental Dataset:** [Google Drive Folder](https://drive.google.com/drive/folders/15q9sgqllVKWxNVi4fJKOS6JObc5msfn_?usp=drive_link)
---

## Repository Structure

```text
.
├── redes/
│   ├── boot_launcher/      # Factory partition OTA launcher firmware (ESP-IDF)
│   ├── experiment/         # Main benchmark firmware (Sensor, Sink, and Repeater roles)
│   │   ├── build_all.py    # Helper script to build role-specific binaries
│   │   └── main/
│   │       ├── redes.c / redes.h               # Stage supervisor, GPIO latency ISR, MAC map
│   │       ├── my_wifi6.c / my_wifi6.h         # Wi-Fi 4 (802.11n) UDP driver
│   │       ├── my_esp_now.c / my_esp_now.h     # ESP-NOW broadcast driver
│   │       ├── my_ble_beacon.c / my_ble_beacon.h # BLE non-connectable beacon driver
│   │       ├── my_ble_mesh.c / my_ble_mesh.h   # BLE Mesh vendor model driver
│   │       └── poisson_seeds.h                 # Pre-validated per-node Poisson schedules
│   └── partitions.csv      # Custom flash partition table (Factory + OTA slots)
├── poisson_generator/
│   └── poisson_generator.py # Offline generator for pre-validated xorshift32 Poisson seeds
├── ota_server/
│   ├── ota_server.py       # Multithreaded HTTP OTA server with SHA-256 manifest generation
│   └── manifest.json       # Firmware manifest served to ESP32-S3 nodes
└── sink/
    └── sink.py             # Host USB-JTAG collector and stage metrics parser
