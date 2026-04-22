# ESP32 Helmet Detection (Device Side)

This project implements the **device-side** of an edge AI helmet detection system using **ESP32-S3-EYE** and Espressif's ESP-WHO framework.

It captures images from the onboard camera and prepares them for further processing (e.g., object detection pipeline).

---

## Environment Setup

Before building the project, make sure you have:

- ESP-IDF (v5.1.1 recommended)
- VSCode with Espressif ESP-IDF extension installed
- ESP32-S3-EYE board

---

## 🚀 Getting Started

### 1. Open Project

Open the following directory in VSCode:

```
esp-who/examples/object_detect
```

---

### 2. Set Target & Configuration

Use the following commands to configure the project for **ESP32-S3-EYE**:

```bash
idf.py set-target esp32s3 -- -DSDKCONFIG_DEFAULTS=sdkconfig.bsp.esp32_s3_eye -DDETECT_MODEL=pedestrian_detect
```

Or set environment variables manually:

```bash
$env:DETECT_MODEL       = "pedestrian_detect"
$env:SDKCONFIG_DEFAULTS = "sdkconfig.bsp.esp32_s3_eye"
```

Then run:

```bash
idf.py reconfigure
```

---

### ⚠️ Important

If a `build/` folder already exists, **delete it before rebuilding** to avoid configuration conflicts.

---

## 🔨 Build

```bash
idf.py build
```

---

## ⚡ Flash & Monitor

```bash
idf.py flash monitor
```

---

## 🔁 Development Workflow

After initial setup, you only need:

```bash
idf.py build
idf.py flash monitor
```

---

## 🧠 Notes

- This project is based on Espressif’s **ESP-WHO framework**
- Configured for **ESP32-S3-EYE (OV2640 camera)**
- Uses built-in **pedestrian detection model** as baseline

---

## 🛠 Troubleshooting

ESP-IDF environment setup can sometimes be tricky.

If you encounter issues:
- Check ESP-IDF version compatibility
- Reconfigure project (`idf.py reconfigure`)
- Remove `build/` folder and rebuild

---

## 📌 Disclaimer

This repository focuses on the **embedded/device-side implementation only**.  
The server-side (YOLO inference) is handled separately.
