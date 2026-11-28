# ESP32 Vehicle Monitor 🚗

A real-time vehicle monitoring system built using **ESP32 and MPU6050**. The device measures vehicle orientation, acceleration and angular velocity, then transmits the sensor data through MQTT to a live web dashboard.

The dashboard can be accessed remotely from anywhere with an internet connection.

## ✨ Features

- Real-time acceleration monitoring (X, Y, Z axes)
- Vehicle orientation monitoring (Roll, Pitch, Yaw)
- Angular velocity monitoring (Gyroscope X, Y, Z)
- Wireless data transmission using MQTT
- Live web-based dashboard
- Real-time graphical data visualization
- Remote monitoring over the internet

## 🛠️ Hardware Requirements

| Component | Quantity |
|---|---:|
| ESP32 Development Board | 1 |
| MPU6050 IMU Sensor | 1 |
| Jumper Wires | As required |
| USB Cable / Power Supply | 1 |

## 💻 Software & Technologies

- Arduino IDE
- Embedded C++
- MQTT Protocol
- EMQX Cloud MQTT Broker
- HTML, CSS and JavaScript
- MQTT.js
- Chart.js

## 🔌 Circuit Connections

| MPU6050 | ESP32 |
|---|---|
| VCC | 3.3V |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

## ⚙️ How It Works

1. The MPU6050 measures acceleration and angular velocity.
2. ESP32 processes the sensor readings and calculates orientation.
3. Sensor data is transmitted to an MQTT broker over Wi-Fi.
4. The web dashboard subscribes to the MQTT topic.
5. Live sensor readings and graphs are displayed on the dashboard.

## 🚀 Getting Started

### 1. Download the Repository

Clone this repository:

```bash
git clone https://github.com/YOUR-USERNAME/ESP32-Vehicle-Monitor.git
```

### 2. Configure ESP32 Code

Open `ESP32_Code/vehicle_monitor.ino` in Arduino IDE.

Update:
- Wi-Fi SSID and password
- MQTT broker hostname
- MQTT username and password

Install the required Arduino libraries and upload the code to ESP32.

### 3. Configure the Web Dashboard

Open `Web_Dashboard/dashboard.html`.

Configure the MQTT WebSocket connection details and use a dedicated read-only MQTT account.

Open the HTML file in a browser to view live sensor data.

## 📊 Dashboard

The dashboard displays:
- Acceleration
- Roll and Pitch
- Yaw
- Angular velocity
- Live sensor graphs
- Device connection status

## ⚠️ Important Notes

- MQTT credentials must not be committed to a public repository.
- Use a separate read-only MQTT account for the web dashboard.
- Yaw is calculated using gyroscope integration and may drift over time.
- Sensor readings should be calibrated and tested before vehicle deployment.

## 🔮 Future Improvements

- GPS-based location tracking
- Temperature monitoring
- RPM measurement
- Suspension monitoring
- Additional vehicle sensors
- Data logging and analysis

## 🤝 Contributions

Feel free to fork this repository, experiment with the project and contribute improvements.

If you build something using this project, feel free to share it!

## 📜 License

This project is licensed under the MIT License.
