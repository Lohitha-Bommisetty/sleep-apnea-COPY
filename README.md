### Project Overview
A wearable IoT device designed for real-time detection and management of Obstructive Sleep Apnea (OSA) using multiple physiological sensors and machine learning. The system monitors heart rate, ECG, SpO2, skin response, and body position to provide timely alerts and support positional therapy.

### Objective
To develop an affordable, user-friendly wearable device that continuously monitors sleep-related physiological parameters and body position on an ESP32 platform, delivering real-time alerts through a cloud-based machine learning backend and a companion Android app.

### Key Features
- Continuous multi-sensor monitoring: ECG (AD8232), SpO2 (MAX30102), GSR sensor, and MPU6050 IMU for posture detection.
- Real-time wireless data transmission to Firebase Realtime Database.
- Cloud-based machine learning model for apnea event detection and sleep quality assessment.
- Vibration motor for positional therapy alerts to encourage safer sleep postures.
- Android app for live data visualization, alerts, and historical trends.
- Secure Google Sign-In and Firebase authentication.

### Technologies Used
- Microcontroller: ESP32
- Sensors: AD8232 ECG, MAX30102 Pulse Oximeter, MPU6050 IMU, GSR Sensor
- Cloud Services: Firebase Realtime Database, Firebase Functions (serverless ML inference)
- Mobile App: Android (Java/Kotlin)
- Programming: C/C++ for firmware, Python for machine learning model training

### Results & Impact
The device achieves reliable real-time monitoring of sleep-related physiological signals and body posture, providing effective positional therapy through vibration alerts. It enables accessible, cost-effective sleep apnea screening and management at home, supporting telemedicine and improved health outcomes.

### Future Work
- Improve ML model accuracy with larger, diverse datasets.
- Enhance app features with multi-language support and better UI/UX.
- Integrate with additional health platforms and biosensors.
- Add analytics for predictive health insights and long-term trend monitoring.

### Documentation & Reports
Full project report and technical documentation available in the repository.
- [Project Presentation (PPT)](https://github.com/Lohitha-Bommisetty/sleep-apnea-iot/blob/main/OSA_MONITORING_DEVICE-compressed.pptx)
  *(Note: Due to file size, the presentation cannot be viewed directly on GitHub but can be downloaded.)*
- [Project Report (PDF)](https://github.com/Lohitha-Bommisetty/sleep-apnea-iot/blob/main/OSA_MONITORING_DEVICE_REPORT.pdf)

### Source Code

The full project code is available in the [CODE folder](https://github.com/Lohitha-Bommisetty/sleep-apnea-iot/tree/main/CODE) of this repository. It includes ESP32 codes and machine learning pipelines for sleep apnea monitoring.

Feel free to explore the code, download, and build the project.
