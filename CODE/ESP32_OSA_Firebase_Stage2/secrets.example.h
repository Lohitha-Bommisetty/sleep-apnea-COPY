#pragma once

// Copy this file to "secrets.h" in the same folder before compiling.
// NEVER commit "secrets.h" to GitHub.

// 1. Wi-Fi Credentials
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

// 2. Firebase Project Credentials
// Found in Firebase Console -> Project Settings -> General -> Web API Key
#define FIREBASE_API_KEY "YOUR_FIREBASE_WEB_API_KEY"
// Found in Firebase Console -> Realtime Database -> Data tab URL (no trailing slash needed, or keep trailing slash)
#define FIREBASE_DATABASE_URL "https://YOUR_PROJECT_ID-default-rtdb.firebaseio.com/"

// 3. Firebase Authentication (Email/Password user created in Firebase Console -> Authentication -> Users)
#define FIREBASE_USER_EMAIL "YOUR_DEVICE_USER_EMAIL"
#define FIREBASE_USER_PASSWORD "YOUR_DEVICE_USER_PASSWORD"
