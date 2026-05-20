# BT24 Controller

Flutter BLE controller app template for the Baud Dance STM32 board.

This app is designed for the board configuration already implemented in this project:

- BLE module: `DX-BT24`
- BLE service: `FFE0`
- BLE TX/RX characteristic: `FFE1`
- STM32 command examples:
  - `status`
  - `fan 50`
  - `fan stop`
  - `ws next`
  - `ws rainbow`
  - `page bt`

## Current status

This machine does not have the Flutter SDK installed yet, so this folder contains the app source template plus a bootstrap script.

## After Flutter is installed

1. Install Flutter from the official docs:
   - [Flutter install guide](https://docs.flutter.dev/get-started/install)
2. Open PowerShell in this folder.
3. Run:

```powershell
powershell -ExecutionPolicy Bypass -File .\init_flutter_project.ps1
flutter pub get
flutter run
```

## BLE notes

- The app uses [`flutter_reactive_ble`](https://pub.dev/packages/flutter_reactive_ble).
- Android BLE permission guidance:
  - [Android BLE overview](https://developer.android.com/develop/connectivity/bluetooth/ble/ble-overview)
  - [Android Bluetooth permissions](https://developer.android.com/develop/connectivity/bluetooth/bt-permissions?hl=zh-CN)

## Main features

- Scan nearby BT24 devices
- Connect/disconnect
- Subscribe to notifications on `FFE1`
- Send custom text commands
- Quick control buttons for fan, WS2812, OLED page, and status
- Display receive logs from the board
