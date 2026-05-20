import 'package:flutter/material.dart';

import 'pages/ble_home_page.dart';

void runBt24ControllerApp() {
  runApp(const Bt24ControllerApp());
}

class Bt24ControllerApp extends StatelessWidget {
  const Bt24ControllerApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'BT24 Controller',
      debugShowCheckedModeBanner: false,
      theme: ThemeData(
        colorScheme: ColorScheme.fromSeed(seedColor: const Color(0xFF0D7C66)),
        useMaterial3: true,
      ),
      home: const BleHomePage(),
    );
  }
}
