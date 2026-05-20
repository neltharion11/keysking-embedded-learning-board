import 'dart:async';
import 'dart:convert';

import 'package:flutter/material.dart';
import 'package:flutter_reactive_ble/flutter_reactive_ble.dart';

import '../models/board_status.dart';
import '../models/quick_command.dart';

class BleHomePage extends StatefulWidget {
  const BleHomePage({super.key});

  @override
  State<BleHomePage> createState() => _BleHomePageState();
}

class _BleHomePageState extends State<BleHomePage> {
  static final Uuid _serviceUuid = Uuid.parse('0000ffe0-0000-1000-8000-00805f9b34fb');
  static final Uuid _characteristicUuid = Uuid.parse('0000ffe1-0000-1000-8000-00805f9b34fb');

  static const List<QuickCommand> _quickCommands = <QuickCommand>[
    QuickCommand('Status', 'status'),
    QuickCommand('Fan 30', 'fan30'),
    QuickCommand('Fan 60', 'fan60'),
    QuickCommand('Fan Stop', 'fanstop'),
    QuickCommand('WS Next', 'wsnext'),
    QuickCommand('WS Rainbow', 'wsrainbow'),
    QuickCommand('WS Breath', 'wsbreath'),
    QuickCommand('Page BT', 'pagebt'),
    QuickCommand('Page Sensor', 'pagesensor'),
  ];

  final FlutterReactiveBle _ble = FlutterReactiveBle();
  final TextEditingController _commandController = TextEditingController(text: 'status');
  final List<DiscoveredDevice> _devices = <DiscoveredDevice>[];
  final List<String> _logs = <String>[];

  StreamSubscription<BleStatus>? _bleStatusSub;
  StreamSubscription<DiscoveredDevice>? _scanSub;
  StreamSubscription<ConnectionStateUpdate>? _connectionSub;
  StreamSubscription<List<int>>? _notifySub;

  BleStatus _bleStatus = BleStatus.unknown;
  String? _connectedDeviceId;
  String? _connectedDeviceName;
  DeviceConnectionState _connectionState = DeviceConnectionState.disconnected;
  QualifiedCharacteristic? _uartCharacteristic;
  BoardStatus? _boardStatus;

  @override
  void initState() {
    super.initState();
    _bleStatusSub = _ble.statusStream.listen((BleStatus status) {
      setState(() {
        _bleStatus = status;
      });
    });
  }

  @override
  void dispose() {
    _bleStatusSub?.cancel();
    _scanSub?.cancel();
    _connectionSub?.cancel();
    _notifySub?.cancel();
    _commandController.dispose();
    super.dispose();
  }

  void _appendLog(String message) {
    final String timestamp = TimeOfDay.now().format(context);
    setState(() {
      _logs.insert(0, '[$timestamp] $message');
      if (_logs.length > 120) {
        _logs.removeRange(120, _logs.length);
      }
    });
  }

  void _startScan() {
    _scanSub?.cancel();
    setState(() {
      _devices.clear();
    });

    _appendLog('Start scanning...');
    _scanSub = _ble
        .scanForDevices(
          withServices: <Uuid>[_serviceUuid],
          scanMode: ScanMode.lowLatency,
        )
        .listen((DiscoveredDevice device) {
          final int existingIndex = _devices.indexWhere((DiscoveredDevice d) => d.id == device.id);
          if (existingIndex >= 0) {
            setState(() {
              _devices[existingIndex] = device;
            });
          } else {
            setState(() {
              _devices.add(device);
            });
          }
        }, onError: (Object error) {
          _appendLog('Scan error: $error');
        });
  }

  Future<void> _connectToDevice(DiscoveredDevice device) async {
    await _connectionSub?.cancel();
    await _notifySub?.cancel();

    _appendLog('Connecting to ${device.name.isEmpty ? device.id : device.name}...');
    _connectionSub = _ble
        .connectToAdvertisingDevice(
          id: device.id,
          withServices: <Uuid>[_serviceUuid],
          prescanDuration: const Duration(seconds: 3),
          servicesWithCharacteristicsToDiscover: <Uuid, List<Uuid>>{
            _serviceUuid: <Uuid>[_characteristicUuid],
          },
          connectionTimeout: const Duration(seconds: 8),
        )
        .listen((ConnectionStateUpdate update) {
          setState(() {
            _connectionState = update.connectionState;
            if (update.connectionState == DeviceConnectionState.connected) {
              _connectedDeviceId = device.id;
              _connectedDeviceName = device.name.isEmpty ? device.id : device.name;
              _uartCharacteristic = QualifiedCharacteristic(
                serviceId: _serviceUuid,
                characteristicId: _characteristicUuid,
                deviceId: device.id,
              );
              _subscribeNotifications();
            } else if (update.connectionState == DeviceConnectionState.disconnected) {
              _connectedDeviceId = null;
              _connectedDeviceName = null;
              _uartCharacteristic = null;
            }
          });
          _appendLog('Connection: ${update.connectionState.name}');
        }, onError: (Object error) {
          _appendLog('Connect error: $error');
        });
  }

  void _subscribeNotifications() {
    final QualifiedCharacteristic? characteristic = _uartCharacteristic;
    if (characteristic == null) {
      return;
    }

    _notifySub?.cancel();
    _notifySub = _ble.subscribeToCharacteristic(characteristic).listen((List<int> data) {
      final String text = utf8.decode(data, allowMalformed: true).trim();
      final String hex = data.map((int b) => b.toRadixString(16).padLeft(2, '0').toUpperCase()).join(' ');

      if (text.isEmpty) {
        _appendLog('RX HEX: $hex');
      } else {
        _appendLog('RX: $text');
        if (text.startsWith('OK status')) {
          final BoardStatus? parsed = BoardStatus.tryParse(text);
          if (parsed != null) {
            setState(() {
              _boardStatus = parsed;
            });
          }
        }
      }
    }, onError: (Object error) {
      _appendLog('Notify error: $error');
    });
  }

  Future<void> _sendCommand(String command) async {
    final QualifiedCharacteristic? characteristic = _uartCharacteristic;
    final String normalized = command.trim().toLowerCase().replaceAll(' ', '');

    if (characteristic == null) {
      _appendLog('Not connected');
      return;
    }

    if (normalized.isEmpty) {
      return;
    }

    try {
      await _ble.writeCharacteristicWithResponse(characteristic, value: utf8.encode(normalized));
      _appendLog('TX: $normalized');
    } catch (error) {
      _appendLog('Send failed: $error');
    }
  }

  Future<void> _disconnect() async {
    await _notifySub?.cancel();
    await _connectionSub?.cancel();
    setState(() {
      _connectedDeviceId = null;
      _connectedDeviceName = null;
      _uartCharacteristic = null;
      _connectionState = DeviceConnectionState.disconnected;
    });
    _appendLog('Disconnected');
  }

  Widget _buildHeaderCard() {
    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: <Widget>[
            Text('BLE: ${_bleStatus.name}'),
            const SizedBox(height: 6),
            Text('Device: ${_connectedDeviceName ?? '-'}'),
            Text('Connection: ${_connectionState.name}'),
            const SizedBox(height: 12),
            Wrap(
              spacing: 12,
              runSpacing: 12,
              children: <Widget>[
                FilledButton.icon(
                  onPressed: _startScan,
                  icon: const Icon(Icons.bluetooth_searching),
                  label: const Text('Scan'),
                ),
                OutlinedButton.icon(
                  onPressed: _connectedDeviceId == null ? null : _disconnect,
                  icon: const Icon(Icons.link_off),
                  label: const Text('Disconnect'),
                ),
                FilledButton.tonalIcon(
                  onPressed: _connectedDeviceId == null ? null : () => _sendCommand('status'),
                  icon: const Icon(Icons.refresh),
                  label: const Text('Refresh Status'),
                ),
              ],
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildStatusCard() {
    final BoardStatus? status = _boardStatus;
    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: <Widget>[
            const Text('Board Status', style: TextStyle(fontWeight: FontWeight.bold)),
            const SizedBox(height: 12),
            if (status == null)
              const Text('No parsed board status yet. Tap "Refresh Status".')
            else
              Wrap(
                spacing: 12,
                runSpacing: 12,
                children: <Widget>[
                  _StatusChip(label: 'Fan', value: '${status.fan}%'),
                  _StatusChip(label: 'WS', value: status.ws),
                  _StatusChip(label: 'Page', value: status.page),
                  _StatusChip(label: 'Distance', value: '${status.distanceCm.toStringAsFixed(1)} cm'),
                  _StatusChip(label: 'NTC', value: '${status.ntcC.toStringAsFixed(1)} C'),
                  _StatusChip(label: 'AHT', value: '${status.ahtC.toStringAsFixed(1)} C'),
                  _StatusChip(label: 'Humidity', value: '${status.humidityRh.toStringAsFixed(1)} %'),
                ],
              ),
          ],
        ),
      ),
    );
  }

  Widget _buildQuickActionsCard() {
    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: <Widget>[
            const Text('Quick Control', style: TextStyle(fontWeight: FontWeight.bold)),
            const SizedBox(height: 12),
            Wrap(
              spacing: 8,
              runSpacing: 8,
              children: _quickCommands.map((QuickCommand item) {
                return ActionChip(
                  label: Text(item.label),
                  onPressed: () => _sendCommand(item.command),
                );
              }).toList(),
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildFanSliderCard() {
    final double sliderValue = (_boardStatus?.fan ?? 0).toDouble();

    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: <Widget>[
            const Text('Fan Speed', style: TextStyle(fontWeight: FontWeight.bold)),
            const SizedBox(height: 8),
            Text('${sliderValue.round()}%'),
            Slider(
              value: sliderValue.clamp(0, 100),
              min: 0,
              max: 100,
              divisions: 10,
              label: '${sliderValue.round()}%',
              onChanged: _connectedDeviceId == null
                  ? null
                  : (double value) {
                      setState(() {
                        _boardStatus = BoardStatus(
                          fan: value.round(),
                          ws: _boardStatus?.ws ?? '-',
                          page: _boardStatus?.page ?? '-',
                          distanceCm: _boardStatus?.distanceCm ?? 0,
                          ntcC: _boardStatus?.ntcC ?? 0,
                          ahtC: _boardStatus?.ahtC ?? 0,
                          humidityRh: _boardStatus?.humidityRh ?? 0,
                        );
                      });
                    },
              onChangeEnd: _connectedDeviceId == null
                  ? null
                  : (double value) {
                      _sendCommand('fan${value.round()}');
                    },
            ),
            Wrap(
              spacing: 8,
              children: <Widget>[
                FilledButton.tonal(
                  onPressed: _connectedDeviceId == null ? null : () => _sendCommand('fanstop'),
                  child: const Text('Stop'),
                ),
                FilledButton.tonal(
                  onPressed: _connectedDeviceId == null ? null : () => _sendCommand('fan30'),
                  child: const Text('30%'),
                ),
                FilledButton.tonal(
                  onPressed: _connectedDeviceId == null ? null : () => _sendCommand('fan60'),
                  child: const Text('60%'),
                ),
              ],
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildCommandInputCard() {
    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: <Widget>[
            const Text('Custom Command', style: TextStyle(fontWeight: FontWeight.bold)),
            const SizedBox(height: 12),
            Row(
              children: <Widget>[
                Expanded(
                  child: TextField(
                    controller: _commandController,
                    decoration: const InputDecoration(
                      border: OutlineInputBorder(),
                      hintText: 'Example: fan30',
                    ),
                    onSubmitted: _sendCommand,
                  ),
                ),
                const SizedBox(width: 12),
                FilledButton(
                  onPressed: () => _sendCommand(_commandController.text),
                  child: const Text('Send'),
                ),
              ],
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildDeviceListCard() {
    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: <Widget>[
            const Text('Nearby BT24 Devices', style: TextStyle(fontWeight: FontWeight.bold)),
            const SizedBox(height: 12),
            if (_devices.isEmpty) const Text('No devices yet. Tap Scan.'),
            ..._devices.map((DiscoveredDevice device) {
              final String title = device.name.isEmpty ? '(unnamed)' : device.name;
              final bool selected = device.id == _connectedDeviceId;
              return ListTile(
                contentPadding: EdgeInsets.zero,
                title: Text(title),
                subtitle: Text('${device.id}\nRSSI ${device.rssi}'),
                isThreeLine: true,
                trailing: selected
                    ? const Icon(Icons.check_circle, color: Colors.green)
                    : FilledButton(
                        onPressed: () => _connectToDevice(device),
                        child: const Text('Connect'),
                      ),
              );
            }),
          ],
        ),
      ),
    );
  }

  Widget _buildLogsCard() {
    return Card(
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: <Widget>[
            const Text('Logs', style: TextStyle(fontWeight: FontWeight.bold)),
            const SizedBox(height: 12),
            SizedBox(
              height: 260,
              child: ListView.separated(
                itemCount: _logs.length,
                separatorBuilder: (_, __) => const Divider(height: 1),
                itemBuilder: (BuildContext context, int index) {
                  return Padding(
                    padding: const EdgeInsets.symmetric(vertical: 6),
                    child: Text(
                      _logs[index],
                      style: const TextStyle(fontFamily: 'monospace', fontSize: 12),
                    ),
                  );
                },
              ),
            ),
          ],
        ),
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(title: const Text('BT24 Controller')),
      body: SafeArea(
        child: ListView(
          padding: const EdgeInsets.all(16),
          children: <Widget>[
            _buildHeaderCard(),
            _buildStatusCard(),
            _buildQuickActionsCard(),
            _buildFanSliderCard(),
            _buildCommandInputCard(),
            _buildDeviceListCard(),
            _buildLogsCard(),
          ],
        ),
      ),
    );
  }
}

class _StatusChip extends StatelessWidget {
  const _StatusChip({
    required this.label,
    required this.value,
  });

  final String label;
  final String value;

  @override
  Widget build(BuildContext context) {
    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 10),
      decoration: BoxDecoration(
        color: Theme.of(context).colorScheme.surfaceContainerHighest,
        borderRadius: BorderRadius.circular(14),
      ),
      child: Column(
        mainAxisSize: MainAxisSize.min,
        crossAxisAlignment: CrossAxisAlignment.start,
        children: <Widget>[
          Text(
            label,
            style: Theme.of(context).textTheme.labelMedium,
          ),
          const SizedBox(height: 2),
          Text(
            value,
            style: Theme.of(context).textTheme.titleMedium?.copyWith(fontWeight: FontWeight.w700),
          ),
        ],
      ),
    );
  }
}
