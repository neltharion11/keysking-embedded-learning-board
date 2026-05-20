class BoardStatus {
  const BoardStatus({
    required this.fan,
    required this.ws,
    required this.page,
    required this.distanceCm,
    required this.ntcC,
    required this.ahtC,
    required this.humidityRh,
  });

  final int fan;
  final String ws;
  final String page;
  final double distanceCm;
  final double ntcC;
  final double ahtC;
  final double humidityRh;

  static BoardStatus? tryParse(String text) {
    final RegExp regExp = RegExp(
      r'fan=(\d+)\s+ws=([A-Za-z0-9_-]+)\s+page=([A-Za-z0-9_-]+)\s+dist=([0-9.]+)\s+ntc=([0-9.\-]+)\s+aht=([0-9.\-]+)/([0-9.\-]+)',
    );
    final RegExpMatch? match = regExp.firstMatch(text);

    if (match == null) {
      return null;
    }

    return BoardStatus(
      fan: int.tryParse(match.group(1) ?? '') ?? 0,
      ws: match.group(2) ?? '-',
      page: match.group(3) ?? '-',
      distanceCm: double.tryParse(match.group(4) ?? '') ?? 0,
      ntcC: double.tryParse(match.group(5) ?? '') ?? 0,
      ahtC: double.tryParse(match.group(6) ?? '') ?? 0,
      humidityRh: double.tryParse(match.group(7) ?? '') ?? 0,
    );
  }
}
