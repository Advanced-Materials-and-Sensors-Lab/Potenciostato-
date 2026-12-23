import 'package:flutter_test/flutter_test.dart';
import 'package:sensa_app/core/test_mode.dart';
import 'package:sensa_app/models/sensa_event.dart';
import 'package:sensa_app/services/sensa_protocol_service.dart';

void main() {
  test('parses an LSV start, measurement and end sequence', () {
    final protocol = SensaProtocolService();

    final start = protocol.parseLine('START,LSV');
    expect(start, isA<StartedEvent>());
    expect((start as StartedEvent).mode, TestMode.lsv);

    final data = protocol.parseLine(
      '2,LSV,0.0000,1,125,-0.5000,1.00000,-0.50000,1.10000,'
      '-0.100000000,-0.090000000,2.00000,1200',
    );
    expect(data, isA<MeasurementEvent>());
    final measurement = (data as MeasurementEvent).measurement;
    expect(measurement.vSet, -0.5);
    expect(measurement.filteredCurrentUa, closeTo(-90, 0.001));

    expect(protocol.parseLine('END'), isA<EndedEvent>());
  });
}

