"""One relative mapping circuit despite inherited counters and odometry drift."""
import pytest

from autodrive_roboracer.race_workflow import MappingLapCounter


def packet(count, stamp, epoch=0):
    return dict(lap_count=count, stamp_s=stamp, epoch=epoch)


def test_first_relative_crossing_completes_and_latches():
    gate = MappingLapCounter(packet(5, 10.))
    assert not gate.observe(packet(5, 20.), 30.)
    assert gate.observe(packet(6, 30.), 42.)
    assert gate.observe(None, 42.)


def test_initial_line_crossing_before_departure_does_not_end_mapping():
    gate = MappingLapCounter(packet(0, 10.))
    assert not gate.observe(packet(1, 11.), .1)
    assert not gate.observe(packet(1, 12.), 20.)
    assert gate.observe(packet(2, 30.), 30.)


def test_stale_duplicate_or_absent_packets_cannot_end_mapping():
    gate = MappingLapCounter(packet(5, 10.))
    assert not gate.observe(packet(6, 9.), 50.)
    assert not gate.observe(packet(6, 10.), 50.)
    assert not gate.observe(None, 50.)


@pytest.mark.parametrize('reset', [packet(0, 20.), packet(5, 20., 1)])
def test_simulator_reset_fails_stopped_instead_of_counting_a_lap(reset):
    with pytest.raises(RuntimeError, match='simulator reset during mapping'):
        MappingLapCounter(packet(5, 10.)).observe(reset, 40.)
