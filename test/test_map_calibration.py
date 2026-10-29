"""A regenerated old map must not inherit today's unrelated wheel calibration."""
import json
import pytest

from autodrive_roboracer.map_library import describe_source, recorded_map_conversion, save_map


def test_legacy_map_uses_verified_source_scale_and_can_be_made_independent(tmp_path):
    original = tmp_path/'saved_profiles/original'
    original.mkdir(parents=True)
    manifest = original/'manifest.json'
    original_bytes = json.dumps(dict(meters_per_encoder_unit=.059)).encode()
    manifest.write_bytes(original_bytes)
    saved = tmp_path/'saved_maps/legacy'
    saved.mkdir(parents=True)
    (saved/'map.json').write_text(json.dumps(dict(map_id='legacy', source='saved_profiles/original',
                                                 map_file='map.yaml', track_id='track_2')))
    (tmp_path/'config').mkdir()
    global_file = tmp_path/'config/encoder_calibration.json'
    global_file.write_text(json.dumps(dict(meters_per_encoder_unit=.060904365472696495)))
    item = describe_source(tmp_path, 'saved_maps/legacy')
    assert recorded_map_conversion(tmp_path, item) == .059
    updated = save_map(tmp_path, 'saved_maps/legacy')
    assert updated['meters_per_encoder_unit'] == .059
    assert manifest.read_bytes() == original_bytes
    manifest.unlink()
    assert recorded_map_conversion(tmp_path, updated) == .059
    assert json.loads(global_file.read_text())['meters_per_encoder_unit'] == .060904365472696495


def test_missing_map_calibration_is_not_silently_replaced_by_global_file(tmp_path):
    (tmp_path/'config').mkdir()
    (tmp_path/'config/encoder_calibration.json').write_text('{"meters_per_encoder_unit": 0.061}')
    with pytest.raises(ValueError, match='no recorded wheel conversion'):
        recorded_map_conversion(tmp_path, dict(source='saved_profiles/missing'))
