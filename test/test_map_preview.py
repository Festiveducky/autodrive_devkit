"""Host map preview reads Nav2 metadata without ROS, Docker or PyYAML."""
import math

import pytest

from autodrive_roboracer.map_preview import read_preview_metadata, world_to_image


@pytest.mark.parametrize('origin', ['origin: [1, -2, 0.5]', 'origin:\n- 1.0\n- -2.0\n- 0.5'])
def test_inline_and_saved_block_origins_with_quoted_image_and_comments(tmp_path, origin):
    file = tmp_path/'map.yaml'
    file.write_text('# Map metadata\nimage: "map file.png"\nresolution: 0.05 # m/cell\n'+origin+'\n')
    metadata = read_preview_metadata(file)
    assert metadata['image'] == tmp_path/'map file.png'
    assert metadata['resolution'] == .05
    assert metadata['origin'] == (1., -2., .5)


def test_rotated_origin_and_image_y_axis_are_respected():
    metadata = dict(origin=(2., 3., math.pi/2), resolution=.1)
    assert world_to_image([2., 4.], metadata, 100) == pytest.approx((10., 100.))
    assert world_to_image([1., 3.], metadata, 100) == pytest.approx((0., 90.))


@pytest.mark.parametrize('text', ['image: map.png\nresolution: -1\norigin: [0,0,0]',
                                 'image: map.png\nresolution: 0.1\norigin: [0,0]',
                                 'resolution: 0.1\norigin: [0,0,0]'])
def test_incomplete_or_invalid_metadata_reports_unavailable(tmp_path, text):
    file = tmp_path/'map.yaml'
    file.write_text(text)
    with pytest.raises(ValueError):
        read_preview_metadata(file)
