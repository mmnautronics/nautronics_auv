"""The layout must reference panels the extension really registers."""

import json
import re
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
EXT = PKG / 'foxglove_extension'
BUILTIN = {'Image'}


def _leaves(node):
    if isinstance(node, str):
        yield node
    else:
        yield from _leaves(node['first'])
        yield from _leaves(node['second'])


def _registered():
    display = json.loads((EXT / 'package.json').read_text())['displayName']
    names = re.findall(r'registerPanel\(\{\s*name:\s*"([^"]+)"',
                       (EXT / 'src' / 'index.ts').read_text())
    return {f'{display}.{n}' for n in names}


def test_layouts_reference_registered_panels():
    registered = _registered()
    assert len(registered) == 5
    layouts = sorted((PKG / 'layouts').glob('*.json'))
    assert layouts
    for path in layouts:
        layout = json.loads(path.read_text())
        ids = list(_leaves(layout['layout']))
        assert sorted(ids) == sorted(layout['configById']), path.name
        types = {i.split('!')[0] for i in ids}
        assert types - BUILTIN <= registered, path.name
        # every C2 panel is on the competition layout
        if path.name == 'c2_competition.json':
            assert registered <= types


def test_camera_panel_uses_c2_preview_topic():
    layout = json.loads((PKG / 'layouts' / 'c2_competition.json').read_text())
    image = [v for k, v in layout['configById'].items() if k.startswith('Image!')]
    assert image and image[0]['imageMode']['imageTopic'] == '/c2/camera/compressed'
    topics = (EXT / 'src' / 'shared' / 'topics.ts').read_text()
    assert '"/c2/camera/compressed"' in topics
