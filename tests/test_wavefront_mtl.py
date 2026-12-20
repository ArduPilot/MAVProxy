'''MtlParser directives that MAVProxy doesn't support'''

from MAVProxy.modules.lib import wavefront


def test_spectral_and_xyz_colors_are_ignored():
    mtl_text = '\n'.join([
        'newmtl material0',
        'Ka spectral ambient.rfl',
        'Kd xyz 0.5 0.5 0.5',
        'Ks 0.2 0.3 0.4',
        '',
    ])
    parser = wavefront.MtlParser(string=mtl_text)
    mtls = parser.parse()

    assert {'Ka spectral', 'Kd xyz'} <= parser.ignored_directives
    assert [mtl.name for mtl in mtls] == ['material0']
    assert mtls[0].Ks == (0.2, 0.3, 0.4)
