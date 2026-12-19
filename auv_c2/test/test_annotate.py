import pytest
from auv_c2.annotate import ascii_tr, format_latlon


def test_ascii_and_format():
    assert ascii_tr('Tespit anı: Kare 2, ğüşiöç İ') == 'Tespit ani: Kare 2, gusioc I'
    assert format_latlon(40.7230412, -29.5) == '40.723041° N, 29.500000° W'
    assert ascii_tr(format_latlon(1.0, 2.0)) == '1.000000 N, 2.000000 E'


def test_annotate_draws_on_a_copy():
    np = pytest.importorskip('numpy')
    pytest.importorskip('cv2')
    from auv_c2.annotate import annotate_snapshot

    img = np.zeros((480, 640, 3), np.uint8)
    out = annotate_snapshot(img, (100, 100, 50, 40), 'obje 0.91', ['Zaman 06:02', 'Kare 2'])
    assert out.shape == img.shape and out.any() and not img.any()
