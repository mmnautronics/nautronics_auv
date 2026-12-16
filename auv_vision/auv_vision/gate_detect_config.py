#(Keypoint Order): Sol-Üst -> Sağ-Üst -> Sağ-Alt -> Sol-Alt
# ID : { 'name', 'width', 'height' }
# ID = YOLO modelinin (best.pt) sınıf numarası. Model sınıf adlarını "0".."4" olarak
# veriyor; sıralama simde ground truth ile eşleştirilerek doğrulandı.

GATE_PARTS_REGISTRY = {
    0: {
        'name': 'gate_left_leg',
        'offset_x': -1.486,
        'offset_y': 0.000,
        'height': 1.524,
        'width': 0.076,
        'sigma_px': 3.0,
        'square': False
    },
    1: {
        'name': 'gate_survey_img',
        'offset_x': -0.76,
        'offset_y': -0.55,
        'height': 0.305,
        'width': 0.305,
        'sigma_px': 3.0,
        'square': True
    },
    2: {
        'name': 'gate_divider',
        'offset_x': 0.000,
        'offset_y': -0.457,
        'height': 0.610,
        'width': 0.051,
        'sigma_px': 3.0,
        'square': False
    },
    3: {
        'name': 'gate_sar_img',
        'offset_x': 0.76,
        'offset_y': -0.55,
        'height': 0.305,
        'width': 0.305,
        'sigma_px': 3.0,
        'square': True
    },
    4: {
        'name': 'gate_right_leg',
        'offset_x': 1.486,
        'offset_y': 0.000,
        'height': 1.524,
        'width': 0.076,
        'sigma_px': 3.0,
        'square': False
    }
}